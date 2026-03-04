%% beatrix: sound detection system (jess vzn1)

%% 1 - initialise & setup
clear serialObj;
serialObj = serialport("COM8", 9600);

configureTerminator(serialObj, "LF", "CR"); %end-of-line markers

serialObj.Timeout = 0.05;  % wait 0.05s before timing out
pause(2);  % wait for serial to stabilise!
flush(serialObj);  % clear buffed data

%% 2 - motor setup

% disable the motors initially so user can position to home
writeline(serialObj, "@ENMOTORS OFF");
pause(2);

% wait until user confirmation of home position
answer = "";
while ~strcmp(answer, "true")
    answer = input("Type 'true' if BEATRIX is in home position: ", 's');
end

% enable the motors
writeline(serialObj, "@ENMOTORS ON");
fprintf("Motor turned on!");  % motor on confirmation


% calibration sequence on BEATRIX
pause(1);
writeline(serialObj, "@CALNOW");
fprintf("BEATRIX calibrated!");
pause(3);

%% 3 - figure set-up

% create figure
figure;
hold on;

% left, right, & differential plots
leftPlot  = plot(nan, nan, 'r-', 'LineWidth', 1.5, 'DisplayName', 'Left MAV');
rightPlot = plot(nan, nan, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Right MAV');
diffPlot  = plot(nan, nan, 'g-', 'LineWidth', 1.5, 'DisplayName', 'Differential');

% plot details
legend show;
xlabel('Sample');
ylabel('Amplitude');
title('Beatrix Microphone - Left and Right MAV');
grid on;

% beat detection threshold
threshold = 25;
yline(threshold, 'g--', 'Beat Threshold', 'LineWidth', 1.5, 'DisplayName', 'Beat Threshold');

%% 4 - signal processing

% 4.1 sampling & display parameters
windowSize   = 50;      % num of samples used in MAV moving average
bufferSize   = 500;     % samples displayed on the graph
samplePeriod = 0.01;    % loop delay (~100Hz)

gainL = 1.00;  % gain parameters
gainR = 1.00;

% 4.2 timings & cooldowns
lastBeatTime = tic;
beatCooldown = 5;       % seconds between beat triggers

lastRotateTime = tic;
rotateCooldown = 3;

% 4.3 rolling buffers (data storage for mav / plotting)
rawLeft  = zeros(1, bufferSize);
rawRight = zeros(1, bufferSize);
mavLeftbuf   = zeros(1, bufferSize);
mavRightbuf  = zeros(1, bufferSize);
mavDiffbuf   = zeros(1, bufferSize);

% 4.4 high-pass filter:  y[n] = alpha * (y[n-1] + x[n] - x[n-1])
alpha     = 0.95;  % alpha ≈ 1/filter strength
filtLeft  = 0;  % stores previous output (y[n-1])
filtRight = 0;
prevLeft  = 0;  % stores previous input (x[n-1])
prevRight = 0;

% 4.5 feedback tone setup
fs = 44100; %sample rate for playback
t = 0:1 / fs:0.1;  %time vector for 0.1 seconds

toneBeep = sin(2 * pi * 2400 * t);  % 2400hz sine tone
toneBeep = toneBeep .* hann(length(t))'; % prevents clicking

%% 5 - background noise calibration

% 5.1 intro & config
fprintf("Measuring background noise: remain silent for 5 seconds!\n");
calibSamples = 500; % ~5 seconds at 100Hz

% 5.2 arrays to store filtered calibration samples
calibLeft = zeros(1, calibSamples);
calibRight = zeros(1, calibSamples);
calibIdx = 0;  %counts number of valid samples!

% 5.3 calibration filter state
cFiltLeft  = 0;
cFiltRight = 0;
cPrevLeft  = 0;
cPrevRight = 0;

% 5.4 calibration acquisition loop: read -> validate -> filter -> store
while calibIdx < calibSamples
    rawLine = readline(serialObj);
    
    % validate a serial line
    if ~isstring(rawLine) && ~ischar(rawLine); continue; end
    if strlength(strtrim(rawLine)) == 0;        continue; end
    if ~contains(rawLine, ",");                 continue; end
    data = split(strtrim(rawLine), ",");
    if numel(data) < 2;                         continue; end
    L = str2double(data(1));
    R = str2double(data(2));
    if isnan(L) || isnan(R);                    continue; end
    if abs(L) > 500 || abs(R) > 500;            continue; end

    % apply high-pass filter
    cFiltLeft  = alpha * (cFiltLeft  + L - cPrevLeft);
    cFiltRight = alpha * (cFiltRight + R - cPrevRight);
    cPrevLeft  = L;
    cPrevRight = R;

    % store the filtered result
    calibIdx = calibIdx + 1;
    calibLeft(calibIdx)  = cFiltLeft;
    calibRight(calibIdx) = cFiltRight;
    
    % print progress
    if mod(calibIdx, 100) == 0
        fprintf("%d seconds remaining...\n", (calibSamples - calibIdx) / 100);
    end
end

% 5.5 compute baseline MAV: discard first 50 samples
settleTime = 50;
bgLeft  = mean(abs(calibLeft(settleTime:end)));
bgRight = mean(abs(calibRight(settleTime:end)));

fprintf("Background calibration complete.\n");
fprintf("Background energy: Left = %.4f  Right = %.4f\n", bgLeft, bgRight);

sampleIdx = 0; % counts total samples recieved

%% 6 - main acquisition loop
while true

    % 6.1 read & validate serial line
    [newLeft, newRight, valid] = readMicSample(serialObj);

    if ~valid
        continue;
    end

    newLeft  = gainL * newLeft; % apply gain
    newRight = gainR * newRight;

    % 6.2 high pass filter: y[n] = alpha * (y[n-1] + x[n] - x[n-1])
    filtLeft  = alpha * (filtLeft  + newLeft  - prevLeft);
    filtRight = alpha * (filtRight + newRight - prevRight);

    prevLeft  = newLeft;
    prevRight = newRight;

    newLeft  = filtLeft;
    newRight = filtRight;

    % 6.3 rolling buffer update: shift left by 1, append sample to right
    sampleIdx = sampleIdx + 1;
    rawLeft  = [rawLeft(2:end),  newLeft];
    rawRight = [rawRight(2:end), newRight];

    % 6.4 wait until enough samples exist to fill the MAV window
    if sampleIdx >= windowSize
        
        % 6.5 foreground MAV: current window energy - calibrated background
        mavLeft  = max(0, mean(abs(rawLeft(end-windowSize+1:end)))  - bgLeft);
        mavRight = max(0, mean(abs(rawRight(end-windowSize+1:end))) - bgRight);
        mavDiff  = mavLeft - mavRight;

        % 6.6 update plotting buffers
        mavLeftbuf  = [mavLeftbuf(2:end),  mavLeft];
        mavRightbuf = [mavRightbuf(2:end), mavRight];
        mavDiffbuf  = [mavDiffbuf(2:end),  mavDiff];

        x = (1:bufferSize) + sampleIdx - bufferSize; %scrolling x-axis

        % 6.7 update plot
        if isvalid(leftPlot) && isvalid(rightPlot)
            set(leftPlot, 'XData', x, 'YData', mavLeftbuf);
            set(rightPlot, 'XData', x, 'YData', mavRightbuf);
            set(diffPlot, 'XData', x, 'YData', mavDiffbuf);
            drawnow limitrate
        else
            fprintf("Figure closed: stopping!\n");  %stop program
            break;
        end

        % 6.8 movement towards sound if above cooldown and threshold
        if (toc(lastRotateTime) > rotateCooldown) && (mavLeftbuf(end) > threshold || mavRightbuf(end) > threshold)

            % smooth the diff so movement is more stable
            diffWindow = 5; % smoothing window (test from 3–7)
            diff = mean(mavDiffbuf(end-diffWindow+1:end));

            diffDeadband = 2.0;

            if abs(diff) >= diffDeadband

                kDiff = 15;   %if k is higher, will turn more. need to test this !
                maxSteps = 120; %safety cap so they don't bump into eachother

                steps = round(kDiff * diff); %convert to actual steps
                steps = max(min(steps, maxSteps), -maxSteps); %keeps range valid

                minSteps = 15; %stops from small janky movements
                if abs(steps) < minSteps
                    steps = sign(steps) * minSteps;
                end

                speed = 200;

                %steps = -steps; %uncomment if it turns the wrong way !!!

                %steps for xyz need to be the same so bea doesn't tilt
                writeline(serialObj, sprintf("@MOVRALL %d %d %d %d %d %d", ...
                    steps, steps, steps, speed, speed, speed));

                lastRotateTime = tic;
            end

        end

        % 6.9 beat detection + feedback: 
        % trigger only if above threshold
        if (mavLeftbuf(end) > threshold || mavRightbuf(end) > threshold)

            % trigger only if cooldown has elapsed
            if toc(lastBeatTime) > beatCooldown
                
                % alert user that beat has been detected
                title('Beatrix Microphone: BEAT DETECTED', 'Color', 'red');
                
                % make a noise
                sound(toneBeep, fs);
                
                % reset cooldown timer
                lastBeatTime = tic;
            end
        else
            title('Beatrix Microphone - Left and Right MAV', 'Color', 'white');
        end
    end
    pause(samplePeriod); %slows the loop down
end

%% 7 - validation function
function [L, R, valid] = readMicSample(serialObj)

    valid = false;
    L = 0;
    R = 0;
    
    rawLine = readline(serialObj);
    
    if ~isstring(rawLine) && ~ischar(rawLine)
        return;
    end
    
    if strlength(strtrim(rawLine)) == 0
        return;
    end
    
    if ~contains(rawLine, ",")
        return;
    end
    
    data = split(strtrim(rawLine), ",");
    
    if numel(data) < 2
        return;
    end
    
    L = str2double(data(1));
    R = str2double(data(2));
    
    if isnan(L) || isnan(R)
        return;
    end
    
    if abs(L) > 500 || abs(R) > 500
        return;
    end
    
    valid = true;
end
