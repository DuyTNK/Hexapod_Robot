clc;
clear;
close all;

% MATLAB script: receive HC-SR04 distance sent by STM32 over CH340G.
% Expected serial line format: DIST,25.43<CR><LF>

port = "COM10";          % Change to the COM port shown in Device Manager
baudRate = 115200;

s = serialport(port, baudRate, "Timeout", 2);
configureTerminator(s, "CR/LF");
flush(s);

timeData = [];
distanceData = [];

fig = figure("Name", "HC-SR04 real-time distance", ...
             "NumberTitle", "off");
h = animatedline("LineWidth", 1.5);
grid on;
xlabel("Time (s)");
ylabel("Distance (cm)");
title("HC-SR04 data from STM32 / CH340G");

t0 = tic;
disp("Receiving data. Close the figure or press Ctrl+C to stop.");

try
    while isvalid(fig)
        lineText = strtrim(readline(s));
        parts = split(string(lineText), ",");

        if numel(parts) ~= 2 || parts(1) ~= "DIST"
            continue;
        end

        value = str2double(parts(2));
        if ~isfinite(value) || value < 0
            fprintf("Invalid/timeout sample: %s\n", lineText);
            continue;
        end

        t = toc(t0);
        timeData(end+1) = t; %#ok<SAGROW>
        distanceData(end+1) = value; %#ok<SAGROW>

        addpoints(h, t, value);
        drawnow limitrate;

        fprintf("t = %.2f s | Distance = %.2f cm\n", t, value);
    end
catch ME
    if ~strcmp(ME.identifier, "MATLAB:serialport:ReadlineTimeout")
        fprintf("Serial reading stopped: %s\n", ME.message);
    end
end

clear s;  % Releases the COM port
