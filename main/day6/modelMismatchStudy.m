% MODELMISMATCHSTUDY  How much does the MPC depend on knowing its motors' time constants?
%   The real motors never change (tauLeft 0.30 s, tauRight 0.80 s). Only what the
%   MPC BELIEVES about them changes.

clear; 
clc; 
close all;

rootFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(rootFolder, 'src'));
addpath(fullfile(rootFolder, '..', 'src'));

%% experiment 1: wrong belief about the right motor only (true value 0.80 s)
believedTauRight = [0.05 0.1 0.2 0.3 0.4 0.6 0.8 1.0 1.2 1.6];
numberOfValues = numel(believedTauRight);
rmsPathError_mm = zeros(1, numberOfValues);
lapTime_s = zeros(1, numberOfValues);

for i = 1:numberOfValues
    p = defaultParams();
    p.controller = 'mpc';
    p.mpcBelief.tauRight = believedTauRight(i);
    log = simulateRobot(p);
    rmsPathError_mm(i) = 1000 * log.metrics.rmsCrossTrack;
    lapTime_s(i) = log.metrics.time;
end

%% reference: the PI controller on the same course
p = defaultParams();
p.controller = 'pi';
logPI = simulateRobot(p);
piRmsPathError_mm = 1000 * logPI.metrics.rmsCrossTrack;

%% experiment 2: a "lag-blind" MPC (believes both motors respond almost instantly)
p = defaultParams();
p.controller = 'mpc';
p.mpcBelief.tauLeft = 0.05;
p.mpcBelief.tauRight = 0.05;
logBlind = simulateRobot(p);
blindRmsPathError_mm = 1000 * logBlind.metrics.rmsCrossTrack;

%% print results
fprintf('believed tauRight (s)   rms path error (mm)   lap time (s)\n');
for i = 1:numberOfValues
    fprintf('%14.2f %20.1f %16.2f\n', believedTauRight(i), rmsPathError_mm(i), lapTime_s(i));
end
fprintf('PI controller:          %.1f mm, %.2f s\n', piRmsPathError_mm, logPI.metrics.time);
fprintf('lag-blind MPC:          %.1f mm, %.2f s\n', blindRmsPathError_mm, logBlind.metrics.time);

%% plot
figure('Color', 'w');
plot(believedTauRight, rmsPathError_mm, 'o-', 'LineWidth', 2);
hold on;
yline(piRmsPathError_mm, '--', 'PI controller', 'LineWidth', 1.5);
xline(0.80, ':', 'true value');
grid on;
xlabel('right motor time constant the MPC believes (s)');
ylabel('RMS path error (mm)');
title('MPC path error when its motor model is wrong');
