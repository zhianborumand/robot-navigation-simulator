% MPC_FULL_SIMULATION  Day 6: the complete robot with encoders, odometry and a choice of controller.
%
%   Builds on main/full_simulation.m (stage 2: navigation, motors, PI):
%     stage 3  wheel encoders and odometry, true and estimated pose kept separate
%     stage 4  controllers can use encoder speed and steer from the odometry estimate
%     stage 5  model predictive control as an alternative to navController + PI
%
%   The loop lives in day6/src/simulateRobot.m and uses the functions in main/src,
%   so this script, runScenarios.m and day7/RobotNavigatorApp.m run the same model.
%   Change the settings below and run.

clear;
clc;
close all;

here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'src'));          % day 6 functions
addpath(fullfile(here, '..', 'src'));    % shared functions (motor, PI, navigation, encoder, odometry)

p = defaultParams();

%% scenario
p.course = 'square';                  % 'square', 'slalom', 'warehouse', 'figure8'
p.waypoints = courseWaypoints(p.course);
p.controller = 'mpc';                 % 'open', 'pi' or 'mpc'

%% motors (left and right can differ)
p.tauLeft = 0.30;
p.tauRight = 0.80;
p.efficiencyRight = 1.0;              % 0.85 = right motor 15% weaker

%% sensors and what the controller can see
p.ticksPerRev = 360;
p.wheelRadiusRightActual = 0.033;     % 0.0325 = right wheel worn by 0.5 mm
p.noiseStd = 0;                       % random tick error per step
p.useEncoderSpeed = false;
p.navigateFromEstimate = false;

%% run
log = simulateRobot(p);
m = log.metrics;

fprintf('controller: %s, course: %s\n', p.controller, p.course);
fprintf('completed: %d, time: %.2f s, distance: %.2f m\n', m.completed, m.time, m.distanceTravelled);
fprintf('path error rms / max: %.1f / %.1f mm\n', m.rmsCrossTrack*1000, m.maxCrossTrack*1000);
fprintf('odometry error rms / final: %.1f / %.1f mm\n', m.rmsLocError*1000, m.finalLocError*1000);

plotResults(log);
