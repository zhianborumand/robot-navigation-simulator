clear; clc;
testFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(testFolder, '..', 'src'));         % day 6 functions
addpath(fullfile(testFolder, '..', '..', 'src'));   % shared functions

% test 1: open loop reproduces the Day 4 result (25.80 s, course completed)
p = defaultParams();
p.controller = 'open';
r = simulateRobot(p);
assert(r.metrics.completed && abs(r.metrics.time - 25.80) < 0.011, 'Day 4 open-loop regression failed');

% test 2: PI completes the course (26.50 s with the anti-windup piController)
p.controller = 'pi';
r = simulateRobot(p);
assert(r.metrics.completed && abs(r.metrics.time - 26.50) < 0.011, 'PI regression failed');

% test 3: a near-perfect encoder (1e7 ticks/rev) reproduces the true path
p.ticksPerRev = 1e7;
r = simulateRobot(p);
assert(r.metrics.maxLocError < 1e-6, 'perfect encoder test failed');

% test 4: 360 ticks/rev gives sub-millimetre odometry error on the square
p.ticksPerRev = 360;
r = simulateRobot(p);
assert(r.metrics.maxLocError < 1e-3, '360 tick odometry test failed');

% test 5: MPC completes the course and tracks the path more tightly than PI
rPI = r;
p.controller = 'mpc';
rMPC = simulateRobot(p);
assert(rMPC.metrics.completed, 'MPC did not complete the course');
assert(rMPC.metrics.rmsCrossTrack < rPI.metrics.rmsCrossTrack, 'MPC path tracking test failed');

% test 6: a 0.5 mm wheel radius error makes odometry drift by tens of centimetres
p.controller = 'pi';
p.wheelRadiusRightActual = 0.0325;
r = simulateRobot(p);
assert(r.metrics.finalLocError > 0.3, 'radius mismatch drift test failed');

disp('all simulateRobot tests passed');
