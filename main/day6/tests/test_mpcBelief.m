clear; 
clc;

testFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(testFolder, '..', 'src'));
addpath(fullfile(testFolder, '..', '..', 'src'));

p = defaultParams();
p.controller = 'mpc';

% test 1: with no belief field, results are unchanged (README: 24.02 s, 8.7 mm)
logTruth = simulateRobot(p);
assert(abs(logTruth.metrics.time - 24.02) < 0.05, 'baseline lap time changed');
assert(abs(1000 * logTruth.metrics.rmsCrossTrack - 8.7) < 0.2, 'baseline path error changed');

% test 2: stating the true values explicitly gives identical results
p.mpcBelief.tauLeft = p.tauLeft;
p.mpcBelief.tauRight = p.tauRight;
logSame = simulateRobot(p);
assert(abs(logSame.metrics.rmsCrossTrack - logTruth.metrics.rmsCrossTrack) < 1e-12, 'explicit belief differs');

% test 3: a lag-blind MPC tracks the path far worse (about 2.6 times in the study)
p.mpcBelief.tauLeft = 0.05;
p.mpcBelief.tauRight = 0.05;
logBlind = simulateRobot(p);
assert(logBlind.metrics.rmsCrossTrack > 2 * logTruth.metrics.rmsCrossTrack, 'lag-blind test failed');

disp('all mpcBelief tests passed');
