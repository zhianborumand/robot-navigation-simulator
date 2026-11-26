clear; clc;
testFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(testFolder, '..', 'src'));         % day 6 functions
addpath(fullfile(testFolder, '..', '..', 'src'));   % shared functions

p = defaultParams();
path = makePath([3 0], [0 0]);
model.tauLeft = 0.3;  model.tauRight = 0.3;  model.maxSpeed = 0.4;
model.wheelBase = 0.2;  model.dt = 0.02;
U = zeros(2*p.mpc.N, 1);

% test 1: on the path and facing along it -> drive forwards, roughly straight
[dL, dR, Unew] = mpcController([0.5 0 0 0.3 0.3], [0.75; 0.75], U, path, 0.5, p.mpc, model);
assert(dL > 0.3 && dR > 0.3, 'forward drive test failed');
assert(abs(dL - dR) < 0.1, 'straight drive test failed');
assert(all(abs(Unew) <= 1 + 1e-12), 'duty limit test failed');

% test 2: robot 0.2 m left of the path -> turn right (left wheel faster)
[dL, dR] = mpcController([0.5 0.2 0 0.3 0.3], [0.75; 0.75], U, path, 0.5, p.mpc, model);
assert(dL > dR, 'turn back to path (from left) test failed');

% test 3: robot 0.2 m right of the path -> turn left
[dL, dR] = mpcController([0.5 -0.2 0 0.3 0.3], [0.75; 0.75], U, path, 0.5, p.mpc, model);
assert(dR > dL, 'turn back to path (from right) test failed');

% test 4: facing backwards -> spin round, wheels in opposite directions or very unequal
[dL, dR] = mpcController([0.5 0 pi 0 0], [0; 0], U, path, 0.5, p.mpc, model);
assert(abs(dL - dR) > 0.3, 'turn-around test failed');

disp('all mpcController tests passed');
