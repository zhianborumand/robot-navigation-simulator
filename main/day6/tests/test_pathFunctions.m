clear; clc;
testFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(testFolder, '..', 'src'));         % day 6 functions
addpath(fullfile(testFolder, '..', '..', 'src'));   % shared functions

tol = 1e-9;
path = makePath([2 0; 2 2; 0 2; 0 0], [0 0]);

% test 1: the square is 8 m long with 4 segments
assert(abs(path.total - 8) < tol && path.nSeg == 4, 'path length test failed');

% test 2: point and heading half way along the second side
[px, py, h] = pathPoint(path, 3);
assert(abs(px - 2) < tol && abs(py - 1) < tol && abs(h - pi/2) < tol, 'pathPoint test failed');

% test 3: arc length is clamped at the ends
[px, py] = pathPoint(path, 99);
assert(abs(px) < tol && abs(py) < tol, 'pathPoint clamp test failed');

% test 4: a point 0.1 m left of the first side (positive y) has cross-track +0.1
[s, ct] = pathProgress(path, 1.0, 0.1);
assert(abs(s - 1.0) < tol && abs(ct - 0.1) < tol, 'left cross-track test failed');

% test 5: a point 0.1 m right of the first side has cross-track -0.1
[~, ct] = pathProgress(path, 1.0, -0.1);
assert(abs(ct + 0.1) < tol, 'right cross-track test failed');

% test 6: a search window stops progress jumping to the end of the closed course
[s, ~] = pathProgress(path, 0.01, 0.0, 0, 0.5);
assert(s < 0.5, 'search window test failed');

disp('all path function tests passed');
