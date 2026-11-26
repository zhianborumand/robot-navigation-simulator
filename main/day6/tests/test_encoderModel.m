clear; clc;
testFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(testFolder, '..', 'src'));         % day 6 functions
addpath(fullfile(testFolder, '..', '..', 'src'));   % shared functions

distancePerTick = 2*pi*0.033/360;              % about 0.000576 m per tick

% test 1: exactly 10 ticks of travel from zero gives 10 ticks
count = encoderModel(10*distancePerTick + 1e-12, 0, 0, distancePerTick, 0);
assert(count == 10, 'whole-tick test failed');

% test 2: leftover fractions are carried forward, not lost
% 0.4 of a tick per step for 10 steps must count 4 ticks in total
count = 0;
distance = 0;
for k = 1:10
    previous = distance;
    distance = distance + 0.4*distancePerTick;
    count = encoderModel(distance, previous, count, distancePerTick, 0);
end
assert(count == 4, 'fraction carry test failed');

% test 3: reversing the wheel counts down
count = encoderModel(-5.5*distancePerTick, 0, 0, distancePerTick, 0);
assert(count == -6, 'reverse test failed');   % floor(-5.5) = -6

% test 4: noise with a fixed seed is repeatable and stays whole numbers
rng(3);
a = encoderModel(0.01, 0, 0, distancePerTick, 2);
rng(3);
b = encoderModel(0.01, 0, 0, distancePerTick, 2);
assert(a == b && a == round(a), 'noise repeatability test failed');

disp('all encoderModel tests passed');
