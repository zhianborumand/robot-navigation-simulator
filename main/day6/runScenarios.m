% RUNSCENARIOS  Runs the full comparison study and saves the results table and figures.
%   Every scenario uses the same defaults and changes one thing at a time.
%   Output: results/scenario_results.csv and results/*.png

clear;
clc;
close all;

rootFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(rootFolder, 'src'));
addpath(fullfile(rootFolder, '..', 'src'));
outFolder = fullfile(rootFolder, 'results');
if ~isfolder(outFolder)
    mkdir(outFolder);
end
C = uiTheme();

%% scenario list: {group, name, field/value pairs}
S = {
    'A controller', 'open loop',                {'controller','open'}
    'A controller', 'PI',                       {'controller','pi'}
    'A controller', 'MPC',                      {'controller','mpc'}
    'B course',     'slalom PI',                {'controller','pi','course','slalom'}
    'B course',     'slalom MPC',               {'controller','mpc','course','slalom'}
    'B course',     'warehouse PI',             {'controller','pi','course','warehouse'}
    'B course',     'warehouse MPC',            {'controller','mpc','course','warehouse'}
    'B course',     'figure8 PI',               {'controller','pi','course','figure8'}
    'B course',     'figure8 MPC',              {'controller','mpc','course','figure8'}
    'C motor',      'weak right motor PI',      {'controller','pi','efficiencyRight',0.85}
    'C motor',      'weak right motor MPC',     {'controller','mpc','efficiencyRight',0.85}
    'D sensing',    'encoder speed PI',         {'controller','pi','useEncoderSpeed',true}
    'D sensing',    'encoder speed MPC',        {'controller','mpc','useEncoderSpeed',true}
    'D sensing',    'odometry nav PI',          {'controller','pi','navigateFromEstimate',true}
    'D sensing',    'odometry nav MPC',         {'controller','mpc','navigateFromEstimate',true}
    'D sensing',    'odometry nav + noise PI',  {'controller','pi','navigateFromEstimate',true,'noiseStd',0.5}
    'D sensing',    'odometry nav + noise MPC', {'controller','mpc','navigateFromEstimate',true,'noiseStd',0.5}
    'D sensing',    'odometry nav + worn wheel PI',  {'controller','pi','navigateFromEstimate',true,'wheelRadiusRightActual',0.0325}
    'D sensing',    'odometry nav + worn wheel MPC', {'controller','mpc','navigateFromEstimate',true,'wheelRadiusRightActual',0.0325}
    };

nS = size(S, 1);
logs = cell(nS, 1);
group = strings(nS, 1);
name = strings(nS, 1);
completed = false(nS, 1);
time_s = zeros(nS, 1);
rmsPath_mm = zeros(nS, 1);
maxPath_mm = zeros(nS, 1);
goal_mm = zeros(nS, 1);
rmsOdo_mm = zeros(nS, 1);
finalOdo_mm = zeros(nS, 1);
meanDuty = zeros(nS, 1);
dutyChange_pct = zeros(nS, 1);

for i = 1:nS
    p = defaultParams();
    pairs = S{i,3};
    for j = 1:2:numel(pairs)
        p.(pairs{j}) = pairs{j+1};
    end
    p.waypoints = courseWaypoints(p.course);
    tic;
    logs{i} = simulateRobot(p);
    m = logs{i}.metrics;
    fprintf('%-32s %5.1f s   path rms %6.1f mm   (%.1f s to run)\n', S{i,2}, m.time, m.rmsCrossTrack*1000, toc);

    group(i) = S{i,1};
    name(i) = S{i,2};
    completed(i) = m.completed;
    time_s(i) = m.time;
    rmsPath_mm(i) = m.rmsCrossTrack * 1000;
    maxPath_mm(i) = m.maxCrossTrack * 1000;
    goal_mm(i) = m.finalGoalError * 1000;
    rmsOdo_mm(i) = m.rmsLocError * 1000;
    finalOdo_mm(i) = m.finalLocError * 1000;
    meanDuty(i) = m.meanAbsDuty;
    dutyChange_pct(i) = m.rmsDutyChange * 100;
end

results = table(group, name, completed, time_s, rmsPath_mm, maxPath_mm, goal_mm, rmsOdo_mm, finalOdo_mm, meanDuty, dutyChange_pct);
disp(results);
writetable(results, fullfile(outFolder, 'scenario_results.csv'));

%% figure 1: controller comparison on the square
fig1 = figure('Name', 'controller comparison', 'NumberTitle', 'off', 'Color', C.bgFig, 'Position', [80 80 1300 620]);
ax = axes('Parent', fig1, 'Position', [0.05 0.10 0.40 0.80]);
styleAxes(ax, C);
axis(ax, 'equal');
ref = logs{1}.path.points;
plot(ax, ref(:,1), ref(:,2), '--', 'Color', [C.reference 0.6], 'LineWidth', 1.2);
cols = {C.open, C.pi, C.mpc};
for i = 1:3
    plot(ax, logs{i}.x, logs{i}.y, 'Color', cols{i}, 'LineWidth', 2);
end
axis(ax, [-0.3 2.3 -0.3 2.3]);
xlabel(ax, 'x (m)');
ylabel(ax, 'y (m)');
title(ax, 'square course: open loop vs PI vs MPC', 'FontSize', 12);
lg = legend(ax, {'reference', 'open loop', 'PI', 'MPC'}, 'Location', 'southoutside', 'Orientation', 'horizontal');
set(lg, 'TextColor', C.text, 'Color', C.bgPanel, 'EdgeColor', C.edge);

ax2 = axes('Parent', fig1, 'Position', [0.62 0.58 0.34 0.32]);
styleAxes(ax2, C);
b = bar(ax2, [rmsPath_mm(1:3) maxPath_mm(1:3)]);
b(1).FaceColor = C.truePath;
b(2).FaceColor = C.mpc;
set(ax2, 'XTick', 1:3, 'XTickLabel', {'open', 'PI', 'MPC'});
ylabel(ax2, 'path error (mm)');
title(ax2, 'path error: rms (cyan) and max (pink)');

ax3 = axes('Parent', fig1, 'Position', [0.62 0.12 0.34 0.32]);
styleAxes(ax3, C);
bar(ax3, time_s(1:3), 'FaceColor', C.value);
set(ax3, 'XTick', 1:3, 'XTickLabel', {'open', 'PI', 'MPC'});
ylabel(ax3, 'time (s)');
title(ax3, 'lap time');
exportgraphics(fig1, fullfile(outFolder, 'controller_comparison.png'), 'BackgroundColor', 'current', 'Resolution', 150);

%% figure 2: PI vs MPC on every course
fig2 = figure('Name', 'courses', 'NumberTitle', 'off', 'Color', C.bgFig, 'Position', [100 100 1500 420]);
courseIdx = [2 3; 4 5; 6 7; 8 9];
courseNames = {'square', 'slalom', 'warehouse', 'figure 8'};
for c = 1:4
    ax = axes('Parent', fig2, 'Position', [0.03 + (c-1)*0.245, 0.12, 0.21, 0.74]);
    styleAxes(ax, C);
    axis(ax, 'equal');
    lp = logs{courseIdx(c,1)};
    lm = logs{courseIdx(c,2)};
    plot(ax, lp.path.points(:,1), lp.path.points(:,2), '--', 'Color', [C.reference 0.6], 'LineWidth', 1);
    plot(ax, lp.x, lp.y, 'Color', C.pi, 'LineWidth', 1.8);
    plot(ax, lm.x, lm.y, 'Color', C.mpc, 'LineWidth', 1.8);
    title(ax, sprintf('%s   PI %.0f mm | MPC %.0f mm', courseNames{c}, lp.metrics.rmsCrossTrack*1000, lm.metrics.rmsCrossTrack*1000), 'FontSize', 10);
end
annotation(fig2, 'textbox', [0.30 0.92 0.40 0.06], 'String', 'rms path error, PI (cyan) vs MPC (pink)', 'Color', C.text, 'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontSize', 12, 'FontWeight', 'bold');
exportgraphics(fig2, fullfile(outFolder, 'course_comparison.png'), 'BackgroundColor', 'current', 'Resolution', 150);

%% figure 3: what happens when the robot steers from its own odometry
fig3 = figure('Name', 'sensing', 'NumberTitle', 'off', 'Color', C.bgFig, 'Position', [120 120 1300 560]);
pairsIdx = [15 17 19];
labels = {'ideal 360-tick encoders', 'tick noise (0.5 per step)', 'right wheel worn by 0.5 mm'};
for c = 1:3
    ax = axes('Parent', fig3, 'Position', [0.04 + (c-1)*0.325, 0.12, 0.28, 0.74]);
    styleAxes(ax, C);
    axis(ax, 'equal');
    L = logs{pairsIdx(c)};
    plot(ax, L.path.points(:,1), L.path.points(:,2), '--', 'Color', [C.reference 0.6], 'LineWidth', 1);
    plot(ax, L.x, L.y, 'Color', C.truePath, 'LineWidth', 2);
    plot(ax, L.xEst, L.yEst, '--', 'Color', C.estimate, 'LineWidth', 1.5);
    axis(ax, [-0.6 2.6 -0.6 2.6]);
    title(ax, sprintf('%s\nends %.0f mm from goal', labels{c}, L.metrics.finalGoalError*1000), 'FontSize', 10);
end
annotation(fig3, 'textbox', [0.20 0.92 0.60 0.06], 'String', 'MPC steering from odometry: true path (cyan) vs where the robot thinks it is (orange)', 'Color', C.text, 'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontSize', 12, 'FontWeight', 'bold');
exportgraphics(fig3, fullfile(outFolder, 'odometry_navigation.png'), 'BackgroundColor', 'current', 'Resolution', 150);

%% single-run summaries
f = plotResults(logs{2}, 'PI controller, square course');
exportgraphics(f, fullfile(outFolder, 'summary_pi_square.png'), 'BackgroundColor', 'current', 'Resolution', 150);
f = plotResults(logs{3}, 'MPC controller, square course');
exportgraphics(f, fullfile(outFolder, 'summary_mpc_square.png'), 'BackgroundColor', 'current', 'Resolution', 150);

fprintf('\nresults saved in %s\n', outFolder);
