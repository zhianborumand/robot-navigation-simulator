function fig = plotResults(log, titleText)
% PLOTRESULTS  One-page summary of a simulateRobot run in the project theme.
%   Trajectory (reference, true, estimate), cross-track error, localisation error,
%   wheel speeds and PWM duties, plus a metrics panel.

    if nargin < 2
        titleText = sprintf('%s controller, %s course', upper(log.params.controller), log.params.course);
    end
    C = uiTheme();
    m = log.metrics;
    t = log.time;

    fig = figure('Name', titleText, 'NumberTitle', 'off', 'Color', C.bgFig, 'Position', [60 60 1400 800]);

    %% trajectory
    ax1 = axes('Parent', fig, 'Position', [0.04 0.08 0.46 0.84]);
    styleAxes(ax1, C);
    axis(ax1, 'equal');
    plot(ax1, log.path.points(:,1), log.path.points(:,2), '--', 'Color', [C.reference 0.6], 'LineWidth', 1.2);
    plot(ax1, log.path.points(2:end,1), log.path.points(2:end,2), 'o', 'Color', C.value, 'MarkerSize', 8, 'LineWidth', 1.5);
    plot(ax1, log.x, log.y, '-', 'Color', C.truePath, 'LineWidth', 2.2);
    plot(ax1, log.xEst, log.yEst, '--', 'Color', C.estimate, 'LineWidth', 1.4);
    plot(ax1, log.x(end), log.y(end), 'o', 'MarkerFaceColor', C.truePath, 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
    pad = 0.4;
    allX = [log.path.points(:,1); log.x(:)];
    allY = [log.path.points(:,2); log.y(:)];
    axis(ax1, [min(allX)-pad max(allX)+pad min(allY)-pad max(allY)+pad]);
    xlabel(ax1, 'x (m)');
    ylabel(ax1, 'y (m)');
    title(ax1, titleText, 'FontSize', 13);
    lg = legend(ax1, {'reference path', 'waypoints', 'true path', 'encoder estimate'}, 'Location', 'best');
    set(lg, 'TextColor', C.text, 'Color', C.bgPanel, 'EdgeColor', C.edge);

    %% cross-track and localisation error
    ax2 = axes('Parent', fig, 'Position', [0.56 0.72 0.25 0.20]);
    styleAxes(ax2, C);
    plot(ax2, t, log.crossTrack * 1000, 'Color', C.truePath, 'LineWidth', 1.3);
    plot(ax2, t, log.locError * 1000, 'Color', C.estimate, 'LineWidth', 1.3);
    ylabel(ax2, 'error (mm)');
    title(ax2, 'path error (cyan) and odometry error (orange)');

    %% wheel speeds
    ax3 = axes('Parent', fig, 'Position', [0.56 0.42 0.25 0.20]);
    styleAxes(ax3, C);
    plot(ax3, t, log.speedLeft, 'Color', C.left, 'LineWidth', 1.3);
    plot(ax3, t, log.speedRight, 'Color', C.right, 'LineWidth', 1.3);
    if ~all(isnan(log.vLeftCmd))
        plot(ax3, t, log.vLeftCmd, ':', 'Color', C.left);
        plot(ax3, t, log.vRightCmd, ':', 'Color', C.right);
    end
    ylabel(ax3, 'speed (m/s)');
    title(ax3, 'wheel speeds (dotted = command)');

    %% duties
    ax4 = axes('Parent', fig, 'Position', [0.56 0.12 0.25 0.20]);
    styleAxes(ax4, C);
    plot(ax4, t, log.dutyLeft * 100, 'Color', C.left, 'LineWidth', 1.3);
    plot(ax4, t, log.dutyRight * 100, 'Color', C.right, 'LineWidth', 1.3);
    ylim(ax4, [-110 110]);
    xlabel(ax4, 'time (s)');
    ylabel(ax4, 'duty (%)');
    title(ax4, 'PWM duty (blue = left, red = right)');
    linkaxes([ax2 ax3 ax4], 'x');
    xlim(ax2, [0 max(t(end), 1)]);

    %% metrics panel
    if m.completed
        status = 'completed';
    else
        status = 'NOT completed';
    end
    lines = {
        sprintf('%-11s %s', 'status', status)
        sprintf('%-11s %.2f s', 'time', m.time)
        sprintf('%-11s %.2f m', 'distance', m.distanceTravelled)
        ''
        'PATH TRACKING'
        sprintf('%-11s %.1f mm', ' rms', m.rmsCrossTrack*1000)
        sprintf('%-11s %.1f mm', ' max', m.maxCrossTrack*1000)
        sprintf('%-11s %.1f mm', ' goal', m.finalGoalError*1000)
        ''
        'ODOMETRY'
        sprintf('%-11s %.1f mm', ' rms', m.rmsLocError*1000)
        sprintf('%-11s %.1f mm', ' final', m.finalLocError*1000)
        sprintf('%-11s %.2f deg', ' heading', m.finalHeadingErrorDeg)
        ''
        'CONTROL EFFORT'
        sprintf('%-11s %.2f', ' |duty|', m.meanAbsDuty)
        sprintf('%-11s %.2f %%', ' d(duty)', m.rmsDutyChange*100)
        };
    annotation(fig, 'textbox', [0.83 0.12 0.16 0.80], 'String', lines, 'Interpreter', 'none', 'HorizontalAlignment', 'left', 'VerticalAlignment', 'top', 'FontName', 'Consolas', 'FontSize', 10, 'BackgroundColor', C.bgPanel, 'Color', C.text, 'EdgeColor', C.edge, 'Margin', 10);
end
