function RobotNavigatorApp()
% ROBOTNAVIGATORAPP  Interactive mission control for the autonomous differential-drive robot.
%
%   Set up a scenario on the right, press RUN to simulate and watch it, or RACE to run
%   PI and MPC on the same course side by side. Drag the timeline to scrub through a run.
%   Space bar = play / pause.
%
%   Arena legend
%     cyan / pink body   true robot (PI / MPC)
%     orange ghost       where the robot THINKS it is (wheel-encoder odometry)
%     pink dots          MPC predicted path over its horizon
%     yellow dots        MPC reference points along the path
%
%   Base MATLAB only (R2022b). All physics comes from day6/src/simulateRobot.m.

    rootFolder = fileparts(mfilename('fullpath'));
    addpath(fullfile(rootFolder, '..', 'day6', 'src'));   % simulation, MPC, plotting
    addpath(fullfile(rootFolder, '..', 'src'));           % shared functions
    C = uiTheme();

    %% shared state
    S.runs = {};             % simulateRobot logs being shown (1 = single, 2 = race)
    S.runNames = {};
    S.planIdx = {};          % for each step, the index of the latest MPC plan
    S.frame = 1;
    S.nFrames = 1;
    S.playing = false;
    S.speed = 2;
    S.follow = false;
    S.dirty = true;
    H = struct();

    %% figure
    fig = figure('Name', 'Robot Navigator  |  differential-drive robot, PI vs MPC', 'NumberTitle', 'off', 'Color', C.bgFig, 'Position', [40 40 1440 860], 'MenuBar', 'none', 'ToolBar', 'figure', 'Renderer', 'opengl', 'KeyPressFcn', @onKey, 'CloseRequestFcn', @onClose);

    uicontrol('Parent', fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.015 0.955 0.50 0.035], 'String', 'AUTONOMOUS ROBOT NAVIGATOR', 'BackgroundColor', C.bgFig, 'ForegroundColor', C.text, 'FontSize', 15, 'FontWeight', 'bold', 'HorizontalAlignment', 'left');
    uicontrol('Parent', fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.30 0.958 0.22 0.028], 'String', 'motors | encoders | odometry | PI | MPC', 'BackgroundColor', C.bgFig, 'ForegroundColor', C.label, 'FontSize', 9, 'HorizontalAlignment', 'right');

    %% arena
    ax = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.035 0.30 0.48 0.65], 'Color', C.bgAxes, 'XColor', C.axis, 'YColor', C.axis, 'FontSize', 9, 'Box', 'on', 'DataAspectRatio', [1 1 1]);
    hold(ax, 'on');
    xlabel(ax, 'x (m)', 'Color', C.label);
    ylabel(ax, 'y (m)', 'Color', C.label);
    ax.Toolbar.Visible = 'off';
    disableDefaultInteractivity(ax);

    %% timeline
    H.timeline = uicontrol('Parent', fig, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.035 0.222 0.40 0.022], 'Min', 1, 'Max', 2, 'Value', 1, 'SliderStep', [0.01 0.1], 'BackgroundColor', [0.15 0.18 0.26], 'Callback', @onScrub);
    addlistener(H.timeline, 'ContinuousValueChange', @onScrub);
    H.timeLabel = uicontrol('Parent', fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.44 0.219 0.075 0.026], 'String', 't = 0.00 s', 'BackgroundColor', C.bgFig, 'ForegroundColor', C.value, 'FontName', 'Consolas', 'FontSize', 10);

    %% mini plots
    H.axErr = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.035 0.05 0.22 0.12]);
    styleAxes(H.axErr, C);
    title(H.axErr, 'path error (mm)', 'FontSize', 9);
    H.axDuty = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.295 0.05 0.22 0.12]);
    styleAxes(H.axDuty, C);
    title(H.axDuty, 'PWM duty (%)', 'FontSize', 9);
    H.axErr.Toolbar.Visible = 'off';
    H.axDuty.Toolbar.Visible = 'off';

    %% telemetry / results panel
    hud = uipanel('Parent', fig, 'Units', 'normalized', 'Position', [0.535 0.27 0.205 0.68], 'BackgroundColor', C.bgPanel, 'BorderType', 'line', 'HighlightColor', C.edge, 'ForegroundColor', C.edge, 'Title', ' TELEMETRY ', 'FontSize', 9, 'FontWeight', 'bold');
    H.telemetry = uicontrol('Parent', hud, 'Style', 'text', 'Units', 'normalized', 'Position', [0.04 0.50 0.92 0.48], 'String', '', 'HorizontalAlignment', 'left', 'BackgroundColor', C.bgPanel, 'ForegroundColor', C.text, 'FontName', 'Consolas', 'FontSize', 10);
    uicontrol('Parent', hud, 'Style', 'text', 'Units', 'normalized', 'Position', [0.04 0.455 0.92 0.03], 'String', '------------- RESULTS -------------', 'BackgroundColor', C.bgPanel, 'ForegroundColor', C.edge, 'FontName', 'Consolas', 'FontSize', 9);
    H.results = uicontrol('Parent', hud, 'Style', 'text', 'Units', 'normalized', 'Position', [0.04 0.02 0.92 0.43], 'String', 'press RUN or RACE', 'HorizontalAlignment', 'left', 'BackgroundColor', C.bgPanel, 'ForegroundColor', C.value, 'FontName', 'Consolas', 'FontSize', 10);

    %% control panel
    cp = uipanel('Parent', fig, 'Units', 'normalized', 'Position', [0.755 0.27 0.23 0.68], 'BackgroundColor', C.bgPanel, 'BorderType', 'line', 'HighlightColor', C.edge, 'ForegroundColor', C.edge, 'Title', ' MISSION SET-UP ', 'FontSize', 9, 'FontWeight', 'bold');
    rowH = 0.052;
    y0 = 0.94;

    H.course = addPopup(y0, 'Course', {'Square', 'Slalom', 'Warehouse', 'Figure 8'}, 1);
    H.course.Callback = @onCourse;
    H.controller = addPopup(y0 - rowH, 'Controller', {'MPC', 'PI', 'Open loop'}, 1);
    H.encSpeed = addCheck(y0 - 2*rowH, 'PI/MPC use encoder speed', false);
    H.navEst = addCheck(y0 - 2.7*rowH, 'Steer from odometry estimate', false);
    H.showPlan = addCheck(y0 - 3.4*rowH, 'Show MPC prediction', true);
    H.showPlan.Callback = @(~,~) drawFrame(S.frame);
    sectionLabel(y0 - 4.3*rowH, 'MOTORS');
    [H.tauR, H.tauRlbl] = addSlider(y0 - 5.0*rowH, 'Right motor tau (s)', 0.1, 1.5, 0.8, '%.2f');
    [H.effR, H.effRlbl] = addSlider(y0 - 6.0*rowH, 'Right motor strength (%)', 60, 100, 100, '%.0f');
    sectionLabel(y0 - 7.0*rowH, 'ENCODERS');
    H.tpr = addPopup(y0 - 7.7*rowH, 'Ticks per rev', {'90', '180', '360', '1024', '4096'}, 3);
    [H.noise, H.noiselbl] = addSlider(y0 - 8.7*rowH, 'Tick noise (std/step)', 0, 1, 0, '%.2f');
    [H.wear, H.wearlbl] = addSlider(y0 - 9.7*rowH, 'Right wheel wear (mm)', 0, 1, 0, '%.2f');
    sectionLabel(y0 - 10.7*rowH, 'CONTROLLERS');
    [H.N, H.Nlbl] = addSlider(y0 - 11.4*rowH, 'MPC horizon N (x0.1 s)', 5, 30, 15, '%.0f');
    [H.Kp, H.Kplbl] = addSlider(y0 - 12.4*rowH, 'PI Kp', 0.5, 8, 3, '%.1f');
    [H.Ki, H.Kilbl] = addSlider(y0 - 13.4*rowH, 'PI Ki', 0, 15, 6, '%.1f');
        sectionLabel(y0 - 14.4*rowH, 'MPC MOTOR MODEL');
    [H.mpcBeliefL, H.mpcBeliefLlbl] = addSlider(y0 - 15.1*rowH, 'MPC believes left tau (% of true)', 5, 200, 100, '%.0f');
    [H.mpcBeliefR, H.mpcBeliefRlbl] = addSlider(y0 - 16.1*rowH, 'MPC believes right tau (% of true)', 5, 200, 100, '%.0f');
    uicontrol('Parent', cp, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.05 0.015 0.90 0.05], 'String', 'Restore defaults', 'BackgroundColor', C.button3, 'ForegroundColor', C.text, 'FontSize', 9, 'Callback', @onDefaults);

    %% transport buttons
    by = 0.165;
    bh = 0.05;
    gap = 0.004;
    bx = 0.535;
    uicontrol('Parent', fig, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [bx by 0.058 bh], 'String', 'RUN', 'FontWeight', 'bold', 'FontSize', 11, 'BackgroundColor', C.button2, 'ForegroundColor', 'w', 'Callback', @onRun);
    bx = bx + 0.058 + gap;
    uicontrol('Parent', fig, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [bx by 0.085 bh], 'String', 'RACE  PI vs MPC', 'FontWeight', 'bold', 'FontSize', 10, 'BackgroundColor', [0.45 0.12 0.35], 'ForegroundColor', 'w', 'Callback', @onRace);
    bx = bx + 0.085 + gap;
    H.pauseBtn = uicontrol('Parent', fig, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [bx by 0.058 bh], 'String', 'PAUSE', 'FontSize', 10, 'BackgroundColor', C.button, 'ForegroundColor', C.text, 'Callback', @onPause);
    bx = bx + 0.058 + gap;
    uicontrol('Parent', fig, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [bx by 0.058 bh], 'String', 'RESET', 'FontSize', 10, 'BackgroundColor', C.button, 'ForegroundColor', C.text, 'Callback', @onReset);
    bx = bx + 0.058 + gap;
    H.camBtn = uicontrol('Parent', fig, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [bx by 0.072 bh], 'String', 'Camera: overview', 'FontSize', 9, 'BackgroundColor', C.button3, 'ForegroundColor', C.text, 'Callback', @onCamera);
    bx = bx + 0.072 + gap;
    uicontrol('Parent', fig, 'Style', 'text', 'Units', 'normalized', 'Position', [bx by+0.026 0.044 0.022], 'String', 'speed', 'BackgroundColor', C.bgFig, 'ForegroundColor', C.label, 'FontSize', 9);
    H.speedPop = uicontrol('Parent', fig, 'Style', 'popupmenu', 'Units', 'normalized', 'Position', [bx by 0.044 0.025], 'String', {'0.5x', '1x', '2x', '4x', '8x'}, 'Value', 3, 'BackgroundColor', [0.10 0.12 0.20], 'ForegroundColor', C.value, 'Callback', @onSpeed);
    bx = bx + 0.044 + gap;
    uicontrol('Parent', fig, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [bx by 0.052 bh], 'String', 'Snapshot', 'FontSize', 9, 'BackgroundColor', C.button3, 'ForegroundColor', C.text, 'Callback', @onSnapshot);

    %% status bar
    sp = uipanel('Parent', fig, 'Units', 'normalized', 'Position', [0.535 0.05 0.45 0.095], 'BackgroundColor', C.bgPanel2, 'BorderType', 'line', 'HighlightColor', C.edge, 'Title', '');
    H.status = uicontrol('Parent', sp, 'Style', 'text', 'Units', 'normalized', 'Position', [0.02 0.10 0.96 0.80], 'String', '', 'HorizontalAlignment', 'left', 'BackgroundColor', C.bgPanel2, 'ForegroundColor', C.statusOK, 'FontName', 'Consolas', 'FontSize', 10);

    %% start
    drawArena();
    setStatus('Ready. Pick a scenario and press RUN, or RACE to compare PI and MPC on the same course.', 'ok');
    onRun();

    %% ===================== callbacks =====================

    function onRun(~, ~)
        S.playing = false;
        p = readParams();
        setStatus(sprintf('Simulating %s on the %s course ...', controllerName(p.controller), p.course), 'run');
        drawnow;
        tic;
        S.runs = {simulateRobot(p)};
        S.runNames = {controllerName(p.controller)};
        setStatus(sprintf('%s simulated in %.1f s of compute. Playing. Space = pause, drag the timeline to scrub.', S.runNames{1}, toc), 'ok');
        startPlayback();
    end

    function onRace(~, ~)
        S.playing = false;
        p = readParams();
        setStatus(sprintf('Racing PI and MPC on the %s course ...', p.course), 'run');
        drawnow;
        p.controller = 'pi';
        rPI = simulateRobot(p);
        p.controller = 'mpc';
        rMPC = simulateRobot(p);
        S.runs = {rPI, rMPC};
        S.runNames = {'PI', 'MPC'};
        setStatus('Race: PI (cyan) vs MPC (pink), identical robot, course and sensors.', 'ok');
        startPlayback();
    end

    function startPlayback()
        S.planIdx = cell(1, numel(S.runs));
        S.nFrames = 0;
        for r = 1:numel(S.runs)
            S.planIdx{r} = latestPlanIndex(S.runs{r});
            S.nFrames = max(S.nFrames, S.runs{r}.n);
        end
        S.dirty = false;
        drawArena();
        buildRunGraphics();
        set(H.timeline, 'Min', 1, 'Max', max(S.nFrames, 2), 'Value', 1, 'SliderStep', [min(1, 1/max(S.nFrames-1,1)) min(1, 50/max(S.nFrames-1,1))]);
        showResults();
        S.frame = 1;
        drawFrame(1);
        play();
    end

    function play()
        if S.frame >= S.nFrames
            S.frame = 1;
        end
        S.playing = true;
        set(H.pauseBtn, 'String', 'PAUSE');
        dt = S.runs{1}.params.dt;
        k0 = S.frame;
        t0 = tic;
        while S.playing && ishandle(fig)
            k = min(S.nFrames, k0 + round(S.speed * toc(t0) / dt));
            if k ~= S.frame
                S.frame = k;
                drawFrame(k);
            end
            drawnow;
            if k >= S.nFrames
                break;
            end
        end
        if ishandle(fig)
            S.playing = false;
            set(H.pauseBtn, 'String', 'PLAY');
        end
    end

    function onPause(~, ~)
        if isempty(S.runs)
            return;
        end
        if S.playing
            S.playing = false;
        else
            play();
        end
    end

    function onReset(~, ~)
        S.playing = false;
        S.frame = 1;
        if ~isempty(S.runs)
            drawFrame(1);
        end
        set(H.pauseBtn, 'String', 'PLAY');
    end

    function onScrub(src, ~)
        if isempty(S.runs)
            return;
        end
        S.playing = false;
        S.frame = max(1, min(S.nFrames, round(get(src, 'Value'))));
        drawFrame(S.frame);
        set(H.pauseBtn, 'String', 'PLAY');
    end

    function onCamera(~, ~)
        S.follow = ~S.follow;
        if S.follow
            set(H.camBtn, 'String', 'Camera: follow');
        else
            set(H.camBtn, 'String', 'Camera: overview');
            setOverview();
        end
        drawFrame(S.frame);
    end

    function onSpeed(src, ~)
        speeds = [0.5 1 2 4 8];
        S.speed = speeds(get(src, 'Value'));
        if S.playing
            S.playing = false;
            drawnow;
            play();
        end
    end

    function onCourse(~, ~)
        S.playing = false;
        S.runs = {};
        drawArena();
        set(H.results, 'String', 'course changed: press RUN or RACE');
        set(H.telemetry, 'String', '');
        cla(H.axErr);
        cla(H.axDuty);
    end

    function onKey(~, evt)
        if strcmp(evt.Key, 'space')
            onPause();
        end
    end

    function onDefaults(~, ~)
        set(H.course, 'Value', 1);
        set(H.controller, 'Value', 1);
        set(H.encSpeed, 'Value', 0);
        set(H.navEst, 'Value', 0);
        set(H.tpr, 'Value', 3);
        setSlider(H.tauR, H.tauRlbl, 0.8, '%.2f');
        setSlider(H.effR, H.effRlbl, 100, '%.0f');
        setSlider(H.noise, H.noiselbl, 0, '%.2f');
        setSlider(H.wear, H.wearlbl, 0, '%.2f');
        setSlider(H.N, H.Nlbl, 15, '%.0f');
        setSlider(H.Kp, H.Kplbl, 3, '%.1f');
        setSlider(H.Ki, H.Kilbl, 6, '%.1f');
        setSlider(H.mpcBeliefL, H.mpcBeliefLlbl, 100, '%.0f');
        setSlider(H.mpcBeliefR, H.mpcBeliefRlbl, 100, '%.0f');
        onCourse();
        setStatus('Defaults restored.', 'ok');
    end

    function onSnapshot(~, ~)
        outFolder = fullfile(rootFolder, 'results');
        if ~isfolder(outFolder)
            mkdir(outFolder);
        end
        file = fullfile(outFolder, ['app_' datestr(now, 'yyyymmdd_HHMMSS') '.png']);
        frame = getframe(fig);
        imwrite(frame.cdata, file);
        setStatus(['Saved ' file], 'ok');
    end

    function onClose(~, ~)
        S.playing = false;
        delete(fig);
    end

    %% ===================== simulation set-up =====================

    function p = readParams()
        p = defaultParams();
        courses = {'square', 'slalom', 'warehouse', 'figure8'};
        p.course = courses{get(H.course, 'Value')};
        p.waypoints = courseWaypoints(p.course);
        controllers = {'mpc', 'pi', 'open'};
        p.controller = controllers{get(H.controller, 'Value')};
        p.useEncoderSpeed = logical(get(H.encSpeed, 'Value'));
        p.navigateFromEstimate = logical(get(H.navEst, 'Value'));
        p.tauRight = get(H.tauR, 'Value');
        p.efficiencyRight = get(H.effR, 'Value') / 100;
        tprList = [90 180 360 1024 4096];
        p.ticksPerRev = tprList(get(H.tpr, 'Value'));
        p.noiseStd = get(H.noise, 'Value');
        p.wheelRadiusRightActual = p.wheelRadiusAssumed - get(H.wear, 'Value') / 1000;
        p.mpc.N = round(get(H.N, 'Value'));
        p.Kp = get(H.Kp, 'Value');
        p.Ki = get(H.Ki, 'Value');
        p.mpcBelief.tauLeft  = p.tauLeft  * get(H.mpcBeliefL, 'Value') / 100;
        p.mpcBelief.tauRight = p.tauRight * get(H.mpcBeliefR, 'Value') / 100;
    end

    function name = controllerName(c)
        switch c
            case 'mpc'
                name = 'MPC';
            case 'pi'
                name = 'PI';
            otherwise
                name = 'Open loop';
        end
    end

    function idx = latestPlanIndex(L)
        idx = zeros(1, L.n);
        last = 0;
        for j = 1:L.n
            if ~isempty(L.mpcPredX{j})
                last = j;
            end
            idx(j) = last;
        end
    end

    %% ===================== drawing =====================

    function drawArena()
        cla(ax);
        courses = {'square', 'slalom', 'warehouse', 'figure8'};
        wp = courseWaypoints(courses{get(H.course, 'Value')});
        pts = [0 0; wp];
        pad = 0.6;
        H.bounds = [min(pts(:,1))-pad, max(pts(:,1))+pad, min(pts(:,2))-pad, max(pts(:,2))+pad];
        b = H.bounds;

        % floor and grid
        patch(ax, [b(1) b(2) b(2) b(1)], [b(3) b(3) b(4) b(4)], C.bgAxes, 'EdgeColor', 'none');
        for gx = ceil(b(1)/0.25)*0.25 : 0.25 : b(2)
            major = abs(gx - round(gx)) < 1e-9;
            line(ax, [gx gx], b(3:4), 'Color', [C.grid 0.10 + 0.18*major], 'LineWidth', 0.5 + 0.5*major);
        end
        for gy = ceil(b(3)/0.25)*0.25 : 0.25 : b(4)
            major = abs(gy - round(gy)) < 1e-9;
            line(ax, b(1:2), [gy gy], 'Color', [C.grid 0.10 + 0.18*major], 'LineWidth', 0.5 + 0.5*major);
        end

        % reference path with a soft glow
        plot(ax, pts(:,1), pts(:,2), '-', 'Color', [C.reference 0.07], 'LineWidth', 10);
        plot(ax, pts(:,1), pts(:,2), '--', 'Color', [C.reference 0.55], 'LineWidth', 1.2);

        % start pad and waypoints
        patch(ax, 0.12*[-1 1 1 -1], 0.12*[-1 -1 1 1], C.good, 'FaceAlpha', 0.12, 'EdgeColor', C.good, 'LineWidth', 1);
        text(ax, 0, -0.2, 'START', 'Color', C.good, 'FontSize', 8, 'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'Clipping', 'on');
        for j = 1:size(wp, 1)
            plot(ax, wp(j,1), wp(j,2), 'o', 'MarkerSize', 13, 'Color', [C.value 0.9], 'LineWidth', 1.2);
            plot(ax, wp(j,1), wp(j,2), '.', 'MarkerSize', 9, 'Color', C.value);
            text(ax, wp(j,1) + 0.09, wp(j,2) + 0.11, num2str(j), 'Color', C.value, 'FontSize', 9, 'FontWeight', 'bold', 'Clipping', 'on');
        end
        setOverview();
        H.runGfx = {};
    end

    function setOverview()
        b = H.bounds;
        xlim(ax, b(1:2));
        ylim(ax, b(3:4));
    end

    function buildRunGraphics()
        cols = {C.pi, C.mpc};
        H.runGfx = cell(1, numel(S.runs));
        for r = 1:numel(S.runs)
            L = S.runs{r};
            if numel(S.runs) == 1
                switch L.params.controller
                    case 'mpc'
                        col = C.mpc;
                    case 'pi'
                        col = C.pi;
                    otherwise
                        col = C.open;
                end
            else
                col = cols{r};
            end
            g.col = col;
            g.trail = plot(ax, L.x(1), L.y(1), '-', 'Color', col, 'LineWidth', 2.2);
            g.estTrail = plot(ax, L.xEst(1), L.yEst(1), '--', 'Color', [C.estimate 0.85], 'LineWidth', 1.2);
            g.ref = plot(ax, NaN, NaN, '.', 'Color', C.value, 'MarkerSize', 9);
            g.pred = plot(ax, NaN, NaN, '.-', 'Color', [C.mpc 0.9], 'MarkerSize', 10, 'LineWidth', 0.8);
            g.ghost = drawRobot(ax, C.estimate, 0.10, '--');
            g.body = drawRobot(ax, col, 0.85, '-');
            H.runGfx{r} = g;
        end

        % mini plots
        cla(H.axErr);
        cla(H.axDuty);
        H.errCursor = gobjects(1);
        H.dutyCursor = gobjects(1);
        for r = 1:numel(S.runs)
            L = S.runs{r};
            plot(H.axErr, L.time, abs(L.crossTrack) * 1000, 'Color', H.runGfx{r}.col, 'LineWidth', 1.1);
        end
        L = S.runs{end};
        plot(H.axDuty, L.time, L.dutyLeft * 100, 'Color', C.left, 'LineWidth', 1);
        plot(H.axDuty, L.time, L.dutyRight * 100, 'Color', C.right, 'LineWidth', 1);
        tEnd = S.runs{1}.params.dt * (S.nFrames - 1);
        xlim(H.axErr, [0 max(tEnd, 1)]);
        xlim(H.axDuty, [0 max(tEnd, 1)]);
        ylim(H.axDuty, [-110 110]);
        yl = ylim(H.axErr);
        H.errCursor = plot(H.axErr, [0 0], [0 max(yl(2), 1)], '-', 'Color', [1 1 1 0.6]);
        H.dutyCursor = plot(H.axDuty, [0 0], [-110 110], '-', 'Color', [1 1 1 0.6]);
        if numel(S.runs) == 2
            title(H.axDuty, 'MPC duty (%)  blue = left, red = right', 'FontSize', 9);
        else
            title(H.axDuty, 'PWM duty (%)  blue = left, red = right', 'FontSize', 9);
        end
        title(H.axErr, 'path error |cross-track| (mm)', 'FontSize', 9);
    end

    function g = drawRobot(parent, col, alpha, edgeStyle)
        % robot at true scale: 0.20 m track, 66 mm wheels
        g = hgtransform('Parent', parent);
        [cx, cy] = roundedRect(0.24, 0.16, 0.035);
        patch('Parent', g, 'XData', cx, 'YData', cy, 'FaceColor', col, 'FaceAlpha', alpha*0.55, 'EdgeColor', col, 'LineWidth', 1.4, 'LineStyle', edgeStyle);
        wheelX = [-0.033 0.033 0.033 -0.033];
        wheelY = [-0.012 -0.012 0.012 0.012];
        patch('Parent', g, 'XData', wheelX, 'YData', wheelY + 0.1, 'FaceColor', [0.08 0.08 0.10], 'FaceAlpha', min(1, alpha + 0.1), 'EdgeColor', col, 'LineWidth', 1, 'LineStyle', edgeStyle);
        patch('Parent', g, 'XData', wheelX, 'YData', wheelY - 0.1, 'FaceColor', [0.08 0.08 0.10], 'FaceAlpha', min(1, alpha + 0.1), 'EdgeColor', col, 'LineWidth', 1, 'LineStyle', edgeStyle);
        patch('Parent', g, 'XData', [0.13 0.07 0.07], 'YData', [0 0.035 -0.035], 'FaceColor', 'w', 'FaceAlpha', alpha, 'EdgeColor', 'none');
        th = linspace(0, 2*pi, 20);
        patch('Parent', g, 'XData', -0.08 + 0.015*cos(th), 'YData', 0.015*sin(th), 'FaceColor', [0.85 0.85 0.9], 'FaceAlpha', alpha, 'EdgeColor', 'none');
    end

    function drawFrame(k)
        if isempty(S.runs) || ~ishandle(fig)
            return;
        end
        lines = {};
        for r = 1:numel(S.runs)
            L = S.runs{r};
            g = H.runGfx{r};
            j = min(k, L.n);
            set(g.body, 'Matrix', makehgtform('translate', [L.x(j) L.y(j) 0], 'zrotate', L.theta(j)));
            set(g.ghost, 'Matrix', makehgtform('translate', [L.xEst(j) L.yEst(j) 0], 'zrotate', L.thetaEst(j)));
            set(g.trail, 'XData', L.x(1:j), 'YData', L.y(1:j));
            set(g.estTrail, 'XData', L.xEst(1:j), 'YData', L.yEst(1:j));
            showEstimate = L.params.navigateFromEstimate || L.metrics.maxLocError > 0.01;
            set([g.ghost g.estTrail], 'Visible', onOff(showEstimate));

            pj = S.planIdx{r}(j);
            if pj > 0 && get(H.showPlan, 'Value')
                set(g.pred, 'XData', L.mpcPredX{pj}, 'YData', L.mpcPredY{pj});
                set(g.ref, 'XData', L.mpcRefX{pj}, 'YData', L.mpcRefY{pj});
            else
                set(g.pred, 'XData', NaN, 'YData', NaN);
                set(g.ref, 'XData', NaN, 'YData', NaN);
            end
            lines = [lines, telemetryLines(S.runNames{r}, L, j)]; %#ok<AGROW>
        end
        set(H.telemetry, 'String', lines);

        t = (k - 1) * S.runs{1}.params.dt;
        set(H.timeLabel, 'String', sprintf('t = %5.2f s', t));
        set(H.timeline, 'Value', k);
        set(H.errCursor, 'XData', [t t]);
        set(H.dutyCursor, 'XData', [t t]);

        if S.follow
            L = S.runs{end};
            j = min(k, L.n);
            xlim(ax, L.x(j) + [-0.9 0.9]);
            ylim(ax, L.y(j) + [-0.65 0.65]);
        end
    end

    function out = telemetryLines(name, L, j)
        out = {
            sprintf('[%s]  %s', name, ternary(j >= L.n && L.finished, 'FINISHED', 'running'))
            sprintf(' pose  %6.3f %6.3f %5.0f deg', L.x(j), L.y(j), atan2(sin(L.theta(j)), cos(L.theta(j)))*180/pi)
            sprintf(' odom  %6.3f %6.3f %5.1f mm', L.xEst(j), L.yEst(j), L.locError(j)*1000)
            sprintf(' wheel L %5.2f  R %5.2f m/s', L.speedLeft(j), L.speedRight(j))
            sprintf(' duty  L %4.0f%%   R %4.0f%%', L.dutyLeft(j)*100, L.dutyRight(j)*100)
            sprintf(' path  %5.1f mm off track', abs(L.crossTrack(j))*1000)
            ''
            };
    end

    function showResults()
        if numel(S.runs) == 1
            m = S.runs{1}.metrics;
            lines = {
                sprintf('%-15s %s', 'controller', S.runNames{1})
                sprintf('%-15s %s', 'status', ternary(m.completed, 'completed', 'NOT completed'))
                sprintf('%-15s %.2f s', 'lap time', m.time)
                sprintf('%-15s %.1f mm', 'path rms', m.rmsCrossTrack*1000)
                sprintf('%-15s %.1f mm', 'path max', m.maxCrossTrack*1000)
                sprintf('%-15s %.0f mm', 'goal error', m.finalGoalError*1000)
                sprintf('%-15s %.1f mm', 'odometry rms', m.rmsLocError*1000)
                sprintf('%-15s %.1f mm', 'odometry final', m.finalLocError*1000)
                sprintf('%-15s %.2f', 'mean |duty|', m.meanAbsDuty)
                };
        else
            a = S.runs{1}.metrics;
            b = S.runs{2}.metrics;
            lines = {
                sprintf('%-10s%7s%7s%6s', '', 'PI', 'MPC', 'diff')
                sprintf('%-10s%7.2f%7.2f%5.0f%%', 'time s', a.time, b.time, pct(a.time, b.time))
                sprintf('%-10s%7.1f%7.1f%5.0f%%', 'path rms', a.rmsCrossTrack*1000, b.rmsCrossTrack*1000, pct(a.rmsCrossTrack, b.rmsCrossTrack))
                sprintf('%-10s%7.1f%7.1f%5.0f%%', 'path max', a.maxCrossTrack*1000, b.maxCrossTrack*1000, pct(a.maxCrossTrack, b.maxCrossTrack))
                sprintf('%-10s%7.0f%7.0f', 'goal err', a.finalGoalError*1000, b.finalGoalError*1000)
                sprintf('%-10s%7.1f%7.1f', 'odom rms', a.rmsLocError*1000, b.rmsLocError*1000)
                sprintf('%-10s%7.2f%7.2f', '|duty|', a.meanAbsDuty, b.meanAbsDuty)
                sprintf('%-10s%7s%7s', 'finished', ternary(a.completed, 'yes', 'NO'), ternary(b.completed, 'yes', 'NO'))
                ''
                '(mm unless stated)'
                };
        end
        set(H.results, 'String', lines);
    end

    %% ===================== small helpers =====================

    function h = addPopup(yN, labelStr, items, def)
        uicontrol('Parent', cp, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05 yN-0.005 0.42 0.035], 'String', labelStr, 'BackgroundColor', C.bgPanel, 'ForegroundColor', C.label, 'FontSize', 9, 'HorizontalAlignment', 'left');
        h = uicontrol('Parent', cp, 'Style', 'popupmenu', 'Units', 'normalized', 'Position', [0.50 yN 0.45 0.035], 'String', items, 'Value', def, 'BackgroundColor', [0.10 0.12 0.20], 'ForegroundColor', C.value, 'FontSize', 9);
    end

    function h = addCheck(yN, labelStr, def)
        h = uicontrol('Parent', cp, 'Style', 'checkbox', 'Units', 'normalized', 'Position', [0.05 yN 0.90 0.033], 'String', labelStr, 'Value', def, 'BackgroundColor', C.bgPanel, 'ForegroundColor', C.text, 'FontSize', 9);
    end

    function sectionLabel(yN, str)
        uicontrol('Parent', cp, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05 yN 0.90 0.03], 'String', ['--  ' str '  --'], 'BackgroundColor', C.bgPanel, 'ForegroundColor', C.edge, 'FontSize', 8, 'FontWeight', 'bold');
    end

    function [sl, lbl] = addSlider(yN, labelStr, vmin, vmax, vdef, fmt)
        uicontrol('Parent', cp, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05 yN+0.016 0.70 0.03], 'String', labelStr, 'BackgroundColor', C.bgPanel, 'ForegroundColor', C.label, 'FontSize', 9, 'HorizontalAlignment', 'left');
        lbl = uicontrol('Parent', cp, 'Style', 'text', 'Units', 'normalized', 'Position', [0.75 yN+0.016 0.20 0.03], 'String', sprintf(fmt, vdef), 'BackgroundColor', C.bgPanel, 'ForegroundColor', C.value, 'FontSize', 9, 'HorizontalAlignment', 'right');
        sl = uicontrol('Parent', cp, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.05 yN-0.008 0.90 0.024], 'Min', vmin, 'Max', vmax, 'Value', vdef, 'BackgroundColor', [0.15 0.18 0.26]);
        sl.Callback = @(src, ~) set(lbl, 'String', sprintf(fmt, get(src, 'Value')));
        addlistener(sl, 'ContinuousValueChange', @(src, ~) set(lbl, 'String', sprintf(fmt, get(src, 'Value'))));
    end

    function setSlider(sl, lbl, v, fmt)
        set(sl, 'Value', v);
        set(lbl, 'String', sprintf(fmt, v));
    end

    function setStatus(msg, kind)
        if strcmp(kind, 'run')
            set(H.status, 'ForegroundColor', C.statusRun);
        else
            set(H.status, 'ForegroundColor', C.statusOK);
        end
        set(H.status, 'String', ['> ' msg]);
    end
end

%% ===================== local functions =====================

function [x, y] = roundedRect(len, wid, r)
    a = linspace(0, pi/2, 6);
    cx = len/2 - r;
    cy = wid/2 - r;
    x = [cx + r*cos(a), -cx + r*cos(a + pi/2), -cx + r*cos(a + pi), cx + r*cos(a + 3*pi/2)];
    y = [cy + r*sin(a), cy + r*sin(a + pi/2), -cy + r*sin(a + pi), -cy + r*sin(a + 3*pi/2)];
end

function s = onOff(tf)
    if tf
        s = 'on';
    else
        s = 'off';
    end
end

function out = ternary(cond, a, b)
    if cond
        out = a;
    else
        out = b;
    end
end

function v = pct(a, b)
    v = 100 * (b - a) / a;
end
