function log = simulateRobot(p)
% SIMULATEROBOT  Runs one complete simulation and returns everything that happened.
%   Input:  parameter struct from defaultParams (edit fields to change the scenario).
%   Output: log struct with time histories, the reference path and a metrics struct.
%
%   Each step follows the same order as full_simulation stage 2:
%     1. control      navController + piController, open loop, or mpcController
%     2. motors       motorModel for each wheel
%     3. true motion  differential-drive kinematics (position, then heading)
%     4. encoders     encoderModel for each wheel (quantisation, noise, radius error)
%     5. odometry     odometryUpdate, the robot's own estimate of where it is
%   The true state is kept separately from the estimate so the two can be compared.

    if ~isempty(p.seed)
        rng(p.seed);
    end

    dt = p.dt;
    time = 0:dt:p.T;
    nSteps = length(time);
    W = p.nav.wheelBase;
    path = makePath(p.waypoints, p.startPose(1:2));
    useMPC = strcmpi(p.controller, 'mpc');
    usePI = strcmpi(p.controller, 'pi');

    %% motors and encoders
    maxSpeedNominal = p.nav.wheelMax;
    maxSpeedLeft = p.efficiencyLeft * maxSpeedNominal;
    maxSpeedRight = p.efficiencyRight * maxSpeedNominal;
    distancePerTickAssumed = 2*pi*p.wheelRadiusAssumed / p.ticksPerRev;
    distancePerTickLeftActual = 2*pi*p.wheelRadiusLeftActual / p.ticksPerRev;
    distancePerTickRightActual = 2*pi*p.wheelRadiusRightActual / p.ticksPerRev;

    %% states
    x = p.startPose(1);  y = p.startPose(2);  theta = p.startPose(3);
    xEst = x;  yEst = y;  thetaEst = theta;
    targetIndex = 1;
    integralLeft = 0;  integralRight = 0;
    dutyLeft = 0;  dutyRight = 0;
    sProgress = 0;

    mpcModel.tauLeft = p.tauLeft;
    mpcModel.tauRight = p.tauRight;

        if isfield(p, 'mpcBelief')          % optional: what the MPC BELIEVES (default: the truth)
        if isfield(p.mpcBelief, 'tauLeft')
            mpcModel.tauLeft = p.mpcBelief.tauLeft;
        end
        if isfield(p.mpcBelief, 'tauRight')
            mpcModel.tauRight = p.mpcBelief.tauRight;
        end
    end
    
    mpcModel.maxSpeed = maxSpeedNominal;
    mpcModel.wheelBase = W;
    mpcModel.dt = dt;
    mpcEvery = max(1, round(p.mpc.Ts / dt));
    Uplan = zeros(2 * p.mpc.N, 1);

    %% storage
    z = zeros(1, nSteps);
    log.time = time;
    log.x = z;  log.y = z;  log.theta = z;
    log.xEst = z;  log.yEst = z;  log.thetaEst = z;
    log.speedLeft = z;  log.speedRight = z;
    log.measuredSpeedLeft = z;  log.measuredSpeedRight = z;
    log.dutyLeft = z;  log.dutyRight = z;
    log.vLeftCmd = nan(1, nSteps);  log.vRightCmd = nan(1, nSteps);
    log.crossTrack = z;  log.locError = z;  log.progress = z;
    log.trueDistanceLeft = z;  log.trueDistanceRight = z;
    log.tickCountLeft = z;  log.tickCountRight = z;
    log.x(1) = x;  log.y(1) = y;  log.theta(1) = theta;
    log.xEst(1) = xEst;  log.yEst(1) = yEst;  log.thetaEst(1) = thetaEst;
    log.mpcPredX = cell(1, nSteps);  log.mpcPredY = cell(1, nSteps);
    log.mpcRefX = cell(1, nSteps);  log.mpcRefY = cell(1, nSteps);

    finished = false;
    lastStep = 1;

    for k = 2:nSteps

        % what the controller believes about position and wheel speed
        if p.navigateFromEstimate
            xNav = xEst;  yNav = yEst;  thetaNav = thetaEst;
        else
            xNav = x;  yNav = y;  thetaNav = theta;
        end
        if p.useEncoderSpeed
            vLeftFb = log.measuredSpeedLeft(k-1);
            vRightFb = log.measuredSpeedRight(k-1);
        else
            vLeftFb = log.speedLeft(k-1);
            vRightFb = log.speedRight(k-1);
        end

        %% 1. control
        if useMPC
            [sProgress, ~] = pathProgress(path, xNav, yNav, sProgress - 0.05, sProgress + 0.30);
            distanceToGoal = sqrt((path.points(end,1) - xNav)^2 + (path.points(end,2) - yNav)^2);
            if sProgress > path.total - 0.5 && distanceToGoal <= p.nav.tolerance
                finished = true;
                break;
            end
            if mod(k-2, mpcEvery) == 0
                state = [xNav yNav thetaNav vLeftFb vRightFb];
                [dutyLeft, dutyRight, Uplan, info] = mpcController(state, [dutyLeft; dutyRight], Uplan, path, sProgress, p.mpc, mpcModel);
                log.mpcPredX{k} = info.predX;  log.mpcPredY{k} = info.predY;
                log.mpcRefX{k} = info.refX;  log.mpcRefY{k} = info.refY;
            end
        else
            [vLeftCmd, vRightCmd, targetIndex, finished] = navController(xNav, yNav, thetaNav, p.waypoints, targetIndex, p.nav);
            if finished
                break;
            end
            if usePI
                [dutyLeft, integralLeft] = piController(vLeftCmd, vLeftFb, integralLeft, p.Kp, p.Ki, dt);
                [dutyRight, integralRight] = piController(vRightCmd, vRightFb, integralRight, p.Kp, p.Ki, dt);
            else
                dutyLeft = vLeftCmd / maxSpeedNominal;
                dutyRight = vRightCmd / maxSpeedNominal;
            end
            log.vLeftCmd(k) = vLeftCmd;
            log.vRightCmd(k) = vRightCmd;
        end

        %% 2. motors
        log.speedLeft(k) = motorModel(log.speedLeft(k-1), dutyLeft, maxSpeedLeft, p.tauLeft, dt);
        log.speedRight(k) = motorModel(log.speedRight(k-1), dutyRight, maxSpeedRight, p.tauRight, dt);

        %% 3. true motion
        v = (log.speedRight(k) + log.speedLeft(k)) / 2;
        omega = (log.speedRight(k) - log.speedLeft(k)) / W;
        x = x + v * cos(theta) * dt;
        y = y + v * sin(theta) * dt;
        theta = theta + omega * dt;

        %% 4. encoders
        log.trueDistanceLeft(k) = log.trueDistanceLeft(k-1) + log.speedLeft(k) * dt;
        log.trueDistanceRight(k) = log.trueDistanceRight(k-1) + log.speedRight(k) * dt;
        log.tickCountLeft(k) = encoderModel(log.trueDistanceLeft(k), log.trueDistanceLeft(k-1), log.tickCountLeft(k-1), distancePerTickLeftActual, p.noiseStd);
        log.tickCountRight(k) = encoderModel(log.trueDistanceRight(k), log.trueDistanceRight(k-1), log.tickCountRight(k-1), distancePerTickRightActual, p.noiseStd);
        ticksLeft = log.tickCountLeft(k) - log.tickCountLeft(k-1);
        ticksRight = log.tickCountRight(k) - log.tickCountRight(k-1);
        log.measuredSpeedLeft(k) = ticksLeft * distancePerTickAssumed / dt;
        log.measuredSpeedRight(k) = ticksRight * distancePerTickAssumed / dt;

        %% 5. odometry
        [xEst, yEst, thetaEst] = odometryUpdate(xEst, yEst, thetaEst, ticksLeft, ticksRight, distancePerTickAssumed, W);

        %% record
        log.x(k) = x;  log.y(k) = y;  log.theta(k) = theta;
        log.xEst(k) = xEst;  log.yEst(k) = yEst;  log.thetaEst(k) = thetaEst;
        log.dutyLeft(k) = dutyLeft;  log.dutyRight(k) = dutyRight;
        log.locError(k) = sqrt((xEst - x)^2 + (yEst - y)^2);
        [log.progress(k), log.crossTrack(k)] = pathProgress(path, x, y);
        lastStep = k;
    end

    %% trim to the steps that actually ran
    n = lastStep;
    names = fieldnames(log);
    for i = 1:numel(names)
        if numel(log.(names{i})) == nSteps
            log.(names{i}) = log.(names{i})(1:n);
        end
    end

    log.n = n;
    log.path = path;
    log.params = p;
    log.finished = finished;
    log.metrics = computeMetrics(log, p, finished);
end

function m = computeMetrics(log, p, finished)
    n = log.n;
    m.completed = finished;
    m.time = log.time(n);
    dx = diff(log.x);
    dy = diff(log.y);
    m.distanceTravelled = sum(sqrt(dx.^2 + dy.^2));
    m.finalGoalError = sqrt((log.x(n) - log.path.points(end,1))^2 + (log.y(n) - log.path.points(end,2))^2);
    m.rmsCrossTrack = sqrt(mean(log.crossTrack.^2));
    m.maxCrossTrack = max(abs(log.crossTrack));
    m.rmsLocError = sqrt(mean(log.locError.^2));
    m.maxLocError = max(log.locError);
    m.finalLocError = log.locError(n);
    m.finalHeadingErrorDeg = atan2(sin(log.thetaEst(n) - log.theta(n)), cos(log.thetaEst(n) - log.theta(n))) * 180/pi;
    if strcmpi(p.controller, 'mpc')
        m.rmsSpeedTracking = NaN;
    else
        m.rmsSpeedTracking = sqrt(mean([(log.vLeftCmd(2:n) - log.speedLeft(2:n)).^2, (log.vRightCmd(2:n) - log.speedRight(2:n)).^2]));
    end
    m.rmsDutyChange = sqrt(mean([diff(log.dutyLeft).^2, diff(log.dutyRight).^2]));
    m.meanAbsDuty = mean([abs(log.dutyLeft(2:n)), abs(log.dutyRight(2:n))]);
end
