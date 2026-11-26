function p = defaultParams()
% DEFAULTPARAMS  Baseline settings for simulateRobot. Change fields after calling this.
%   The defaults reproduce the Day 4 / full_simulation stage 2 set-up:
%   square course, unequal motors, PI speed control, perfect position knowledge.

    %% time
    p.dt = 0.02;                  % simulation step (s)
    p.T = 80;                     % maximum simulated time (s)

    %% course
    p.course = 'square';
    p.waypoints = courseWaypoints(p.course);
    p.startPose = [0 0 0];        % x (m), y (m), heading (rad)

    %% navigation (proportional controller, used by 'open' and 'pi')
    p.nav.Kv = 0.8;
    p.nav.Ktheta = 2.0;
    p.nav.vMax = 0.35;
    p.nav.wheelMax = 0.40;
    p.nav.wheelBase = 0.20;
    p.nav.tolerance = 0.10;

    %% motors
    p.tauLeft = 0.30;
    p.tauRight = 0.80;
    p.efficiencyLeft = 1.0;       % 1.0 = nominal, 0.85 = 15% weaker motor
    p.efficiencyRight = 1.0;

    %% controller: 'open', 'pi' or 'mpc'
    p.controller = 'pi';
    p.Kp = 3;
    p.Ki = 6;

    %% model predictive controller
    p.mpc.N = 15;                 % horizon steps
    p.mpc.Ts = 0.10;              % controller step (s), horizon = N*Ts
    p.mpc.qPos = 40;              % weight on position error from the reference
    p.mpc.qHead = 0.3;            % weight on heading error
    p.mpc.qTerm = 120;            % weight on the final predicted position error
    p.mpc.rU = 0.02;              % weight on duty size
    p.mpc.rDu = 0.20;             % weight on duty change
    p.mpc.vRef = 0.35;            % reference speed along the path (m/s)
    p.mpc.Kv = 0.8;               % slows the reference near the finish
    p.mpc.iterations = 80;        % QP solver iterations

    %% wheel encoders
    p.ticksPerRev = 360;
    p.wheelRadiusAssumed = 0.033;
    p.wheelRadiusLeftActual = 0.033;
    p.wheelRadiusRightActual = 0.033;
    p.noiseStd = 0;               % random tick error per step (ticks)
    p.seed = 1;

    %% what the controllers are allowed to see
    p.useEncoderSpeed = false;        % speed feedback from encoders instead of true speed
    p.navigateFromEstimate = false;   % steer from odometry instead of true position
end
