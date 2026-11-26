function [dutyLeft, dutyRight, U, info] = mpcController(state, uPrev, U, path, s, mpc, model)
% MPCCONTROLLER  Path-following model predictive controller for the differential-drive robot.
%   Replaces both the proportional navigation controller and the PI speed loops:
%   it chooses the two PWM duties directly, using a model of the robot AND its motors.
%
%   Inputs:  state  [x y heading vLeft vRight] (m, rad, m/s), as measured or estimated
%            uPrev  duties applied in the previous step [left; right]
%            U      previous optimal duty sequence (2N x 1), used as a warm start
%            path   reference path from makePath, s = current progress along it (m)
%            mpc    settings: N, Ts, qPos, qHead, qTerm, rU, rDu, vRef, Kv, iterations
%            model  what the controller BELIEVES about the robot: tauLeft, tauRight,
%                   maxSpeed, wheelBase, dt (simulation step)
%   Outputs: duties for this step, the new optimal sequence, and info for plotting.
%
%   Method: the nonlinear model is linearised along the previous optimal sequence
%   (linear time-varying MPC). The quadratic cost on path-tracking error and duty use
%   is minimised subject to -1 <= duty <= 1 with an accelerated projected-gradient
%   solver, so no Optimization Toolbox is needed.

    N = mpc.N;
    Ts = mpc.Ts;
    nz = 5;
    nu = 2;

    % motor model over one controller step (m simulation steps of the first-order lag)
    m = round(Ts / model.dt);
    aL = (1 - model.dt / model.tauLeft)^m;
    aR = (1 - model.dt / model.tauRight)^m;
    bL = (1 - aL) * model.maxSpeed;
    bR = (1 - aR) * model.maxSpeed;
    W = model.wheelBase;

    %% reference: points marching along the path, slowing down near the end
    Zr = zeros(nz, N);
    sRef = s;
    for i = 1:N
        vRef = min(mpc.vRef, mpc.Kv * (path.total - sRef));
        sRef = min(sRef + vRef * Ts, path.total);
        [Zr(1,i), Zr(2,i)] = pathPoint(path, sRef);
    end

    % heading reference from the direction between consecutive reference points
    prevX = state(1);
    prevY = state(2);
    lastHeading = state(3);
    for i = 1:N
        dx = Zr(1,i) - prevX;
        dy = Zr(2,i) - prevY;
        if sqrt(dx^2 + dy^2) > 1e-4
            h = atan2(dy, dx);
        else
            [~, ~, h] = pathPoint(path, s);
        end
        lastHeading = lastHeading + atan2(sin(h - lastHeading), cos(h - lastHeading));   % keep it continuous
        Zr(3,i) = lastHeading;
        prevX = Zr(1,i);
        prevY = Zr(2,i);
    end

    %% warm start: shift the previous solution by one step
    U = reshape(U, nu, N);
    U = [U(:,2:end), U(:,end)];
    U = min(max(U, -1), 1);

    %% roll the nonlinear model forward and build the linearised prediction Z = Z0 + G*(U - U0)
    Z0 = zeros(nz, N);
    G = zeros(nz*N, nu*N);
    z = state(:);
    blockRow = zeros(nz, nu*N);
    for i = 1:N
        x = z(1); y = z(2); th = z(3); vL = z(4); vR = z(5);
        uL = U(1,i); uR = U(2,i);

        vLn = aL * vL + bL * uL;
        vRn = aR * vR + bR * uR;
        v = (vLn + vRn) / 2;
        c = cos(th);
        sn = sin(th);

        A = eye(nz);
        A(1,3) = -Ts * v * sn;   A(1,4) = Ts * c * aL / 2;   A(1,5) = Ts * c * aR / 2;
        A(2,3) =  Ts * v * c;    A(2,4) = Ts * sn * aL / 2;  A(2,5) = Ts * sn * aR / 2;
        A(3,4) = -Ts * aL / W;   A(3,5) = Ts * aR / W;
        A(4,4) = aL;
        A(5,5) = aR;

        B = zeros(nz, nu);
        B(1,:) = Ts * c * [bL bR] / 2;
        B(2,:) = Ts * sn * [bL bR] / 2;
        B(3,:) = Ts * [-bL bR] / W;
        B(4,1) = bL;
        B(5,2) = bR;

        blockRow = A * blockRow;
        blockRow(:, nu*(i-1)+1:nu*i) = B;
        G(nz*(i-1)+1:nz*i, :) = blockRow;

        z = [x + Ts * v * c; y + Ts * v * sn; th + Ts * (vRn - vLn) / W; vLn; vRn];
        Z0(:,i) = z;
    end

    %% quadratic cost  J = (e0 + G*U)'Q(e0 + G*U) + rU*U'U + rDu*|D*U - c|^2
    qDiag = repmat([mpc.qPos; mpc.qPos; mpc.qHead; 0; 0], N, 1);
    qDiag(end-4:end-3) = mpc.qTerm;
    U0 = U(:);
    e0 = Z0(:) - G * U0 - Zr(:);

    D = eye(nu*N) - diag(ones(nu*N - nu, 1), -nu);   % duty change from one step to the next
    cPrev = zeros(nu*N, 1);
    cPrev(1:nu) = uPrev(:);

    GQ = G' .* qDiag';
    H = 2 * (GQ * G + mpc.rU * eye(nu*N) + mpc.rDu * (D' * D));
    f = 2 * (GQ * e0 - mpc.rDu * D' * cPrev);

    %% box-constrained QP: accelerated projected gradient (FISTA)
    Lip = norm(H);
    u = U0;
    w = u;
    t = 1;
    for it = 1:mpc.iterations
        uNew = min(max(w - (H * w + f) / Lip, -1), 1);
        tNew = (1 + sqrt(1 + 4 * t^2)) / 2;
        w = uNew + ((t - 1) / tNew) * (uNew - u);
        u = uNew;
        t = tNew;
    end

    U = u;
    dutyLeft = U(1);
    dutyRight = U(2);

    Zp = reshape(Z0(:) + G * (U - U0), nz, N);   % predicted trajectory with the new plan
    info.predX = Zp(1,:);
    info.predY = Zp(2,:);
    info.refX = Zr(1,:);
    info.refY = Zr(2,:);
end
