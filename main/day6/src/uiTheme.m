function C = uiTheme()
% UITHEME  Shared colour palette for every figure and the app, so the project has one look.

    C.bgFig    = [0.03 0.04 0.08];
    C.bgAxes   = [0.02 0.03 0.07];
    C.bgPanel  = [0.06 0.08 0.14];
    C.bgPanel2 = [0.08 0.10 0.18];
    C.edge     = [0.25 0.40 0.75];
    C.grid     = [0.30 0.38 0.58];
    C.axis     = [0.50 0.60 0.80];
    C.text     = [0.88 0.93 1.00];
    C.label    = [0.68 0.82 1.00];
    C.value    = [1.00 0.95 0.65];
    C.button   = [0.12 0.24 0.45];
    C.button2  = [0.10 0.35 0.70];
    C.button3  = [0.18 0.18 0.28];
    C.statusOK  = [0.70 0.92 1.00];
    C.statusRun = [1.00 0.90 0.45];

    C.reference = [0.85 0.88 1.00];   % reference path
    C.truePath  = [0.30 0.80 1.00];   % true trajectory (cyan)
    C.estimate  = [1.00 0.60 0.15];   % encoder estimate (orange)
    C.mpc       = [1.00 0.30 0.70];   % MPC run / prediction (pink)
    C.pi        = [0.30 0.80 1.00];   % PI run (cyan)
    C.open      = [0.60 0.65 0.75];   % open loop (grey)
    C.left      = [0.35 0.65 1.00];   % left wheel
    C.right     = [1.00 0.40 0.40];   % right wheel
    C.good      = [0.35 0.95 0.55];
end
