function P = tello_params()
%TELLO_PARAMS  Every physical, controller and scenario parameter in one place.
%
%   Values marked [PAPER] are taken directly from Rosmadi et al., Drones 2024,
%   8, 566. Values marked [EST] are engineering estimates: the paper gives no
%   plant data and no published Tello identification exists, so these are
%   scaled from the Crazyflie 2.x (27 g, 46 mm arm) by mass and arm length.
%   Replace the [EST] values with measured ones (e.g. bifilar pendulum for
%   inertia, thrust stand for rotor constants) when available.

%% ---------------- Rigid body (Tello EDU) ------------------------------------
P.m    = 0.080;      % [EST] kg, DJI spec ~80 g incl. battery and propellers
P.g    = 9.81;       % m/s^2
P.Ixx  = 7.0e-5;     % [EST] kg m^2
P.Iyy  = 7.0e-5;     % [EST] kg m^2
P.Izz  = 1.1e-4;     % [EST] kg m^2
P.L    = 0.060;      % [EST] m, centre-to-motor distance (X layout)
P.ctau = 0.006;      % [EST] m, rotor reaction-torque / thrust ratio
P.fmax = 0.45;       % [EST] N per rotor (thrust-to-weight ~2.3)
P.tau_m = 0.020;     % [EST] s, first-order motor/rotor lag ("Motor Dynamics", Fig. 4)
P.kdrag = 0.030;     % [EST] N s/m, linear translational drag

%% ---------------- Rotor layout (X configuration, z up, x forward, y left) --
% R1 front-right CCW, R2 rear-left CCW, R3 front-left CW, R4 rear-right CW
% (diagonal pairs share a spin direction, as on every quadrotor).
d = P.L/sqrt(2);
P.rx    = [ d, -d,  d, -d];
P.ry    = [-d,  d,  d, -d];
P.spin  = {'CCW','CCW','CW','CW'};
P.sigma = [-1, -1, +1, +1];      % sign of yaw reaction torque on the body
P.M     = [ones(1,4); P.ry; -P.rx; P.sigma*P.ctau];   % [U;tx;ty;tz] = M*f
P.Minv  = inv(P.M);

%% ---------------- Tello onboard firmware (identical for PID and FOPID) ------
% The paper's controllers run on a PC and command the Tello through the SDK;
% the Tello's own flight controller still damps body rates and vertical speed.
% It is modelled as integer-order proportional rate loops.
P.Kw    = 20;        % [EST] 1/s, roll/pitch rate loop
P.Kr    = 10;        % [EST] 1/s, yaw rate loop
P.Kvz   = 6;         % [EST] 1/s, vertical-speed loop
P.pq_max = 3.0;      % rad/s, roll/pitch rate-command limit
P.r_max  = 1.75;     % rad/s, yaw rate-command limit (100 deg/s)
P.vz_max = 1.0;      % m/s, vertical-speed command limit

%% ---------------- Paper controllers ------------------------------------------
P.lambda = 0.98;     % [PAPER] fractional integral order
P.mu     = 0.02;     % [PAPER] fractional derivative order
P.ous.N  = 5;        % [PAPER] refined Oustaloup order
P.ous.wl = 1e-5;     % [PAPER] rad/s
P.ous.wh = 1e5;      % [PAPER] rad/s
P.ous.b  = 10;       % [PAPER] Eq. 3
P.ous.d  = 9;        % [PAPER] Eq. 3
P.Tf     = 0.005;    % s, derivative filter of the integer PID (Kd*s/(Tf*s+1))

%% ---------------- Line-tracking task (Section 4.2 of the paper) -------------
% Speeds follow the authors' code (speedTab = [0 20 15 15 0 0] rc units,
% taken as cm/s): fast when centred, slower when off-centre, near-stop at the
% extremes. Steering is by yaw toward the line, like their 'curve' command.
P.task.L_line  = 15.0;    % m, line length (gives ~75-80 s nominal, paper: 73-137 s)
P.task.z_ref   = 1.0;     % m, hover height
P.task.ey_tab  = [0 0.05 0.10 0.25 0.35];          % |lateral offset| breakpoints, m
P.task.v_tab   = [0.20 0.20 0.15 0.15 0.03];       % commanded forward speed, m/s
P.task.L_la    = 0.6;     % m, steering look-ahead distance
P.task.k_v     = 1.5;     % 1/s, speed-to-tilt gain of the trajectory planner
P.task.ang_max = deg2rad(15);
P.task.T_max   = 250;     % s, give up (DNF) after this

%% ---------------- Masking-tape disturbance (default severity) --------------
P.tape.thrust_loss   = 0.12;  % 12 % thrust loss on a taped rotor (approved 10-15 %)
P.tape.drag_per_loss = 2.0;   % reaction torque per unit thrust rises by 2x the loss
                              % (12 % loss -> +24 % torque/thrust), [EST]
P.tape.sweep = [0 0.1 0.2 0.3 0.4 0.5];   % severity sweep (approved 0-50 %)

%% ---------------- Differential evolution (Section 3.3.1) -------------------
P.de.lb = [0 0 0];           % [PAPER code] bounds (0,10) for Kp, Ki, Kd
P.de.ub = [10 10 10];
P.de.pop = 20;
P.de.gens = 40;
P.de.F = 0.7;
P.de.CR = 0.9;
P.de.seed = 1;
P.de.T_episode = 40;         % s of line tracking per cost evaluation
P.de.wall_limit = 20;        % s, abandon very slow (unstable) evaluations

%% ---------------- Solver ------------------------------------------------------
P.sim.RelTol  = 1e-5;
P.sim.AbsTol  = 1e-7;
P.sim.MaxStep = 0.02;
P.sim.dt_log  = 0.05;        % s, logging grid
P.sim.wall_limit = 60;       % s of wall-clock per run before it is abandoned
end
