function out = simulate_flight(P, K, scen)
%SIMULATE_FLIGHT  Closed-loop Tello simulation (Fig. 4 architecture).
%
%   out = SIMULATE_FLIGHT(P, K, scen)
%     P    : tello_params()
%     K    : build_controller(...)
%     scen : struct with fields
%            .gamma       1x4 rotor thrust effectiveness (1 = healthy)
%            .kappa       1x4 reaction-torque multiplier (1 = healthy)
%            .mode        'line' (Section 4.2 line tracking) or 'hover'
%            .Tend        final time, s
%            .stop_at_end true -> stop when the end of the line is reached
%            .x0          (optional) initial 12-state vector
%
%   Signal chain (Fig. 4):
%     trajectory planner -> [roll, pitch, yaw, altitude] references
%     -> PID / FOPID (one per loop) -> rate & climb-rate setpoints
%     -> Tello onboard rate loops -> mixer -> motor dynamics
%     -> masking-tape effect (gamma, kappa) -> rigid-body dynamics
%
%   State: [phi dphi theta dtheta psi dpsi x dx y dy z dz | f1..f4 | xc]

if ~isfield(scen,'kappa'),       scen.kappa = ones(1,4); end
if ~isfield(scen,'stop_at_end'), scen.stop_at_end = false; end
if ~isfield(scen,'mode'),        scen.mode = 'line'; end
line_mode = strcmp(scen.mode,'line');

s0 = zeros(12,1);
s0(11) = P.task.z_ref;
if isfield(scen,'x0') && ~isempty(scen.x0), s0 = scen.x0(:); end
f_hover = P.m*P.g/4;
X0 = [s0; f_hover*ones(4,1); zeros(K.n,1)];

D.P = P; D.K = K; D.gamma = scen.gamma(:); D.kappa = scen.kappa(:);
D.line = line_mode;

tic_id = tic;
opts = odeset('RelTol',P.sim.RelTol,'AbsTol',P.sim.AbsTol, ...
    'MaxStep',P.sim.MaxStep, ...
    'Events',@(t,X) events(t,X,D,scen.stop_at_end), ...
    'OutputFcn',@(t,y,flag) wall_guard(t,y,flag,tic_id,P.sim.wall_limit));

tspan = 0:P.sim.dt_log:scen.Tend;
[t, X, te, ~, ie] = ode15s(@(t,X) closed_loop_rhs(t,X,D), tspan, X0, opts);

% ---- status -------------------------------------------------------------
out.status = 'ok';
out.t_complete = NaN;
if ~isempty(ie)
    if any(ie == 1), out.status = 'crash'; end
    if any(ie == 2), out.status = 'complete'; out.t_complete = te(find(ie==2,1)); end
end
if t(end) < scen.Tend - 1e-9 && strcmp(out.status,'ok')
    out.status = 'abandoned';         % wall-clock guard or solver failure
end
if line_mode && scen.stop_at_end && strcmp(out.status,'ok')
    out.status = 'dnf';
end
% append the exact event point so the log ends where the flight ended
if ~isempty(te) && te(end) > t(end) + 1e-9
    [~, Xe] = ode15s(@(tt,XX) closed_loop_rhs(tt,XX,D), [t(end) te(end)], X(end,:).', ...
        odeset('RelTol',P.sim.RelTol,'AbsTol',P.sim.AbsTol));
    t = [t; te(end)]; X = [X; Xe(end,:)];
end

% ---- logging --------------------------------------------------------------
n = numel(t);
out.t = t; out.X = X(:,1:12); out.fm = X(:,13:16);
out.ref = zeros(n,4); out.e = zeros(n,4); out.cmd = zeros(n,4);
out.f_act = zeros(n,4); out.vref = zeros(n,1);
for k = 1:n
    [~, sig] = closed_loop_rhs(t(k), X(k,:).', D);
    out.ref(k,:) = sig.ref.'; out.e(k,:) = sig.e.'; out.cmd(k,:) = sig.cmd.';
    out.f_act(k,:) = sig.f_act.'; out.vref(k) = sig.vref;
end
out.wall = toc(tic_id);
out.scen = scen; out.ctrl = K.type; out.gains = K.gains;
end

function [value, isterminal, direction] = events(~, X, D, stop_at_end)
crash = min([X(11) - 0.05, deg2rad(60) - abs(X(1)), deg2rad(60) - abs(X(3))]);
value = [crash; X(7) - D.P.task.L_line];
isterminal = [1; double(stop_at_end && D.line)];
direction = [-1; 1];
end

function stop = wall_guard(~, ~, flag, tic_id, limit)
stop = false;
if isempty(flag) && toc(tic_id) > limit, stop = true; end
end
