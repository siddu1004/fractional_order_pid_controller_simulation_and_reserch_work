function [dX, sig] = closed_loop_rhs(~, X, D)
%CLOSED_LOOP_RHS  Right-hand side of the closed-loop model (see simulate_flight).
%   D.P params, D.K controller, D.gamma/D.kappa rotor effects, D.line task flag.
P = D.P; K = D.K;
s  = X(1:12); fm = X(13:16); xc = X(17:end);
phi = s(1); dphi = s(2); th = s(3); dth = s(4); psi = s(5); dpsi = s(6);
dx = s(8); y = s(9); dy = s(10); z = s(11); dz = s(12);

% ---- trajectory planner (line along +x at y = 0) ----------------------------
[ref, vref] = planner(s, P, D.line);

% ---- PID / FOPID -------------------------------------------------------------
e = [ref(1)-phi; ref(2)-th; atan2(sin(ref(3)-psi), cos(ref(3)-psi)); ref(4)-z];
y_c = K.C*xc + K.D*e;
dxc = K.A*xc + K.B*e;
p_cmd  = sat(y_c(1), P.pq_max);
q_cmd  = sat(y_c(2), P.pq_max);
r_cmd  = sat(y_c(3), P.r_max);
vz_cmd = sat(y_c(4), P.vz_max);

% ---- Tello onboard loops ------------------------------------------------------
U   = P.m*(P.g + P.Kvz*(vz_cmd - dz))/max(cos(phi)*cos(th), 0.5);
tau = [P.Ixx*P.Kw*(p_cmd - dphi);
       P.Iyy*P.Kw*(q_cmd - dth);
       P.Izz*P.Kr*(r_cmd - dpsi)];
f_cmd = min(max(P.Minv*[U; tau], 0), P.fmax);

% ---- motor dynamics and masking tape -------------------------------------------
dfm   = (f_cmd - fm)/P.tau_m;
f_act = D.gamma .* fm;
Ut  = sum(f_act);
tx  = P.ry*f_act;
ty  = -P.rx*f_act;
tz  = P.ctau*(P.sigma.*D.kappa.')*f_act;

% ---- rigid-body dynamics (Newton-Euler, Prompt-1 form) ------------------------
ddphi = ((P.Iyy-P.Izz)*dth*dpsi + tx)/P.Ixx;
ddth  = ((P.Izz-P.Ixx)*dphi*dpsi + ty)/P.Iyy;
ddpsi = ((P.Ixx-P.Iyy)*dphi*dth + tz)/P.Izz;
ddx = (Ut/P.m)*(cos(psi)*sin(th)*cos(phi) + sin(psi)*sin(phi)) - P.kdrag/P.m*dx;
ddy = (Ut/P.m)*(sin(psi)*sin(th)*cos(phi) - cos(psi)*sin(phi)) - P.kdrag/P.m*dy;
ddz = (Ut/P.m)*cos(th)*cos(phi) - P.g - P.kdrag/P.m*dz;

dX = [dphi; ddphi; dth; ddth; dpsi; ddpsi; dx; ddx; dy; ddy; dz; ddz; dfm; dxc];

if nargout > 1
    sig.ref = ref; sig.e = e; sig.cmd = [p_cmd; q_cmd; r_cmd; vz_cmd];
    sig.f_act = f_act; sig.vref = vref;
end
end

function [ref, vref] = planner(s, P, line_mode)
T = P.task;
psi = s(5); dx = s(8); y = s(9); dy = s(10); x = s(7);
if line_mode
    psi_r = atan2(-y, T.L_la);                         % steer back onto the line
    vref = interp1(T.ey_tab, T.v_tab, min(abs(y), T.ey_tab(end)));
    if x >= T.L_line, vref = 0; end
else
    psi_r = 0; vref = 0;
end
ub =  cos(psi)*dx + sin(psi)*dy;                     % body forward speed
vb = -sin(psi)*dx + cos(psi)*dy;                     % body lateral speed (left)
th_r  = sat(T.k_v*(vref - ub)/P.g, T.ang_max);
phi_r = sat(T.k_v*vb/P.g, T.ang_max);
ref = [phi_r; th_r; psi_r; T.z_ref];
end

function v = sat(v, lim)
v = min(max(v, -lim), lim);
end
