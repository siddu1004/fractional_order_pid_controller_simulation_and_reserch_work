function R = check_stability(P, K)
%CHECK_STABILITY  Closed-loop eigenvalues at hover for one controller.
%
%   Because both controllers are realised as finite-dimensional state-space
%   systems (the FOPID through the Oustaloup filter), stability of the
%   implemented loop is decided directly by the eigenvalues of the Jacobian
%   of closed_loop_rhs at the hover equilibrium. Horizontal position x, y is
%   left out: in hover mode nothing feeds it back, so it only adds two
%   eigenvalues at exactly zero.
%
%   Returns R.eig, R.max_real (excluding the near-zero Oustaloup corner pole
%   at -1.8e-7 rad/s, reported separately), R.min_damping, R.stable.

D.P = P; D.K = K; D.gamma = ones(4,1); D.kappa = ones(4,1); D.line = false;
X0 = [zeros(12,1); P.m*P.g/4*ones(4,1); zeros(K.n,1)];
X0(11) = P.task.z_ref;
keep = setdiff(1:numel(X0), [7 9]);

f0 = closed_loop_rhs(0, X0, D);
if norm(f0) > 1e-8
    warning('check_stability:noteq', 'Hover point is not an equilibrium (|f| = %g).', norm(f0));
end
n = numel(keep); J = zeros(n);
for i = 1:n
    h = 1e-7*max(1, abs(X0(keep(i))));
    Xp = X0; Xp(keep(i)) = Xp(keep(i)) + h;
    Xm = X0; Xm(keep(i)) = Xm(keep(i)) - h;
    df = (closed_loop_rhs(0, Xp, D) - closed_loop_rhs(0, Xm, D))/(2*h);
    J(:,i) = df(keep);
end
ev = eig(J);
slow = abs(ev) < 1e-4;               % Oustaloup low-corner / integrator modes
R.eig = ev;
R.max_real = max(real(ev(~slow)));
R.slowest = ev(slow);
osc = ~slow & abs(imag(ev)) > 1e-6;
if any(osc)
    R.min_damping = min(-real(ev(osc))./abs(ev(osc)));
else
    R.min_damping = 1;
end
R.stable = all(real(ev(~slow)) < 0) && all(real(ev(slow)) <= 1e-9);
end
