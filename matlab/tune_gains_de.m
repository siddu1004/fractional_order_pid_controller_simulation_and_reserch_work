function T = tune_gains_de(P, type, rotors, use_parallel)
%TUNE_GAINS_DE  Differential-evolution tuning of [Kp Ki Kd] (Section 3.3.1).
%
%   The paper tunes the PID with differential evolution, cost = sum of
%   absolute errors over time, bounds (0,10). Its code evaluated the cost on
%   random numbers; here it is evaluated on the simulated drone flying the
%   line with the case's masking-tape disturbance for P.de.T_episode seconds.
%   For the FOPID, lambda = 0.98 and mu = 0.02 stay fixed as in the paper.
%
%   Strategy DE/rand/1/bin, population P.de.pop, P.de.gens generations.

if nargin < 4, use_parallel = true; end
D = numel(P.de.lb); NP = P.de.pop;
lb = P.de.lb; ub = P.de.ub;
rng(P.de.seed + 100*sum(rotors) + 7*strcmpi(type,'FOPID'));

Pc = P; Pc.sim.wall_limit = P.de.wall_limit;
sc = make_scenario(P, rotors, P.tape.thrust_loss, 'line', P.de.T_episode, false);
costf = @(g) episode_cost(Pc, type, g, sc);

pop = lb + rand(NP, D).*(ub - lb);
J = eval_pop(costf, pop, use_parallel);
hist = zeros(P.de.gens, 1);
for g = 1:P.de.gens
    trial = zeros(NP, D);
    for i = 1:NP
        idx = randperm(NP-1, 3); idx(idx >= i) = idx(idx >= i) + 1;
        v = pop(idx(1),:) + P.de.F*(pop(idx(2),:) - pop(idx(3),:));
        v = reflect(v, lb, ub);
        jr = randi(D);
        mask = rand(1, D) < P.de.CR; mask(jr) = true;
        u = pop(i,:); u(mask) = v(mask);
        trial(i,:) = u;
    end
    Jt = eval_pop(costf, trial, use_parallel);
    better = Jt <= J;
    pop(better,:) = trial(better,:); J(better) = Jt(better);
    hist(g) = min(J);
end
[T.J, ib] = min(J);
T.gains = pop(ib,:);
T.history = hist;
T.type = upper(type);
T.rotors = rotors;
end

function J = episode_cost(P, type, g, sc)
K = build_controller(type, g, P);
try
    o = simulate_flight(P, K, sc);
catch
    J = 1e4; return
end
J = trapz(o.t, abs(o.X(:,9)) + sum(abs(o.e), 2));
if ~strcmp(o.status, 'ok')                 % crashed or abandoned
    J = 1e3 + 1e2*(sc.Tend - o.t(end)) + J;
end
end

function J = eval_pop(costf, pop, use_parallel)
n = size(pop,1); J = zeros(n,1);
if use_parallel
    parfor i = 1:n, J(i) = costf(pop(i,:)); end
else
    for i = 1:n, J(i) = costf(pop(i,:)); end
end
end

function v = reflect(v, lb, ub)
lo = v < lb; v(lo) = lb(lo) + (lb(lo) - v(lo));
hi = v > ub; v(hi) = ub(hi) - (v(hi) - ub(hi));
v = min(max(v, lb), ub);
end
