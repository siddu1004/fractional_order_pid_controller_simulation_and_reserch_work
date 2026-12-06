function run_all(varargin)
%RUN_ALL  Regenerate every result of the simulation reproduction of
%   Rosmadi, Bingi, Devan et al., "Fractional-Order Control Algorithm for
%   Tello EDU Quadrotor Drone Safe Landing during Disturbance on Propeller",
%   Drones 2024, 8, 566.
%
%   run_all            reuse cached DE gains (results/de_gains.mat) if present
%   run_all('retune')  rerun the differential-evolution tuning (~10 min)
%
%   Outputs go to matlab/results/: figures (PNG), tables (CSV) and RESULTS.md.

retune = any(strcmpi(varargin, 'retune'));
here = fileparts(mfilename('fullpath'));
addpath(here);
outdir = fullfile(here, 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
P = tello_params();
C = paper_cases(P);
names = {'PID','FOPID'};
t0 = tic;
if isempty(gcp('nocreate')), parpool('Processes'); end

%% 1. Oustaloup validation -------------------------------------------------------
fprintf('[1/6] Oustaloup validation\n');
V = validate_oustaloup(P, fullfile(outdir, 'fig_oustaloup_bode.png'));

%% 2. Differential-evolution tuning --------------------------------------------
de_file = fullfile(outdir, 'de_gains.mat');
if retune || ~exist(de_file, 'file')
    fprintf('[2/6] Differential-evolution tuning (8 runs)\n');
    DE = struct();
    for c = 1:4
        for k = 1:2
            T = tune_gains_de(P, names{k}, C(c).rotors, true);
            DE(c,k).gains = T.gains; DE(c,k).J = T.J; DE(c,k).history = T.history;
            fprintf('   %s %-5s -> Kp %.3f Ki %.3f Kd %.3f  (J = %.3f)\n', ...
                C(c).short, names{k}, T.gains, T.J);
        end
    end
    save(de_file, 'DE');
else
    fprintf('[2/6] Using cached DE gains (%s)\n', de_file);
    S = load(de_file); DE = S.DE;
end
plot_de_history(DE, C, names, fullfile(outdir, 'fig_de_convergence.png'));

%% 3. Stability at hover ----------------------------------------------------------
fprintf('[3/6] Closed-loop eigenvalues\n');
gain_sets = {'Table 2 (paper)', 'DE-retuned'};
stab = table();
for gs = 1:2
    for c = 1:4
        for k = 1:2
            K = build_controller(names{k}, pick_gains(gs, c, k, C, DE), P);
            R = check_stability(P, K);
            stab = [stab; table(string(gain_sets{gs}), c, string(names{k}), R.stable, ...
                R.max_real, R.min_damping, numel(R.eig), ...
                'VariableNames', {'gain_set','case','controller','stable', ...
                'max_real_part','min_damping','n_states'})]; %#ok<AGROW>
        end
    end
end
writetable(stab, fullfile(outdir, 'table_stability.csv'));

%% 4. The four cases, both gain sets, both controllers --------------------------
fprintf('[4/6] Four paper cases\n');
jobs = [];
for gs = 1:2, for c = 1:4, for k = 1:2, jobs(end+1,:) = [gs c k]; end, end, end %#ok<AGROW>
runs = cell(size(jobs,1), 1);
parfor j = 1:size(jobs,1)
    gs = jobs(j,1); c = jobs(j,2); k = jobs(j,3);
    K = build_controller(names{k}, pick_gains(gs, c, k, C, DE), P);
    runs{j} = simulate_flight(P, K, make_scenario(P, C(c).rotors));
end
res = table();
for j = 1:size(jobs,1)
    gs = jobs(j,1); c = jobs(j,2); k = jobs(j,3);
    M = compute_metrics(runs{j}, P);
    g = pick_gains(gs, c, k, C, DE);
    res = [res; table(string(gain_sets{gs}), c, string(names{k}), g(1), g(2), g(3), ...
        string(M.status), M.t_complete, M.roll_rms, M.roll_peak, M.pitch_rms, M.pitch_peak, ...
        M.yaw_rms, M.yaw_peak, M.lat_rms, M.lat_peak, M.alt_peak, M.IAE, M.effort, ...
        'VariableNames', {'gain_set','case','controller','Kp','Ki','Kd','status', ...
        't_complete_s','roll_rms_deg','roll_peak_deg','pitch_rms_deg','pitch_peak_deg', ...
        'yaw_rms_deg','yaw_peak_deg','lat_rms_cm','lat_peak_cm','alt_peak_cm','IAE','effort'})]; %#ok<AGROW>
end
writetable(res, fullfile(outdir, 'table_case_results.csv'));
for gs = 1:2
    for c = 1:4
        jp = find(jobs(:,1)==gs & jobs(:,2)==c & jobs(:,3)==1);
        jf = find(jobs(:,1)==gs & jobs(:,2)==c & jobs(:,3)==2);
        tag = {'paper','de'};
        plot_case_figure(runs{jp}, runs{jf}, P, ...
            sprintf('%s, %.0f%% tape thrust loss, gains: %s', C(c).name, ...
            100*P.tape.thrust_loss, gain_sets{gs}), ...
            fullfile(outdir, sprintf('fig_%s_%s.png', C(c).short, tag{gs})));
    end
end

%% 5. Section 4.2 / Fig. 7: undisturbed vs disturbed line tracking (case 2) ----
fprintf('[5/6] Undisturbed vs disturbed line tracking\n');
f7 = cell(4,1);
parfor j = 1:4
    k = 1 + mod(j-1, 2); dist = j > 2;
    K = build_controller(names{k}, C(2).gains_paper, P);
    if dist, sc = make_scenario(P, C(2).rotors); else, sc = make_scenario(P, [], 0); end
    f7{j} = simulate_flight(P, K, sc);
end
plot_fig7(f7, P, fullfile(outdir, 'fig_line_tracking_healthy_vs_case2.png'));

%% 6. Severity sweep 0-50 % (Table 2 gains) --------------------------------------
fprintf('[6/6] Severity sweep\n');
L = P.tape.sweep;
sj = [];
for c = 1:4, for li = 1:numel(L), for k = 1:2, sj(end+1,:) = [c li k]; end, end, end %#ok<AGROW>
sw = cell(size(sj,1),1);
parfor j = 1:size(sj,1)
    c = sj(j,1); li = sj(j,2); k = sj(j,3);
    K = build_controller(names{k}, C(c).gains_paper, P);
    o = simulate_flight(P, K, make_scenario(P, C(c).rotors, L(li)));
    sw{j} = compute_metrics(o, P);
end
sweep = table();
for j = 1:size(sj,1)
    M = sw{j};
    sweep = [sweep; table(sj(j,1), L(sj(j,2)), string(names{sj(j,3)}), string(M.status), ...
        M.t_complete, M.lat_peak, M.roll_peak, M.pitch_peak, M.yaw_peak, M.IAE, ...
        'VariableNames', {'case','thrust_loss','controller','status','t_complete_s', ...
        'lat_peak_cm','roll_peak_deg','pitch_peak_deg','yaw_peak_deg','IAE'})]; %#ok<AGROW>
end
writetable(sweep, fullfile(outdir, 'table_severity_sweep.csv'));
plot_sweep(sweep, C, fullfile(outdir, 'fig_severity_sweep.png'));

%% Report ---------------------------------------------------------------------------
write_results_md(fullfile(outdir, 'RESULTS.md'), P, C, DE, V, stab, res, sweep);
save(fullfile(outdir, 'all_results.mat'), 'P', 'C', 'DE', 'V', 'stab', 'res', 'sweep');
fprintf('Done in %.1f min. See %s\n', toc(t0)/60, fullfile(outdir, 'RESULTS.md'));
end

% =================================================================================
function g = pick_gains(gs, c, k, C, DE)
if gs == 1, g = C(c).gains_paper; else, g = DE(c,k).gains; end
end

function plot_de_history(DE, C, names, file)
f = figure('Visible','off','Position',[50 50 1000 600],'Color','w');
theme(f, 'light');
tl = tiledlayout(f, 2, 2, 'TileSpacing','compact');
title(tl, 'Differential-evolution convergence (best IAE per generation)');
for c = 1:4
    ax = nexttile(tl);
    semilogy(ax, DE(c,1).history, '-', 'LineWidth', 1.2); hold(ax, 'on');
    semilogy(ax, DE(c,2).history, '-', 'LineWidth', 1.2);
    grid(ax, 'on'); title(ax, C(c).name); xlabel(ax, 'generation'); ylabel(ax, 'IAE');
    legend(ax, names, 'Location', 'northeast');
end
exportgraphics(f, file, 'Resolution', 150); close(f);
end

function plot_fig7(f7, P, file)
f = figure('Visible','off','Position',[50 50 1100 500],'Color','w');
theme(f, 'light');
tl = tiledlayout(f, 1, 2, 'TileSpacing','compact');
title(tl, 'Line tracking, undisturbed vs case 2 (one CW propeller taped), Table 2 case-2 gains');
ttl = {'PID','FOPID'};
for k = 1:2
    ax = nexttile(tl);
    plot(ax, [0 P.task.L_line], [0 0], '-', 'Color', [0.95 0.75 0.1], 'LineWidth', 4); hold(ax,'on');
    plot(ax, f7{k}.X(:,7), f7{k}.X(:,9)*100, 'k-', 'LineWidth', 1.2);
    plot(ax, f7{k+2}.X(:,7), f7{k+2}.X(:,9)*100, 'r-', 'LineWidth', 1.2);
    grid(ax,'on'); xlabel(ax,'x along the line (m)'); ylabel(ax,'lateral offset y (cm)');
    title(ax, sprintf('%s: undisturbed %.1f s, case 2 %s', ttl{k}, ...
        f7{k}.t_complete, ttxt(f7{k+2})));
    legend(ax, 'line', 'undisturbed', 'case 2', 'Location', 'best');
end
exportgraphics(f, file, 'Resolution', 150); close(f);
end

function s = ttxt(o)
if strcmp(o.status,'complete'), s = sprintf('%.1f s', o.t_complete); else, s = o.status; end
end

function plot_sweep(sweep, C, file)
f = figure('Visible','off','Position',[50 50 1300 800],'Color','w');
theme(f, 'light');
tl = tiledlayout(f, 2, 4, 'TileSpacing','compact');
title(tl, 'Severity sweep: thrust loss on the taped rotor(s), Table 2 gains (PID dashed, FOPID solid)');
for c = 1:4
    ax = nexttile(tl, c); hold(ax,'on'); grid(ax,'on');
    ax2 = nexttile(tl, c + 4); hold(ax2,'on'); grid(ax2,'on');
    for k = ["PID","FOPID"]
        r = sweep(sweep.case == c & sweep.controller == k, :);
        ls = '--'; if k == "FOPID", ls = '-'; end
        tc = r.t_complete_s; tc(r.status ~= "complete") = NaN;
        plot(ax, 100*r.thrust_loss, tc, ['o' ls], 'LineWidth', 1.2);
        plot(ax2, 100*r.thrust_loss, r.lat_peak_cm, ['o' ls], 'LineWidth', 1.2);
    end
    yl = ylim(ax); if diff(yl) < 20, ylim(ax, mean(yl) + [-10 10]); end
    title(ax, C(c).name); ylabel(ax, 'completion time (s)');
    ylabel(ax2, 'peak lateral offset (cm)'); xlabel(ax2, 'thrust loss (%)');
    legend(ax, 'PID', 'FOPID', 'Location', 'northwest');
end
exportgraphics(f, file, 'Resolution', 150); close(f);
end
