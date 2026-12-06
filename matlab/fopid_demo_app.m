function app = fopid_demo_app()
%FOPID_DEMO_APP  Interactive demonstration of the PID vs FOPID simulation.
%
%   fopid_demo_app   opens a window where you can choose
%     - the disturbance: healthy, paper cases 1-4, or any taped rotors
%     - the tape severity (thrust loss on each taped rotor)
%     - PID only, FOPID only, or both side by side
%     - the gains: paper Table 2, DE-retuned, or your own (incl. lambda, mu)
%   and then watch the drone fly the line in 3-D, with attitude, path,
%   metrics, Oustaloup-filter and stability views.
%
%   Everything runs on the same model as run_all.m (closed_loop_rhs.m).

here = fileparts(mfilename('fullpath'));
addpath(here);
P0 = tello_params();
C  = paper_cases(P0);
DE = [];
de_file = fullfile(here, 'results', 'de_gains.mat');
if exist(de_file, 'file'), S = load(de_file); DE = S.DE; end
paperT3 = [121.8 81.0; 130.2 126.6; 94.8 91.2; 123.0 73.2];   % Table 3 (s)

COL.PID   = [0.85 0.33 0.10];
COL.FOPID = [0.00 0.45 0.74];
COL.line  = [0.95 0.75 0.10];
COL.tape  = [0.90 0.10 0.10];
DRONE_SCALE = 4;                      % drawn 4x real size so it is visible

runs = struct('type', {}, 'o', {}, 'M', {}, 'R', {}, 'gains', {});
stopFlag = false;
animating = false;
scen = [];
Pcur = P0;

%% ---------------------------------------------------------------- window
fig = uifigure('Name', 'PID vs FOPID: Tello EDU propeller-disturbance simulation', ...
    'Position', [40 40 1440 860]);
try, theme(fig, 'light'); catch, end
g = uigridlayout(fig, [1 2]);
g.ColumnWidth = {420, '1x'};

%% ---------------------------------------------------------------- controls
pnl = uipanel(g, 'Title', 'Simulation controls', 'FontWeight', 'bold');
cg = uigridlayout(pnl, [20 2]);
cg.RowHeight = [repmat({26}, 1, 18), {'1x'}, {40}];
cg.RowHeight{4} = 46;                % slider with tick labels
cg.RowHeight{5} = 2;
cg.ColumnWidth = {'0.75x', '1.25x'};
cg.RowSpacing = 6;

r = 1;
addLabel(cg, 'Disturbance case', r);
caseItems = {'Healthy (no tape)', C(1).name, C(2).name, C(3).name, C(4).name, 'Custom rotors'};
ddCase = uidropdown(cg, 'Items', caseItems, 'Value', C(2).name, ...
    'ValueChangedFcn', @(~,~) onCaseChanged());
ddCase.Layout.Row = r; ddCase.Layout.Column = 2;

r = 2;
rg = uigridlayout(cg, [1 4], 'Padding', [0 0 0 0], 'ColumnSpacing', 2);
rg.Layout.Row = r; rg.Layout.Column = [1 2];
rotorNames = {'R1 CCW', 'R2 CCW', 'R3 CW', 'R4 CW'};
cbRotor = gobjects(1, 4);
for k = 1:4
    cbRotor(k) = uicheckbox(rg, 'Text', rotorNames{k}, 'ValueChangedFcn', @(~,~) onRotorChanged());
end

r = 3;
lblLoss = uilabel(cg, 'Text', 'Tape thrust loss: 12 %');
lblLoss.Layout.Row = r; lblLoss.Layout.Column = [1 2];
r = 4;
slLoss = uislider(cg, 'Limits', [0 60], 'Value', 12, 'MajorTicks', 0:10:60, ...
    'ValueChangingFcn', @(~,e) set(lblLoss, 'Text', sprintf('Tape thrust loss: %.0f %%', e.Value)), ...
    'ValueChangedFcn', @(s,~) set(lblLoss, 'Text', sprintf('Tape thrust loss: %.0f %%', s.Value)));
slLoss.Layout.Row = r; slLoss.Layout.Column = [1 2];

r = 6;
addLabel(cg, 'Controllers', r);
ddMode = uidropdown(cg, 'Items', {'Compare PID vs FOPID', 'PID only', 'FOPID only'});
ddMode.Layout.Row = r; ddMode.Layout.Column = 2;

r = 7;
addLabel(cg, 'Gains', r);
gainItems = {'Paper Table 2', 'DE-retuned', 'Custom'};
if isempty(DE), gainItems(2) = []; end
ddGains = uidropdown(cg, 'Items', gainItems, 'ValueChangedFcn', @(~,~) fillGains());
ddGains.Layout.Row = r; ddGains.Layout.Column = 2;

r = 8;
l = uilabel(cg, 'Text', 'PID:  Kp,  Ki,  Kd', 'FontWeight', 'bold');
l.Layout.Row = r; l.Layout.Column = [1 2];
r = 9;
pg = uigridlayout(cg, [1 3], 'Padding', [0 0 0 0], 'ColumnSpacing', 4);
pg.Layout.Row = r; pg.Layout.Column = [1 2];
efPID = gobjects(1, 3);
for k = 1:3, efPID(k) = uieditfield(pg, 'numeric', 'Limits', [0 100], 'ValueDisplayFormat', '%.3f'); end

r = 10;
l = uilabel(cg, 'Text', 'FOPID:  Kp,  Ki,  Kd,  λ,  μ', 'FontWeight', 'bold');
l.Layout.Row = r; l.Layout.Column = [1 2];
r = 11;
fg = uigridlayout(cg, [1 5], 'Padding', [0 0 0 0], 'ColumnSpacing', 3);
fg.Layout.Row = r; fg.Layout.Column = [1 2];
efF = gobjects(1, 5);
for k = 1:3, efF(k) = uieditfield(fg, 'numeric', 'Limits', [0 100], 'ValueDisplayFormat', '%.3f'); end
efF(4) = uieditfield(fg, 'numeric', 'Limits', [0.01 0.99], 'Value', P0.lambda, 'ValueDisplayFormat', '%.2f');
efF(5) = uieditfield(fg, 'numeric', 'Limits', [0.01 0.99], 'Value', P0.mu, 'ValueDisplayFormat', '%.2f');

r = 12;
addLabel(cg, 'Line length (m)', r);
efLen = uieditfield(cg, 'numeric', 'Limits', [3 40], 'Value', P0.task.L_line);
efLen.Layout.Row = r; efLen.Layout.Column = 2;

r = 13;
addLabel(cg, 'Animation speed', r);
ddSpeed = uidropdown(cg, 'Items', {'1x', '2x', '5x', '10x', '20x', '40x'}, 'Value', '10x');
ddSpeed.Layout.Row = r; ddSpeed.Layout.Column = 2;

btnRun = uibutton(cg, 'Text', 'Run simulation', 'FontWeight', 'bold', 'FontSize', 14, ...
    'BackgroundColor', [0.20 0.55 0.25], 'FontColor', 'w', 'ButtonPushedFcn', @(~,~) onRun());
btnRun.Layout.Row = [14 15]; btnRun.Layout.Column = [1 2];

r = 16;
btnReplay = uibutton(cg, 'Text', 'Replay animation', 'ButtonPushedFcn', @(~,~) animate(), 'Enable', 'off');
btnReplay.Layout.Row = r; btnReplay.Layout.Column = 1;
btnStop = uibutton(cg, 'Text', 'Stop animation', 'ButtonPushedFcn', @(~,~) stopAnim());
btnStop.Layout.Row = r; btnStop.Layout.Column = 2;

r = 17;
btnExport = uibutton(cg, 'Text', 'Export figures', 'ButtonPushedFcn', @(~,~) onExport(), 'Enable', 'off');
btnExport.Layout.Row = r; btnExport.Layout.Column = 1;
btnReset = uibutton(cg, 'Text', 'Reset defaults', 'ButtonPushedFcn', @(~,~) onReset());
btnReset.Layout.Row = r; btnReset.Layout.Column = 2;

r = 19;
taStatus = uitextarea(cg, 'Editable', 'off', 'Value', {'Choose settings and press Run simulation.'});
taStatus.Layout.Row = r; taStatus.Layout.Column = [1 2];
r = 20;
l = uilabel(cg, 'WordWrap', 'on', 'FontSize', 10, 'FontColor', [0.4 0.4 0.4], 'Text', ...
    sprintf(['Drone drawn %dx real size. Taped propellers are red. ', ...
    'Orange = PID, blue = FOPID, yellow = line.'], DRONE_SCALE));
l.Layout.Row = r; l.Layout.Column = [1 2];

%% ---------------------------------------------------------------- views
tg = uitabgroup(g);
tAnim = uitab(tg, 'Title', 'Flight animation');
ga = uigridlayout(tAnim, [1 1]);
axAnim = uiaxes(ga);

tAtt = uitab(tg, 'Title', 'Roll / pitch / yaw');
gt = uigridlayout(tAtt, [3 1]);
axR = uiaxes(gt); axP = uiaxes(gt); axY = uiaxes(gt);

tPath = uitab(tg, 'Title', 'Path & altitude');
gp = uigridlayout(tPath, [2 1]);
axTop = uiaxes(gp); axAlt = uiaxes(gp);

tMet = uitab(tg, 'Title', 'Metrics');
gm = uigridlayout(tMet, [2 1]);
gm.RowHeight = {'1x', 60};
tblM = uitable(gm, 'FontSize', 13);
uilabel(gm, 'WordWrap', 'on', 'Text', ...
    ['IAE = integral of |lateral offset| + |attitude errors| + |altitude error| (the paper''s DE cost). ', ...
     'Paper Table 3 times are from the real Tello experiments, shown for reference.']);

tOus = uitab(tg, 'Title', 'Oustaloup filter (Eq. 3)');
go = uigridlayout(tOus, [2 2]);
axOm1 = uiaxes(go); axOm2 = uiaxes(go); axOp1 = uiaxes(go); axOp2 = uiaxes(go);

tStab = uitab(tg, 'Title', 'Stability');
gs = uigridlayout(tStab, [2 1]);
gs.RowHeight = {'1x', 60};
axEig = uiaxes(gs);
lblStab = uilabel(gs, 'WordWrap', 'on', 'Text', '');

app.fig = fig;
app.run = @onRun;               % for scripted use / testing
app.animate = @animate;
app.set = @setControls;
app.runs = @getRuns;
app.status = @() taStatus.Value;
app.tabs = struct('anim', tAnim, 'att', tAtt, 'path', tPath, 'met', tMet, 'ous', tOus, 'stab', tStab);
app.tabgroup = tg;

onCaseChanged();
initScene();
drawOustaloup();

%% ================================================================ callbacks
    function onCaseChanged()
        k = find(strcmp(caseItems, ddCase.Value)) - 1;   % 0 healthy, 1..4 cases, 5 custom
        rot = false(1, 4);
        if k >= 1 && k <= 4, rot(C(k).rotors) = true; end
        if k == 5
            for i = 1:4, cbRotor(i).Enable = 'on'; end
        else
            for i = 1:4, cbRotor(i).Value = rot(i); cbRotor(i).Enable = 'off'; end
        end
        slLoss.Enable = matlab.lang.OnOffSwitchState(k ~= 0);
        fillGains();
        initScene();
    end

    function onRotorChanged()
        fillGains();
        initScene();
    end

    function k = gainCase()
        % gains of the paper case that matches the taped rotors; healthy -> case 2
        % (the paper's Section 4.2 undisturbed-vs-disturbed comparison)
        k = find(strcmp(caseItems, ddCase.Value)) - 1;
        if k < 1 || k > 4
            rot = find([cbRotor.Value]);
            k = 2;
            if isequal(rot, 1) || isequal(rot, 2), k = 1; end
            if isequal(rot, [1 2]), k = 3; end
            if isequal(rot, [3 4]), k = 4; end
        end
    end

    function fillGains()
        k = gainCase();
        src = ddGains.Value;
        custom = strcmp(src, 'Custom');
        if ~custom
            if strcmp(src, 'Paper Table 2')
                gp_ = C(k).gains_paper; gf_ = C(k).gains_paper;
            else
                gp_ = DE(k,1).gains; gf_ = DE(k,2).gains;
            end
            for i = 1:3, efPID(i).Value = gp_(i); efF(i).Value = gf_(i); end
            efF(4).Value = P0.lambda; efF(5).Value = P0.mu;
        end
        on = matlab.lang.OnOffSwitchState(custom);
        set([efPID, efF], 'Editable', on);
    end

    function onRun()
        stopAnim();
        btnRun.Enable = 'off'; btnReplay.Enable = 'off'; btnExport.Enable = 'off';
        cleanup = onCleanup(@() set(btnRun, 'Enable', 'on')); %#ok<NASGU>
        try
            Pcur = P0;
            Pcur.task.L_line = efLen.Value;
            Pcur.task.T_max = max(P0.task.T_max, 20*efLen.Value);
            lam = efF(4).Value; mu = efF(5).Value;
            rot = find([cbRotor.Value]);
            loss = slLoss.Value/100;
            if isempty(rot), loss = 0; end
            scen = make_scenario(Pcur, rot, loss);
            types = {'PID', 'FOPID'};
            if strcmp(ddMode.Value, 'PID only'), types = {'PID'}; end
            if strcmp(ddMode.Value, 'FOPID only'), types = {'FOPID'}; end
            runs = struct('type', {}, 'o', {}, 'M', {}, 'R', {}, 'gains', {});
            for i = 1:numel(types)
                if strcmp(types{i}, 'PID'), gains = [efPID.Value]; else, gains = [efF(1:3).Value]; end
                status(sprintf('Simulating %s ...', types{i}));
                K = build_controller(types{i}, gains, Pcur, lam, mu);
                o = simulate_flight(Pcur, K, scen);
                runs(i).type = types{i}; runs(i).o = o; runs(i).gains = gains;
                runs(i).M = compute_metrics(o, Pcur);
                runs(i).R = check_stability(Pcur, K);
            end
            status(summaryLines());
            drawPlots(); drawMetrics(); drawOustaloup(); drawStability();
            btnReplay.Enable = 'on'; btnExport.Enable = 'on';
            tg.SelectedTab = tAnim;
            animate();
        catch err
            uialert(fig, err.message, 'Simulation error');
            status({'Error:', err.message});
        end
    end

    function s = summaryLines()
        s = {sprintf('%s, %s', ddCase.Value, lossText())};
        for i = 1:numel(runs)
            M = runs(i).M;
            if M.completed
                s{end+1} = sprintf('%s: line done in %.1f s, peak drift %.1f cm, IAE %.2f', ...
                    runs(i).type, M.t_complete, M.lat_peak, M.IAE); %#ok<AGROW>
            else
                s{end+1} = sprintf('%s: %s at %.1f s (peak drift %.1f cm)', ...
                    runs(i).type, upper(M.status), runs(i).o.t(end), M.lat_peak); %#ok<AGROW>
            end
        end
    end

    function t = lossText()
        if ~any([cbRotor.Value]), t = 'no tape';
        else, t = sprintf('%.0f %% thrust loss on %s', slLoss.Value, strjoin(rotorNames([cbRotor.Value]), ', '));
        end
    end

    function status(lines)
        if ischar(lines), lines = {lines}; end
        taStatus.Value = lines;
        drawnow limitrate;
    end

    function onReset()
        stopAnim();
        ddCase.Value = C(2).name; slLoss.Value = 12; lblLoss.Text = 'Tape thrust loss: 12 %';
        ddMode.Value = 'Compare PID vs FOPID'; ddGains.Value = 'Paper Table 2';
        efLen.Value = P0.task.L_line; ddSpeed.Value = '10x';
        onCaseChanged();
    end

    function setControls(varargin)
        % app.set('case', 3, 'loss', 20, 'mode', 'FOPID only', 'gains', 'DE-retuned', 'speed', '40x')
        for i = 1:2:numel(varargin)
            v = varargin{i+1};
            switch lower(varargin{i})
                case 'case',   ddCase.Value = caseItems{v + 1}; onCaseChanged();
                case 'rotors', ddCase.Value = 'Custom rotors'; onCaseChanged();
                               for j = 1:4, cbRotor(j).Value = any(v == j); end
                               fillGains();
                case 'loss',   slLoss.Value = v; lblLoss.Text = sprintf('Tape thrust loss: %.0f %%', v);
                case 'mode',   ddMode.Value = v;
                case 'gains',  ddGains.Value = v; fillGains();
                case 'speed',  ddSpeed.Value = v;
                case 'length', efLen.Value = v;
            end
        end
    end

    function onExport()
        d = fullfile(here, 'results', 'demo_exports', char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
        mkdir(d);
        items = {tAnim, 'animation'; tAtt, 'attitude'; tPath, 'path'; tMet, 'metrics'; ...
                 tOus, 'oustaloup'; tStab, 'stability'};
        old = tg.SelectedTab;
        for i = 1:size(items, 1)
            tg.SelectedTab = items{i,1}; drawnow;
            exportapp(fig, fullfile(d, [items{i,2} '.png']));   % whole window, as seen
        end
        tg.SelectedTab = old;
        status({'Figures exported to:', d});
    end

%% ================================================================ plots
    function drawPlots()
        rd = 180/pi;
        axs = [axR axP axY axTop axAlt];
        for a = axs, cla(a); hold(a, 'on'); grid(a, 'on'); end
        plot(axTop, [0 Pcur.task.L_line], [0 0], '-', 'Color', COL.line, 'LineWidth', 4, 'DisplayName', 'line');
        for i = 1:numel(runs)
            o = runs(i).o; c = COL.(runs(i).type);
            yaw = atan2(sin(o.X(:,5)), cos(o.X(:,5)));
            plot(axR, o.t, o.X(:,1)*rd, 'Color', c, 'LineWidth', 1.3, 'DisplayName', runs(i).type);
            plot(axP, o.t, o.X(:,3)*rd, 'Color', c, 'LineWidth', 1.3, 'DisplayName', runs(i).type);
            plot(axY, o.t, yaw*rd, 'Color', c, 'LineWidth', 1.3, 'DisplayName', runs(i).type);
            plot(axTop, o.X(:,7), o.X(:,9)*100, 'Color', c, 'LineWidth', 1.5, 'DisplayName', runs(i).type);
            plot(axAlt, o.t, o.X(:,11), 'Color', c, 'LineWidth', 1.3, 'DisplayName', runs(i).type);
        end
        ylabel(axR, 'Roll (deg)'); ylabel(axP, 'Pitch (deg)'); ylabel(axY, 'Yaw (deg)');
        xlabel(axY, 'Time (s)');
        title(axR, sprintf('Attitude: %s, %s', ddCase.Value, lossText()));
        xlabel(axTop, 'Distance along the line (m)'); ylabel(axTop, 'Lateral offset (cm)');
        title(axTop, 'Top view: drift away from the line');
        yline(axAlt, Pcur.task.z_ref, ':', 'HandleVisibility', 'off');
        xlabel(axAlt, 'Time (s)'); ylabel(axAlt, 'Height (m)'); title(axAlt, 'Altitude');
        for a = axs, legend(a, 'Location', 'best'); end
    end

    function drawMetrics()
        rows = {'Status'; 'Line completion time (s)'; 'Paper Table 3 time (s)'; ...
                'Roll RMS / peak (deg)'; 'Pitch RMS / peak (deg)'; 'Yaw RMS / peak (deg)'; ...
                'Lateral drift RMS / peak (cm)'; 'Altitude peak error (cm)'; 'IAE'; ...
                'Kp / Ki / Kd'; 'Closed-loop stable at hover'; 'Min damping ratio'};
        k = find(strcmp(caseItems, ddCase.Value)) - 1;
        data = cell(numel(rows), numel(runs));
        for i = 1:numel(runs)
            M = runs(i).M; R = runs(i).R;
            pt = '-';
            if k >= 1 && k <= 4
                pt = sprintf('%.1f', paperT3(k, 1 + strcmp(runs(i).type, 'FOPID')));
            end
            tc = '-'; if M.completed, tc = sprintf('%.1f', M.t_complete); end
            data(:, i) = {upper(M.status); tc; pt; ...
                sprintf('%.2f / %.2f', M.roll_rms, M.roll_peak); ...
                sprintf('%.2f / %.2f', M.pitch_rms, M.pitch_peak); ...
                sprintf('%.2f / %.2f', M.yaw_rms, M.yaw_peak); ...
                sprintf('%.1f / %.1f', M.lat_rms, M.lat_peak); ...
                sprintf('%.1f', M.alt_peak); sprintf('%.3f', M.IAE); ...
                sprintf('%.3f / %.3f / %.3f', runs(i).gains); ...
                yesno(R.stable); sprintf('%.2f', R.min_damping)};
        end
        tblM.Data = [rows, data];
        tblM.ColumnName = [{'Metric'}, {runs.type}];
        tblM.ColumnWidth = [{260}, repmat({220}, 1, numel(runs))];
    end

    function drawOustaloup()
        lam = efF(4).Value; mu = efF(5).Value;
        w = logspace(-6, 6, 400);
        ops = {oustaloup_refined(mu, P0.ous, false), mu, sprintf('s^{%.2f} (fractional derivative)', mu); ...
               oustaloup_refined(1 - lam, P0.ous, true), -lam, sprintf('s^{-%.2f} (fractional integral)', lam)};
        axm = [axOm1 axOm2]; axp = [axOp1 axOp2];
        for i = 1:2
            S = ops{i,1}; q = ops{i,2};
            n = size(S.A, 1); H = zeros(size(w));
            for j = 1:numel(w), H(j) = S.C*((1i*w(j)*eye(n) - S.A)\S.B) + S.D; end
            Hi = (1i*w).^q;
            cla(axm(i)); cla(axp(i));
            semilogx(axm(i), w, 20*log10(abs(Hi)), 'k--', w, 20*log10(abs(H)), 'b-', 'LineWidth', 1.2);
            semilogx(axp(i), w, rad2deg(angle(Hi)), 'k--', w, rad2deg(angle(H)), 'b-', 'LineWidth', 1.2);
            grid(axm(i), 'on'); grid(axp(i), 'on');
            title(axm(i), ops{i,3}); ylabel(axm(i), 'Magnitude (dB)');
            ylabel(axp(i), 'Phase (deg)'); xlabel(axp(i), '\omega (rad/s)');
            legend(axm(i), 'ideal', 'Oustaloup Eq. 3', 'Location', 'best');
            set([axm(i) axp(i)], 'XScale', 'log');
        end
    end

    function drawStability()
        cla(axEig); hold(axEig, 'on'); grid(axEig, 'on');
        txt = {};
        for i = 1:numel(runs)
            ev = runs(i).R.eig;
            vis = real(ev) > -60;
            plot(axEig, real(ev(vis)), imag(ev(vis)), 'x', 'Color', COL.(runs(i).type), ...
                'MarkerSize', 9, 'LineWidth', 1.5, 'DisplayName', runs(i).type);
            txt{end+1} = sprintf('%s: %s, %d poles (%d faster than -60 1/s not shown), min damping %.2f.', ...
                runs(i).type, ternary(runs(i).R.stable, 'all poles in the left half-plane (stable)', 'UNSTABLE'), ...
                numel(ev), sum(~vis), runs(i).R.min_damping); %#ok<AGROW>
        end
        xline(axEig, 0, 'k-', 'HandleVisibility', 'off');
        xlabel(axEig, 'Real part (1/s)'); ylabel(axEig, 'Imaginary part (rad/s)');
        title(axEig, 'Closed-loop poles at hover');
        legend(axEig, 'Location', 'best');
        lblStab.Text = strjoin(txt, newline);
    end

%% ================================================================ animation
    function drawGround(L)
        plot3(axAnim, [0 L], [0 0], [0 0], '-', 'Color', COL.line, 'LineWidth', 6);
        patch(axAnim, [-2 L+3 L+3 -2], [-1.5 -1.5 1.5 1.5], [0 0 0 0], [0.93 0.93 0.93], ...
            'EdgeColor', 'none', 'FaceAlpha', 0.6);
    end

    function initScene()
        if animating, return; end
        cla(axAnim); hold(axAnim, 'on'); grid(axAnim, 'on');
        drawGround(efLen.Value);
        makeDrone(axAnim, [0 0 P0.task.z_ref], [0.3 0.3 0.3], [cbRotor.Value]);
        styleAnimAxes(0, 'Press Run simulation');
    end

    function styleAnimAxes(xc, ttl)
        axis(axAnim, 'equal');
        xlim(axAnim, xc + [-2 3]); ylim(axAnim, [-1.2 1.2]); zlim(axAnim, [0 1.6]);
        view(axAnim, -55, 22);
        xlabel(axAnim, 'x along the line (m)'); ylabel(axAnim, 'y (m)'); zlabel(axAnim, 'z (m)');
        title(axAnim, ttl, 'FontSize', 13);
    end

    function tr = makeDrone(ax, pos, bodyCol, taped)
        tr = hgtransform('Parent', ax);
        s = DRONE_SCALE;
        th = linspace(0, 2*pi, 30);
        rr = 0.035*s;
        for i = 1:4
            line([0 P0.rx(i)*s], [0 P0.ry(i)*s], [0 0], 'Parent', tr, 'Color', bodyCol, 'LineWidth', 3);
            fc = [0.6 0.6 0.6]; if taped(i), fc = COL.tape; end
            patch(P0.rx(i)*s + rr*cos(th), P0.ry(i)*s + rr*sin(th), 0.01 + 0*th, fc, ...
                'Parent', tr, 'FaceAlpha', 0.75, 'EdgeColor', bodyCol);
        end
        bw = 0.025*s;
        patch([-bw bw bw -bw]*1.6, [-bw -bw bw bw], [0.012 0.012 0.012 0.012], bodyCol, 'Parent', tr);
        line(0.09*s, 0, 0.012, 'Parent', tr, 'Marker', '^', 'MarkerSize', 8, ...
            'MarkerFaceColor', [0.1 0.7 0.2], 'MarkerEdgeColor', 'none');
        tr.Matrix = makehgtform('translate', pos);
    end

    function animate()
        if isempty(runs), return; end
        stopFlag = false; animating = true;
        cleanup = onCleanup(@() setAnimating(false)); %#ok<NASGU>
        cla(axAnim); hold(axAnim, 'on'); grid(axAnim, 'on');
        drawGround(Pcur.task.L_line);
        taped = false(1, 4); taped(scen.rotors) = true;
        n = numel(runs);
        tr = gobjects(1, n); trail = gobjects(1, n); shadow = gobjects(1, n);
        for i = 1:n
            c = COL.(runs(i).type);
            trail(i) = plot3(axAnim, nan, nan, nan, '-', 'Color', c, 'LineWidth', 1.5);
            shadow(i) = plot3(axAnim, nan, nan, nan, 'o', 'MarkerSize', 6, ...
                'MarkerFaceColor', c*0.4 + 0.6, 'MarkerEdgeColor', 'none');
            tr(i) = makeDrone(axAnim, [0 0 Pcur.task.z_ref], c, taped);
        end
        styleAnimAxes(0, '');
        speed = str2double(erase(ddSpeed.Value, 'x'));
        tEnd = max(arrayfun(@(rr) rr.o.t(end), runs));
        tic0 = tic;
        while ~stopFlag && isvalid(fig)
            tSim = min(toc(tic0)*speed, tEnd);
            xs = zeros(1, n); parts = cell(1, n);
            for i = 1:n
                o = runs(i).o;
                k = find(o.t <= tSim, 1, 'last');
                X = o.X(k, :);
                tr(i).Matrix = makehgtform('translate', X([7 9 11])) * ...
                    makehgtform('zrotate', X(5), 'yrotate', X(3), 'xrotate', X(1));
                set(trail(i), 'XData', o.X(1:k,7), 'YData', o.X(1:k,9), 'ZData', o.X(1:k,11));
                set(shadow(i), 'XData', X(7), 'YData', X(9), 'ZData', 0);
                xs(i) = X(7);
                st = sprintf('y %+5.1f cm', X(9)*100);
                if k == numel(o.t) && ~strcmp(o.status, 'ok')
                    if strcmp(o.status, 'complete'), st = sprintf('DONE in %.1f s', o.t_complete);
                    else, st = upper(o.status); end
                end
                parts{i} = sprintf('%s: %s', runs(i).type, st);
            end
            xlim(axAnim, mean(xs) + [-2 3]);
            title(axAnim, sprintf('t = %6.1f s   |   %s', tSim, strjoin(parts, '   |   ')), 'FontSize', 13);
            drawnow limitrate;
            if tSim >= tEnd, break; end
            pause(0.02);
        end
    end

    function r_ = getRuns()
        r_ = runs;
    end

    function setAnimating(v)
        animating = v;
    end

    function stopAnim()
        stopFlag = true;
    end
end

function s = yesno(b)
if b, s = 'yes'; else, s = 'NO'; end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end

function addLabel(parent, txt, row)
l = uilabel(parent, 'Text', txt);
l.Layout.Row = row;
l.Layout.Column = 1;
end
