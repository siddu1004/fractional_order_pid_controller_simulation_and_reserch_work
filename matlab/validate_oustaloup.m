function V = validate_oustaloup(P, file)
%VALIDATE_OUSTALOUP  Bode comparison of the Eq. (3) realisations with the
%   ideal operators s^mu (mu = 0.02) and s^-lambda (lambda = 0.98) over the
%   paper's band [1e-5, 1e5] rad/s. Returns the worst-case errors inside the
%   band (one decade in from each edge, where the approximation is meant to hold).

w = logspace(-6, 6, 600);
ops = {struct('name', sprintf('s^{%.2f} (fractional derivative)', P.mu), ...
              'S', oustaloup_refined(P.mu, P.ous, false), 'q', P.mu), ...
       struct('name', sprintf('s^{-%.2f} (fractional integral)', P.lambda), ...
              'S', oustaloup_refined(1 - P.lambda, P.ous, true), 'q', -P.lambda)};
inband = w >= 10*P.ous.wl & w <= P.ous.wh/10;

f = figure('Visible','off','Position',[50 50 1200 700],'Color','w');
theme(f, 'light');
tl = tiledlayout(f, 2, 2, 'TileSpacing','compact');
title(tl, sprintf('Refined Oustaloup approximation, Eq. (3): N = %d, [%g, %g] rad/s, b = %d, d = %d', ...
    P.ous.N, P.ous.wl, P.ous.wh, P.ous.b, P.ous.d));
for k = 1:2
    S = ops{k}.S; q = ops{k}.q;
    H = freq_resp(S, w);
    Hi = (1i*w).^q;
    V(k).name = ops{k}.name; %#ok<AGROW>
    V(k).mag_err_dB = max(abs(20*log10(abs(H(inband))./abs(Hi(inband)))));
    V(k).phase_err_deg = max(abs(rad2deg(angle(H(inband)./Hi(inband)))));
    V(k).n_states = size(S.A,1);
    ax = nexttile(tl, k);
    semilogx(ax, w, 20*log10(abs(Hi)), 'k--', w, 20*log10(abs(H)), 'b-', 'LineWidth', 1.2);
    grid(ax,'on'); ylabel(ax,'Magnitude (dB)'); title(ax, ops{k}.name);
    legend(ax, 'ideal', 'Oustaloup (Eq. 3)', 'Location','best');
    xline(ax, [P.ous.wl P.ous.wh], ':', 'HandleVisibility', 'off');
    ax = nexttile(tl, k + 2);
    semilogx(ax, w, rad2deg(angle(Hi)), 'k--', w, rad2deg(angle(H)), 'b-', 'LineWidth', 1.2);
    grid(ax,'on'); ylabel(ax,'Phase (deg)'); xlabel(ax,'\omega (rad/s)');
    xline(ax, [P.ous.wl P.ous.wh], ':', 'HandleVisibility', 'off');
    title(ax, sprintf('in-band error: %.3f dB, %.2f deg', V(k).mag_err_dB, V(k).phase_err_deg));
end
exportgraphics(f, file, 'Resolution', 150);
close(f);
end

function H = freq_resp(S, w)
n = size(S.A,1); H = zeros(size(w));
for k = 1:numel(w)
    H(k) = S.C*((1i*w(k)*eye(n) - S.A)\S.B) + S.D;
end
end
