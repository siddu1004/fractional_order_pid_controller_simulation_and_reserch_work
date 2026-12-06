function plot_case_figure(oPID, oFOPID, P, title_str, file)
%PLOT_CASE_FIGURE  Simulation counterpart of the paper's Figs. 10-13:
%   PID on top, FOPID below; for each, the 3-D trajectory (left) and roll,
%   pitch and yaw (deg) against time (right).

f = figure('Visible','off','Position',[50 50 1300 900],'Color','w');
theme(f, 'light');
tl = tiledlayout(f, 6, 3, 'TileSpacing','compact','Padding','compact');
title(tl, title_str, 'FontWeight','bold');
runs = {oPID, oFOPID}; names = {'PID','FOPID'};
cols = {[0.85 0.33 0.10], [0.00 0.45 0.74]};
rd = 180/pi;
for r = 1:2
    o = runs{r}; row0 = (r-1)*3;
    ax = nexttile(tl, row0*3 + 1, [3 1]);
    plot3(ax, [0 P.task.L_line], [0 0], [0 0], 'k-', 'LineWidth', 3, 'Color', [0.95 0.75 0.1]);
    hold(ax,'on');
    plot3(ax, o.X(:,7), o.X(:,9), o.X(:,11), '-', 'Color', cols{r}, 'LineWidth', 1.2);
    grid(ax,'on'); view(ax, -35, 25);
    xlabel(ax,'x (m)'); ylabel(ax,'y (m)'); zlabel(ax,'z (m)');
    zlim(ax, [0 1.4]); ylim(ax, [-0.8 0.8]);
    title(ax, sprintf('%s: 3-D trajectory (%s)', names{r}, status_text(o)));
    labs = {'Roll (deg)','Pitch (deg)','Yaw (deg)'}; ix = [1 3 5];
    for k = 1:3
        ax = nexttile(tl, (row0 + k - 1)*3 + 2, [1 2]);
        sig = o.X(:,ix(k))*rd;
        if k == 3, sig = atan2(sin(o.X(:,5)), cos(o.X(:,5)))*rd; end
        plot(ax, o.t, sig, '-', 'Color', cols{r}, 'LineWidth', 1);
        grid(ax,'on'); ylabel(ax, labs{k});
        if k == 1, title(ax, sprintf('%s: attitude', names{r})); end
        if k == 3, xlabel(ax, 'Time (s)'); end
    end
end
exportgraphics(f, file, 'Resolution', 150);
close(f);
end

function s = status_text(o)
if strcmp(o.status,'complete')
    s = sprintf('line completed in %.1f s', o.t_complete);
else
    s = sprintf('%s at %.1f s', o.status, o.t(end));
end
end
