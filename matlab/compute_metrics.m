function M = compute_metrics(o, P)
%COMPUTE_METRICS  Quantitative versions of the paper's Tables 3 and 4.
%
%   Table 3 in the paper: test completion time.
%   Table 4 in the paper: roll / pitch / yaw variation rated "High"/"Low" and
%   trajectory stability rated in words. Here they are numbers:
%     roll/pitch: RMS and peak |angle| (deg)
%     yaw: RMS and peak deviation from the line heading (deg)
%     path: RMS and peak lateral offset from the line (cm)
%   IAE is the paper's tuning cost (sum of absolute errors over time).

t = o.t; X = o.X;
rd = 180/pi;
M.status = o.status;
M.t_complete = o.t_complete;
M.completed = strcmp(o.status, 'complete');
M.roll_rms  = rms(X(:,1))*rd;   M.roll_peak  = max(abs(X(:,1)))*rd;
M.pitch_rms = rms(X(:,3))*rd;   M.pitch_peak = max(abs(X(:,3)))*rd;
yaw = atan2(sin(X(:,5)), cos(X(:,5)));
M.yaw_rms   = rms(yaw)*rd;      M.yaw_peak   = max(abs(yaw))*rd;
M.lat_rms   = rms(X(:,9))*100;  M.lat_peak   = max(abs(X(:,9)))*100;
M.alt_peak  = max(abs(X(:,11) - P.task.z_ref))*100;
M.IAE       = iae_cost(o);
M.effort    = rms(o.cmd(:,1:3), 'all');      % RMS body-rate command, rad/s
end

function J = iae_cost(o)
err = abs(o.X(:,9)) + sum(abs(o.e), 2);
J = trapz(o.t, err);
end
