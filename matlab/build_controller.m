function K = build_controller(type, gains, P, lambda, mu)
%BUILD_CONTROLLER  Four decoupled loops (roll, pitch, yaw, altitude) as one
%   block-diagonal state-space system  xc' = A xc + B e,  y = C xc + D e.
%
%   type  : 'PID'   -> Eq. (1)  Kp + Ki/s + Kd*s/(Tf*s+1)
%           'FOPID' -> Eq. (2)  Kp + Ki*s^-lambda + Kd*s^mu, both fractional
%                       operators by the refined Oustaloup filter of Eq. (3)
%   gains : [Kp Ki Kd] (same on all four loops, as in Table 2), or a 4x3
%           matrix with one row per loop [roll; pitch; yaw; altitude].
%
%   Inputs e = [e_roll; e_pitch; e_yaw; e_z] (rad, rad, rad, m)
%   Outputs y = [p_cmd; q_cmd; r_cmd; vz_cmd] (rad/s, rad/s, rad/s, m/s),
%   i.e. the setpoints sent to the Tello's onboard rate / climb-rate loops.

if nargin < 4, lambda = P.lambda; end
if nargin < 5, mu = P.mu; end
if size(gains,1) == 1, gains = repmat(gains, 4, 1); end

loops = cell(1,4);
for i = 1:4
    Kp = gains(i,1); Ki = gains(i,2); Kd = gains(i,3);
    switch upper(type)
        case 'PID'
            Tf = P.Tf;
            A = [0 0; 0 -1/Tf];
            B = [1; 1/Tf];
            C = [Ki, -Kd/Tf];
            D = Kp + Kd/Tf;
        case 'FOPID'
            Si = oustaloup_refined(1 - lambda, P.ous, true);   % s^-lambda
            Sd = oustaloup_refined(mu, P.ous, false);          % s^mu
            A = blkdiag(Si.A, Sd.A);
            B = [Si.B; Sd.B];
            C = [Ki*Si.C, Kd*Sd.C];
            D = Kp + Ki*Si.D + Kd*Sd.D;
        otherwise
            error('build_controller:type', 'Unknown controller type %s', type);
    end
    loops{i} = struct('A',A,'B',B,'C',C,'D',D);
end

K.type = upper(type);
K.gains = gains;
K.lambda = lambda; K.mu = mu;
K.A = blkdiag(loops{1}.A, loops{2}.A, loops{3}.A, loops{4}.A);
K.B = blkdiag(loops{1}.B, loops{2}.B, loops{3}.B, loops{4}.B);
K.C = blkdiag(loops{1}.C, loops{2}.C, loops{3}.C, loops{4}.C);
K.D = diag([loops{1}.D, loops{2}.D, loops{3}.D, loops{4}.D]);
K.n = size(K.A,1);
end
