function S = oustaloup_refined(alpha, ous, as_integral)
%OUSTALOUP_REFINED  State-space realisation of the paper's Eq. (3).
%
%   S = OUSTALOUP_REFINED(alpha, ous) approximates s^alpha, 0 < alpha < 1.
%   S = OUSTALOUP_REFINED(alpha, ous, true) approximates s^(alpha-1), i.e.
%   (1/s)*s^alpha, which is how the fractional integral s^-lambda is built
%   with alpha = 1 - lambda (Eq. 3 itself is only valid for positive orders).
%
%   Eq. (3):
%
%       s^a ~ (d*wh/b)^a * (d s^2 + b wh s) / (d(1-a) s^2 + b wh s + d a)
%                        * prod_{j=1..N} (s + w'_j) / (s + w_j)
%
%       w'_j = wl (wh/wl)^((2j-1-a)/(2N)),   w_j = wl (wh/wl)^((2j-1+a)/(2N))
%
%   with N, wl, wh, b, d from ous (paper: 5, 1e-5, 1e5, 10, 9).
%
%   The result is returned as a cascade of first-order sections (well
%   conditioned even across 10 decades) in struct S with fields A,B,C,D and
%   the section list S.sec (for documentation).
%
%   The biquadratic term is factorised as
%       (1/(1-a)) * s/(s+p_lo) * (s + b wh/d)/(s+p_hi)
%   where p_lo, p_hi are the roots of (1-a)s^2 + (b wh/d)s + a.
%   S.p_lo is exported because the fractional integral s^-lambda is built as
%   (1/s)*s^(1-lambda), and the s/(s+p_lo) factor then cancels the 1/s
%   analytically (see fractional_integral below).

if nargin < 3, as_integral = false; end
if ~(alpha > 0 && alpha < 1)
    error('oustaloup_refined:order', 'Eq. (3) is valid for 0 < alpha < 1 (got %g).', alpha);
end
N = ous.N; wl = ous.wl; wh = ous.wh; b = ous.b; d = ous.d;

K  = (d*wh/b)^alpha;
r  = roots([1-alpha, b*wh/d, alpha]);      % both real and negative
r  = sort(-real(r));                        % positive pole magnitudes
p_lo = r(1); p_hi = r(2);

% section = [zero, pole]; zero = NaN means a pure pole 1/(s+p);
% zero = 0 means s/(s+p).
sec = [0, p_lo; b*wh/d, p_hi];
for j = 1:N
    wz = wl*(wh/wl)^((2*j-1-alpha)/(2*N));
    wp = wl*(wh/wl)^((2*j-1+alpha)/(2*N));
    sec(end+1,:) = [wz, wp]; %#ok<AGROW>
end

if as_integral
    sec(1,1) = NaN;     % (1/s) * s/(s+p_lo)  ->  1/(s+p_lo), exact cancellation
end
S = cascade_sections(sec, K/(1-alpha));
S.sec = sec; S.gain = K/(1-alpha); S.p_lo = p_lo; S.p_hi = p_hi; S.alpha = alpha;
end

function S = cascade_sections(sec, gain)
% Series connection of first-order sections, gain applied at the input.
A = zeros(0); B = zeros(0,1); C = zeros(1,0); D = gain;
for i = 1:size(sec,1)
    z = sec(i,1); p = sec(i,2);
    if isnan(z)                 % 1/(s+p)
        a2 = -p; b2 = 1; c2 = 1; d2 = 0;
    else                        % (s+z)/(s+p) = 1 + (z-p)/(s+p)
        a2 = -p; b2 = 1; c2 = z - p; d2 = 1;
    end
    n = size(A,1);
    A = [A, zeros(n,1); b2*C, a2];
    B = [B; b2*D];
    C = [d2*C, c2];
    D = d2*D;
end
S.A = A; S.B = B; S.C = C; S.D = D;
end
