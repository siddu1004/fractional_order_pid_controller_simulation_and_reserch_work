function C = paper_cases(P)
%PAPER_CASES  The four experimental cases of Section 4.1 and the gains of Table 2.
%
%   Rotor numbering follows tello_params: R1/R2 spin CCW, R3/R4 spin CW.

C(1).name  = 'Case 1: one CCW propeller';   C(1).rotors = 1;
C(2).name  = 'Case 2: one CW propeller';    C(2).rotors = 3;
C(3).name  = 'Case 3: both CCW propellers'; C(3).rotors = [1 2];
C(4).name  = 'Case 4: both CW propellers';  C(4).rotors = [3 4];

% Table 2 [PAPER]:   Kp     Ki     Kd     lambda  mu
T2 = [5.852 4.268 4.462;
      1.872 9.746 2.257;
      4.243 8.066 0.832;
      7.326 1.287 4.198];

for k = 1:4
    C(k).short = sprintf('case%d', k);
    C(k).gains_paper = T2(k,:);
    C(k).lambda = P.lambda;
    C(k).mu     = P.mu;
end
end
