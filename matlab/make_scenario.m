function sc = make_scenario(P, rotors, thrust_loss, mode, Tend, stop_at_end)
%MAKE_SCENARIO  Masking tape on the given rotors (Section 3.2 / 4.1).
%
%   A taped propeller is modelled by two effects that last the whole flight
%   ("maintained until the test completion", Section 4.1):
%     gamma = 1 - thrust_loss              less thrust from that rotor
%     kappa = 1 + drag_per_loss*thrust_loss  more reaction (drag) torque per
%                                            unit thrust from that rotor
%   The tape is present when the paper's controller takes over at t = 0,
%   from a healthy hover trim, so t = 0 acts as a disturbance step.

if nargin < 3 || isempty(thrust_loss), thrust_loss = P.tape.thrust_loss; end
if nargin < 4, mode = 'line'; end
if nargin < 5, Tend = P.task.T_max; end
if nargin < 6, stop_at_end = true; end

sc.gamma = ones(1,4);
sc.kappa = ones(1,4);
sc.gamma(rotors) = 1 - thrust_loss;
sc.kappa(rotors) = 1 + P.tape.drag_per_loss*thrust_loss;
sc.mode = mode;
sc.Tend = Tend;
sc.stop_at_end = stop_at_end;
sc.thrust_loss = thrust_loss;
sc.rotors = rotors;
end
