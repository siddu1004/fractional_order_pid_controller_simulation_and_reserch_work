"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPT 10: PARAMETER OPTIMIZATION
Differential Evolution / Coordinate Search Optimizer for tuning (Kp, Ki, Kd, alpha, beta).
Cost Function: IAE (Integral Absolute Error) + Control Effort Penalty.
==========================================================================
"""

import random
from .controller import QuadrotorAxisControllers
from .solver import RK4Solver

class FOPIDOptimizer:
    """
    Prompt 10: Differential Evolution & Coordinate Search Optimizer
    Objective: Minimize IAE = ∫(|e_x| + |e_y| + |e_z| + 0.1|e_psi|)dt + 0.001 * ∫(||u_dev||^2)dt
    """
    def __init__(self, solver=None):
        self.solver = solver if solver else RK4Solver(dt=0.05) # faster dt for optimization runs

    def evaluate_cost(self, params, is_fopid=True, duration=30.0, target_ref=(22.94, 22.65, 11.40, 0.0)):
        """
        params: [Kp_z, Ki_z, Kd_z, Kp_att, Ki_att, Kd_att, alpha, beta]
        """
        Kp_set = [params[0], params[3], params[3], params[3]]
        Ki_set = [params[1], params[4], params[4], params[4]]
        Kd_set = [params[2], params[5], params[5], params[5]]
        alpha = params[6] if is_fopid else 1.0
        beta  = params[7] if is_fopid else 1.0

        controller = QuadrotorAxisControllers(is_fopid=is_fopid, Kp_set=Kp_set, Ki_set=Ki_set, Kd_set=Kd_set, alpha=alpha, beta=beta)
        hist = self.solver.run_simulation(controller, target_ref=target_ref, duration=duration, scenario="nominal")

        dt = self.solver.dt
        iae = sum(abs(ex) + abs(ey) + abs(ez) for ex, ey, ez in zip(hist['error_x'], hist['error_y'], hist['error_z'])) * dt
        control_effort = sum(tp*tp + tt*tt + ts*ts for tp, tt, ts in zip(hist['tau_phi'], hist['tau_theta'], hist['tau_psi'])) * dt

        cost = iae + 0.001 * control_effort
        return cost

    def optimize(self, is_fopid=True, max_iters=15, pop_size=10):
        """
        Differential Evolution optimizer over parameter bounds.
        """
        # Bounds: [Kp_z, Ki_z, Kd_z, Kp_att, Ki_att, Kd_att, alpha, beta]
        bounds = [
            (5.0, 30.0), (1.0, 10.0), (1.0, 15.0), # z axis
            (2.0, 15.0), (0.5, 8.0),  (0.5, 10.0), # attitude axes
            (0.5, 1.2),  (0.01, 0.5)               # alpha, beta
        ]

        # Initialize Population
        population = []
        for _ in range(pop_size):
            candidate = [random.uniform(b[0], b[1]) for b in bounds]
            cost = self.evaluate_cost(candidate, is_fopid=is_fopid)
            population.append({'params': candidate, 'cost': cost})

        population.sort(key=lambda x: x['cost'])
        best = population[0]

        # Optimization loop
        for it in range(max_iters):
            for i in range(pop_size):
                # Pick 3 distinct random candidates
                candidates = [p for j, p in enumerate(population) if j != i]
                a, b, c = random.sample(candidates, 3)

                # Mutation & Crossover
                mutant = []
                F = 0.8
                CR = 0.7
                for k in range(len(bounds)):
                    if random.random() < CR:
                        val = a['params'][k] + F * (b['params'][k] - c['params'][k])
                        val = max(bounds[k][0], min(bounds[k][1], val))
                    else:
                        val = population[i]['params'][k]
                    mutant.append(val)

                mutant_cost = self.evaluate_cost(mutant, is_fopid=is_fopid)
                if mutant_cost < population[i]['cost']:
                    population[i] = {'params': mutant, 'cost': mutant_cost}

            population.sort(key=lambda x: x['cost'])
            if population[0]['cost'] < best['cost']:
                best = population[0]

        return best
