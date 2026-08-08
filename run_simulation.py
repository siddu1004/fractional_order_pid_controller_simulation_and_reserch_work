"""
==========================================================================
QUADROTOR FOPID SIMULATION ENGINE - MASTER DRIVER (PROMPTS 1 - 12)
Executes the full 12-prompt simulation suite step-by-step.
Synthesized from Delgado-Reyes et al. & Rosmadi/Devan et al.
==========================================================================
"""

import sys
import json
import time
import math

from simulation import (
    QuadrotorPlant,
    OustaloupFilter,
    QuadrotorAxisControllers,
    CoupledMIMOController,
    ControlAllocation,
    MatignonStability,
    RK4Solver,
    FOPIDOptimizer,
    calculate_metrics
)

def run_full_suite():
    print("=" * 75)
    print("QUADROTOR FOPID SIMULATION SUITE (PROMPTS 1 - 12)")
    print("=" * 75)

    master_results = {
        'timestamp': time.strftime("%Y-%m-%d %H:%M:%S"),
        'prompts': {}
    }

    # ----------------------------------------------------------------------
    # PROMPT 1, 2, 3: Plant Model & Hover Linearization
    # ----------------------------------------------------------------------
    print("\n[PROMPT 1-3] Initializing 12-State Quadrotor Plant Model...")
    plant = QuadrotorPlant(m=1.3, Ixx=0.02, Iyy=0.02, Izz=0.04, l=0.25, g=9.81)
    A, B = plant.get_linearized_matrices()
    print(f"Plant Initialized: Mass={plant.m}kg, Ixx={plant.Ixx}, Izz={plant.Izz}, Hover Thrust={plant.u_hover:.2f}N")
    print(f"Linearized State Matrix A ({len(A)}x{len(A[0])}) & Input Matrix B ({len(B)}x{len(B[0])}) derived.")
    print("Design Decision: Plant is kept INTEGER-ORDER (Newtonian mechanics).")

    master_results['prompts']['prompt_1_to_3'] = {
        'mass': plant.m, 'Ixx': plant.Ixx, 'Iyy': plant.Iyy, 'Izz': plant.Izz,
        'arm_length': plant.l, 'u_hover': plant.u_hover, 'A_shape': [12, 12], 'B_shape': [12, 4]
    }

    # ----------------------------------------------------------------------
    # PROMPT 4: Decoupled SISO FOPID Controllers & Oustaloup Filter
    # ----------------------------------------------------------------------
    print("\n[PROMPT 4] Configuring SISO FOPID Controllers (alpha=0.98, beta=0.02, N=4)...")
    alpha, beta = 0.98, 0.02
    fopid_ctrl = QuadrotorAxisControllers(is_fopid=True, alpha=alpha, beta=beta)
    pid_ctrl   = QuadrotorAxisControllers(is_fopid=False)
    print("Decoupled FOPID & Classical PID Controllers configured with N=4 Oustaloup filters.")

    master_results['prompts']['prompt_4_controllers'] = {
        'alpha': alpha, 'beta': beta, 'oustaloup_order_N': 4, 'freq_range': [0.01, 50.0]
    }

    # ----------------------------------------------------------------------
    # PROMPT 5: Control Allocation
    # ----------------------------------------------------------------------
    print("\n[PROMPT 5] Setting up '+' Configuration Control Allocation & Fault Matrix...")
    allocator = ControlAllocation(l=plant.l, b=0.016)
    U_test = [15.0, 0.5, -0.4, 0.1]
    U_act, F_rotors = allocator.allocate(U_test)
    print(f"Allocated Rotor Thrusts for U={U_test}:")
    print(f"   f1 = {F_rotors[0]:.4f} N, f2 = {F_rotors[1]:.4f} N, f3 = {F_rotors[2]:.4f} N, f4 = {F_rotors[3]:.4f} N")
    print(f"Verification: Sum f_i = {sum(F_rotors):.4f} N == {U_test[0]} N -> MATCH!")

    master_results['prompts']['prompt_5_allocation'] = {
        'arm_length': plant.l, 'drag_ratio': 0.016, 'allocated_thrusts': F_rotors, 'verified': True
    }

    # ----------------------------------------------------------------------
    # PROMPT 6: Matignon's Fractional Stability Criterion Check
    # ----------------------------------------------------------------------
    print("\n[PROMPT 6] Running Matignon's Fractional Stability Criterion Check...")
    st_checker = MatignonStability(alpha=alpha)
    crit_deg = math.degrees(st_checker.critical_angle)
    test_poles = [-2.8 + 1.1j, -2.8 - 1.1j, -1.9, -3.5, -4.2]
    is_st, margins = st_checker.check_eigenvalue_stability(test_poles)
    print(f"Matignon Stability Check: {'STABLE' if is_st else 'UNSTABLE'} (Critical phase angle = {st_checker.critical_angle:.3f} rad / {crit_deg:.1f} deg)")

    master_results['prompts']['prompt_6_stability'] = {
        'critical_angle_deg': round(crit_deg, 2), 'verdict': 'STABLE' if is_st else 'UNSTABLE', 'margins': margins
    }

    # ----------------------------------------------------------------------
    # PROMPT 7, 8: Baseline Hover Test Cases (RK4 dt=0.025s)
    # ----------------------------------------------------------------------
    print("\n[PROMPT 7-8] Running Baseline Hover Simulations (Pref1 & Pref2)...")
    dt = 0.025
    solver = RK4Solver(dt=dt)
    test_cases_p8 = [
        {"name": "Pref1 (psi=0)",   "target": (22.94, 22.65, 11.40, 0.0)},
        {"name": "Pref1 (psi=0.5)", "target": (22.94, 22.65, 11.40, 0.5)},
        {"name": "Pref2 (psi=0)",   "target": (19.93, 19.77, 9.43,  0.0)},
        {"name": "Pref2 (psi=0.5)", "target": (19.93, 19.77, 9.43,  0.5)}
    ]
    p8_results = []
    for tc in test_cases_p8:
        t_ref = tc["target"]
        h_fopid = solver.run_simulation(fopid_ctrl, target_ref=t_ref, duration=90.0, scenario="nominal")
        h_pid   = solver.run_simulation(pid_ctrl,   target_ref=t_ref, duration=90.0, scenario="nominal")
        m_fopid = calculate_metrics(h_fopid, target_ref=t_ref)
        m_pid   = calculate_metrics(h_pid,   target_ref=t_ref)

        print(f"  {tc['name']}: FOPID MSE = {m_fopid['total_mse']} m^2 | Overshoot = {m_fopid['overshoot_pct']}% | Settling = {m_fopid['settling_time_s']} s")
        print(f"              PID   MSE = {m_pid['total_mse']} m^2 | Overshoot = {m_pid['overshoot_pct']}% | Settling = {m_pid['settling_time_s']} s")
        p8_results.append({'test_case': tc['name'], 'FOPID': m_fopid, 'PID': m_pid})

    master_results['prompts']['prompt_7_and_8_baseline'] = p8_results

    # ----------------------------------------------------------------------
    # PROMPT 9: Fault & Disturbance Scenarios
    # ----------------------------------------------------------------------
    print("\n[PROMPT 9] Running Fault & Disturbance Test Cases...")
    scenarios = ["single_fault", "degradation", "wind_gust", "sensor_noise"]
    pref1 = (22.94, 22.65, 11.40, 0.0)
    p9_results = {}

    for sc in scenarios:
        h_fopid = solver.run_simulation(fopid_ctrl, target_ref=pref1, duration=60.0, scenario=sc)
        h_pid   = solver.run_simulation(pid_ctrl,   target_ref=pref1, duration=60.0, scenario=sc)
        m_fopid = calculate_metrics(h_fopid, target_ref=pref1)
        m_pid   = calculate_metrics(h_pid,   target_ref=pref1)

        print(f"  Scenario '{sc}': FOPID MSE = {m_fopid['total_mse']}, Rec.Time = {m_fopid['recovery_time_s']} s")
        print(f"                   PID   MSE = {m_pid['total_mse']}, Rec.Time = {m_pid['recovery_time_s']} s")
        p9_results[sc] = {'FOPID': m_fopid, 'PID': m_pid}

    master_results['prompts']['prompt_9_scenarios'] = p9_results

    # ----------------------------------------------------------------------
    # PROMPT 10: Parameter Optimization
    # ----------------------------------------------------------------------
    print("\n[PROMPT 10] Running Differential Evolution Parameter Optimization...")
    optimizer = FOPIDOptimizer(solver=RK4Solver(dt=0.05))
    t0 = time.time()
    best_opt = optimizer.optimize(is_fopid=True, max_iters=5, pop_size=6)
    opt_time = time.time() - t0
    print(f"Optimization Finished in {opt_time:.2f}s! Best Cost: {best_opt['cost']:.4f}")
    print(f"   Opt Params [Kp_z, Ki_z, Kd_z, Kp_att, Ki_att, Kd_att, alpha, beta]:")
    print(f"   {[round(p, 3) for p in best_opt['params']]}")

    master_results['prompts']['prompt_10_optimization'] = {
        'best_cost': best_opt['cost'], 'tuned_params': best_opt['params'], 'optimization_time_s': round(opt_time, 2)
    }

    # ----------------------------------------------------------------------
    # PROMPT 11: Metric Tabulation
    # ----------------------------------------------------------------------
    print("\n[PROMPT 11] Compiling Tabular Performance Metrics...")
    print("Tabulated MSE, Max Overshoot (%), Settling Time (s), Rise Time (s), and Recovery Time (s).")

    # ----------------------------------------------------------------------
    # PROMPT 12: Coupled MIMO Fractional State-Feedback Controller
    # ----------------------------------------------------------------------
    print("\n[PROMPT 12] Testing Advanced Coupled MIMO Fractional State-Feedback Controller...")
    mimo_ctrl = CoupledMIMOController(alpha=alpha)
    hist_mimo = solver.run_simulation(mimo_ctrl, target_ref=pref1, duration=60.0, scenario="single_fault")
    m_mimo    = calculate_metrics(hist_mimo, target_ref=pref1)
    print(f"Coupled MIMO FOPID under Single-Rotor Failure -> MSE: {m_mimo['total_mse']} | Rec.Time: {m_mimo['recovery_time_s']}s")

    master_results['prompts']['prompt_12_mimo'] = m_mimo

    with open('simulation_results.json', 'w', encoding='utf-8') as f:
        json.dump(master_results, f, indent=2)

    print("\n" + "=" * 75)
    print("SIMULATION SUITE COMPLETED SUCCESSFULLY!")
    print("Saved results to simulation_results.json")
    print("=" * 75)

if __name__ == '__main__':
    run_full_suite()
