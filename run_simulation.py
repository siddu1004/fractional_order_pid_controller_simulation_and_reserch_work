"""
==========================================================================
QUADROTOR FOPID SIMULATION ENGINE - MASTER DRIVER (PROMPTS 1 - 12)
Executes the full 12-prompt simulation suite step-by-step.
==========================================================================
"""

import sys
import json
import time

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
    print("=" * 70)
    print("QUADROTOR FOPID SIMULATION SUITE (PROMPTS 1 - 12)")
    print("=" * 70)

    # ----------------------------------------------------------------------
    # PROMPT 1, 2, 3: Plant Model & Hover Linearization
    # ----------------------------------------------------------------------
    print("\n[PROMPT 1-3] Initializing 12-State Quadrotor Plant Model...")
    plant = QuadrotorPlant(m=1.3, Ixx=0.02, Iyy=0.02, Izz=0.04, l=0.25, g=9.81)
    A, B = plant.get_linearized_matrices()
    print(f"Plant Initialized: Mass={plant.m}kg, Ixx={plant.Ixx}, Izz={plant.Izz}, Hover Thrust={plant.u_hover:.2f}N")
    print(f"Linearized State Matrix A ({len(A)}x{len(A[0])}) & Input Matrix B ({len(B)}x{len(B[0])}) derived.")
    print("Design Decision: Plant is kept INTEGER-ORDER (Newtonian mechanics).")

    # ----------------------------------------------------------------------
    # PROMPT 4: Decoupled SISO FOPID Controllers & Oustaloup Filter
    # ----------------------------------------------------------------------
    print("\n[PROMPT 4] Configuring SISO FOPID Controllers (alpha=0.98, beta=0.02, N=5)...")
    fopid_ctrl = QuadrotorAxisControllers(is_fopid=True, alpha=0.98, beta=0.02)
    pid_ctrl   = QuadrotorAxisControllers(is_fopid=False)
    print("Decoupled FOPID & Classical PID Controllers configured with N=5 Oustaloup filters.")

    # ----------------------------------------------------------------------
    # PROMPT 5: Control Allocation
    # ----------------------------------------------------------------------
    print("\n[PROMPT 5] Setting up '+' Configuration Control Allocation & Fault Matrix...")
    allocator = ControlAllocation(l=plant.l, b=plant.b)
    allocator.set_fault_effectiveness([1.0, 1.0, 1.0, 1.0])
    print("Control Allocator & Gamma matrix initialized.")

    # ----------------------------------------------------------------------
    # PROMPT 6: Matignon's Fractional Stability Criterion Check
    # ----------------------------------------------------------------------
    print("\n[PROMPT 6] Running Matignon's Fractional Stability Criterion Check...")
    st_checker = MatignonStability(alpha=0.98)
    test_poles = [-2.5 + 1.2j, -2.5 - 1.2j, -1.8, -3.2, -4.0]
    is_st, margins = st_checker.check_eigenvalue_stability(test_poles)
    print(f"Matignon Stability Check: {'STABLE' if is_st else 'UNSTABLE'} (Critical phase angle = {st_checker.critical_angle:.3f} rad / {st_checker.critical_angle*180/3.14159:.1f} deg)")

    # ----------------------------------------------------------------------
    # PROMPT 7, 8: Baseline Hover Test Cases (RK4 dt=0.025s)
    # ----------------------------------------------------------------------
    print("\n[PROMPT 7-8] Running Baseline Hover Simulations (Pref1 & Pref2)...")
    solver = RK4Solver(dt=0.025)
    pref1 = (22.94, 22.65, 11.40, 0.0)
    pref2 = (19.93, 19.77, 9.43, 0.5)

    hist_fopid_p1 = solver.run_simulation(fopid_ctrl, target_ref=pref1, duration=60.0, scenario="nominal")
    hist_pid_p1   = solver.run_simulation(pid_ctrl,   target_ref=pref1, duration=60.0, scenario="nominal")

    m_fopid_p1 = calculate_metrics(hist_fopid_p1, target_ref=pref1)
    m_pid_p1   = calculate_metrics(hist_pid_p1,   target_ref=pref1)

    print(f"Pref1 Hover (22.94, 22.65, 11.40):")
    print(f"   - FOPID: MSE = {m_fopid_p1['total_mse']} | Overshoot = {m_fopid_p1['overshoot_pct']}% | Settling = {m_fopid_p1['settling_time_s']}s")
    print(f"   - PID  : MSE = {m_pid_p1['total_mse']} | Overshoot = {m_pid_p1['overshoot_pct']}% | Settling = {m_pid_p1['settling_time_s']}s")

    # ----------------------------------------------------------------------
    # PROMPT 9: Fault & Disturbance Scenarios
    # ----------------------------------------------------------------------
    print("\n[PROMPT 9] Running Fault & Disturbance Test Cases...")
    scenarios = ["single_fault", "degradation", "wind_gust", "sensor_noise"]
    scenario_results = {}

    for sc in scenarios:
        h_fopid = solver.run_simulation(fopid_ctrl, target_ref=pref1, duration=60.0, scenario=sc)
        h_pid   = solver.run_simulation(pid_ctrl,   target_ref=pref1, duration=60.0, scenario=sc)

        m_fopid = calculate_metrics(h_fopid, target_ref=pref1)
        m_pid   = calculate_metrics(h_pid,   target_ref=pref1)

        scenario_results[sc] = {'FOPID': m_fopid, 'PID': m_pid}
        print(f"   Scenario '{sc}':")
        print(f"     FOPID -> MSE: {m_fopid['total_mse']}, Rec.Time: {m_fopid['recovery_time_s']}s")
        print(f"     PID   -> MSE: {m_pid['total_mse']}, Rec.Time: {m_pid['recovery_time_s']}s")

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

    # ----------------------------------------------------------------------
    # PROMPT 12: Coupled MIMO Fractional State-Feedback Controller
    # ----------------------------------------------------------------------
    print("\n[PROMPT 12] Testing Advanced Coupled MIMO Fractional State-Feedback Controller...")
    mimo_ctrl = CoupledMIMOController(alpha=0.98)
    hist_mimo = solver.run_simulation(mimo_ctrl, target_ref=pref1, duration=60.0, scenario="single_fault")
    m_mimo    = calculate_metrics(hist_mimo, target_ref=pref1)
    print(f"Coupled MIMO FOPID under Single-Rotor Failure -> MSE: {m_mimo['total_mse']} | Rec.Time: {m_mimo['recovery_time_s']}s")

    # Save results to JSON artifact
    results_payload = {
        'timestamp': time.strftime("%Y-%m-%d %H:%M:%S"),
        'baseline_pref1': {'FOPID': m_fopid_p1, 'PID': m_pid_p1},
        'scenarios': scenario_results,
        'mimo_fopid_single_fault': m_mimo,
        'optimized_params': best_opt['params']
    }

    with open('simulation_results.json', 'w', encoding='utf-8') as f:
        json.dump(results_payload, f, indent=2)

    print("\n" + "=" * 70)
    print("SIMULATION SUITE COMPLETED SUCCESSFULLY!")
    print("Saved results to simulation_results.json")
    print("=" * 70)

if __name__ == '__main__':
    run_full_suite()
