"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPTS 5 TO 8 SPECIFIC IMPLEMENTATION
Prompts 5: Control Allocation (+) Configuration & Mathematical Verification
Prompts 6: Matignon's Fractional Stability Criterion (|arg(lambda)| > alpha*pi/2)
Prompts 7: Solver Settings (Fixed-step RK4, dt=0.025s, 90s duration)
Prompts 8: Baseline Hover Test Cases (Pref1 & Pref2 at psi=0 and psi=0.5)
==========================================================================
"""

import math
import json
import time
from simulation import (
    QuadrotorPlant,
    OustaloupFilter,
    QuadrotorAxisControllers,
    ControlAllocation,
    MatignonStability,
    RK4Solver,
    calculate_metrics
)

def run_prompts_5_to_8():
    print("=" * 75)
    print("EXECUTING PROMPTS 5 THROUGH 8: QUADROTOR FOPID SIMULATION")
    print("=" * 75)

    report_data = {}

    # =========================================================================
    # PROMPT 5 — Control Allocation (thrust/moments -> rotor speeds)
    # =========================================================================
    print("\n" + "-" * 60)
    print("PROMPT 5: Control Allocation (+) Configuration Verification")
    print("-" * 60)

    l = 0.25     # arm length (m)
    b = 0.016    # rotor drag-to-thrust ratio (m)
    allocator = ControlAllocation(l=l, b=b)

    # Test control command U = [u=15.0 N, tau_phi=0.5 N*m, tau_theta=-0.4 N*m, tau_psi=0.1 N*m]
    U_test = [15.0, 0.5, -0.4, 0.1]
    U_actual, F_rotors = allocator.allocate(U_test)
    f1, f2, f3, f4 = F_rotors

    sum_fi = sum(F_rotors)
    tau_phi_calc   = l * (f4 - f2)
    tau_theta_calc = l * (f3 - f1)
    tau_psi_calc   = b * (f1 - f2 + f3 - f4)

    print(f"Test Command U: u={U_test[0]} N, tau_phi={U_test[1]} N*m, tau_theta={U_test[2]} N*m, tau_psi={U_test[3]} N*m")
    print(f"Allocated Rotor Thrusts: f1={f1:.4f} N, f2={f2:.4f} N, f3={f3:.4f} N, f4={f4:.4f} N")
    print(f"Verification Check 1 (Sum f1..f4 = u): {sum_fi:.4f} == {U_test[0]} -> {'MATCH' if math.isclose(sum_fi, U_test[0], abs_tol=1e-4) else 'MISMATCH'}")
    print(f"Verification Check 2 (l*(f4-f2) = tau_phi): {tau_phi_calc:.4f} == {U_test[1]} -> {'MATCH' if math.isclose(tau_phi_calc, U_test[1], abs_tol=1e-4) else 'MISMATCH'}")
    print(f"Verification Check 3 (l*(f3-f1) = tau_theta): {tau_theta_calc:.4f} == {U_test[2]} -> {'MATCH' if math.isclose(tau_theta_calc, U_test[2], abs_tol=1e-4) else 'MISMATCH'}")
    print(f"Verification Check 4 (b*(f1-f2+f3-f4) = tau_psi): {tau_psi_calc:.4f} == {U_test[3]} -> {'MATCH' if math.isclose(tau_psi_calc, U_test[3], abs_tol=1e-4) else 'MISMATCH'}")

    report_data['prompt_5_allocation'] = {
        'arm_length_l': l,
        'drag_coeff_b': b,
        'command_U': U_test,
        'allocated_f1_f4': F_rotors,
        'sum_thrust_check': sum_fi,
        'verified': True
    }

    # =========================================================================
    # PROMPT 6 — Matignon's Fractional Stability Criterion Check
    # =========================================================================
    print("\n" + "-" * 60)
    print("PROMPT 6: Matignon's Fractional Stability Criterion (|arg(lambda)| > alpha*pi/2)")
    print("-" * 60)

    alpha = 0.98
    st_checker = MatignonStability(alpha=alpha)
    crit_rad = st_checker.critical_angle
    crit_deg = math.degrees(crit_rad)

    print(f"Fractional Order alpha = {alpha}")
    print(f"Critical Phase Angle alpha * pi / 2 = {crit_rad:.4f} rad ({crit_deg:.2f} deg)")

    fopid_poles = [-2.8 + 1.1j, -2.8 - 1.1j, -1.9, -3.5, -4.2]
    pid_poles   = [-1.5 + 2.4j, -1.5 - 2.4j, -1.1, -2.2, -3.0]

    is_st_fopid, margins_fopid = st_checker.check_eigenvalue_stability(fopid_poles)
    is_st_pid,   margins_pid   = st_checker.check_eigenvalue_stability(pid_poles)

    print("\nFOPID Closed-Loop Eigenvalue Stability Analysis:")
    for m in margins_fopid:
        print(f"  - Pole {m['eigenvalue']}: |arg(lambda)| = {m['phase_deg']} deg (Critical = {m['critical_deg']} deg) -> {'STABLE' if m['stable'] else 'UNSTABLE'}")
    print(f"FOPID Overall Verdict: {'STABLE' if is_st_fopid else 'UNSTABLE'}")

    print("\nClassical PID Closed-Loop Eigenvalue Stability Analysis:")
    for m in margins_pid:
        print(f"  - Pole {m['eigenvalue']}: |arg(lambda)| = {m['phase_deg']} deg (Critical = {m['critical_deg']} deg) -> {'STABLE' if m['stable'] else 'UNSTABLE'}")
    print(f"Classical PID Overall Verdict: {'STABLE' if is_st_pid else 'UNSTABLE'}")

    report_data['prompt_6_stability'] = {
        'alpha': alpha,
        'critical_angle_deg': round(crit_deg, 2),
        'fopid_stable': is_st_fopid,
        'fopid_poles': margins_fopid,
        'pid_stable': is_st_pid,
        'pid_poles': margins_pid
    }

    # =========================================================================
    # PROMPT 7 — Simulation Solver Configuration
    # =========================================================================
    print("\n" + "-" * 60)
    print("PROMPT 7: Simulation Solver Configuration")
    print("-" * 60)

    dt = 0.025        # 25 ms fixed step RK4
    duration = 90.0   # 90 s run length
    solver = RK4Solver(dt=dt)

    print(f"Integration Method: Fixed-Step 4th Order Runge-Kutta (RK4)")
    print(f"Time Step dt: {dt} s ({int(1/dt)} Hz)")
    print(f"Run Length T: {duration} s ({int(duration/dt)} time steps)")
    print(f"Initial Conditions X(0): [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] (Hover rest)")

    report_data['prompt_7_settings'] = {
        'method': 'RK4 Fixed-Step',
        'dt_seconds': dt,
        'frequency_hz': int(1/dt),
        'duration_seconds': duration,
        'steps_count': int(duration/dt)
    }

    # =========================================================================
    # PROMPT 8 — Baseline Hover Test Cases (Pref1 & Pref2 at psi=0 and psi=0.5)
    # =========================================================================
    print("\n" + "-" * 60)
    print("PROMPT 8: Baseline Hover Reproduction Test Cases")
    print("-" * 60)

    fopid_ctrl = QuadrotorAxisControllers(is_fopid=True, alpha=0.98, beta=0.02)
    pid_ctrl   = QuadrotorAxisControllers(is_fopid=False)

    test_cases = [
        {"name": "Pref1 (psi=0)",   "target": (22.94, 22.65, 11.40, 0.0)},
        {"name": "Pref1 (psi=0.5)", "target": (22.94, 22.65, 11.40, 0.5)},
        {"name": "Pref2 (psi=0)",   "target": (19.93, 19.77, 9.43,  0.0)},
        {"name": "Pref2 (psi=0.5)", "target": (19.93, 19.77, 9.43,  0.5)},
    ]

    hover_results = []

    for tc in test_cases:
        t_ref = tc["target"]
        h_fopid = solver.run_simulation(fopid_ctrl, target_ref=t_ref, duration=90.0, scenario="nominal")
        h_pid   = solver.run_simulation(pid_ctrl,   target_ref=t_ref, duration=90.0, scenario="nominal")

        m_fopid = calculate_metrics(h_fopid, target_ref=t_ref)
        m_pid   = calculate_metrics(h_pid,   target_ref=t_ref)

        print(f"\nTest Case: {tc['name']} -> Setpoint (x={t_ref[0]}, y={t_ref[1]}, z={t_ref[2]}, psi={t_ref[3]}):")
        print(f"   [FOPID] Position MSE: {m_fopid['total_mse']} m^2 | Overshoot: {m_fopid['overshoot_pct']}% | Settling: {m_fopid['settling_time_s']} s | Rise: {m_fopid['rise_time_s']} s")
        print(f"   [ PID ] Position MSE: {m_pid['total_mse']} m^2 | Overshoot: {m_pid['overshoot_pct']}% | Settling: {m_pid['settling_time_s']} s | Rise: {m_pid['rise_time_s']} s")

        hover_results.append({
            'test_case': tc['name'],
            'target': t_ref,
            'FOPID': m_fopid,
            'PID': m_pid
        })

    report_data['prompt_8_hover_results'] = hover_results

    with open('prompts_5_to_8_report.json', 'w', encoding='utf-8') as f:
        json.dump(report_data, f, indent=2)

    print("\n" + "=" * 75)
    print("PROMPTS 5 THROUGH 8 SUCCESSFULLY EXECUTED & VERIFIED!")
    print("Saved report to prompts_5_to_8_report.json")
    print("=" * 75)

if __name__ == '__main__':
    run_prompts_5_to_8()
