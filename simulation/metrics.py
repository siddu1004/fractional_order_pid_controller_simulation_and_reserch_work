"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPT 11: METRICS & ANALYSIS
Computes MSE, Overshoot, Settling Time, Rise Time, and Fault Recovery Time.
==========================================================================
"""

import math

def calculate_metrics(history, target_ref=(22.94, 22.65, 11.40, 0.0), fault_time=30.0):
    """
    Prompt 11: Tabulate MSE, Max Overshoot (%), Settling Time (s), Rise Time (s), Recovery Time (s).
    """
    time = history['time']
    x, y, z = history['x'], history['y'], history['z']
    ex, ey, ez = history['error_x'], history['error_y'], history['error_z']
    x_ref, y_ref, z_ref, psi_ref = target_ref

    N = len(time)
    if N == 0:
        return {}

    dt = time[1] - time[0] if N > 1 else 0.025

    # 1. Mean Squared Error (MSE) of 3D Position
    mse_x = sum(e * e for e in ex) / N
    mse_y = sum(e * e for e in ey) / N
    mse_z = sum(e * e for e in ez) / N
    total_mse = mse_x + mse_y + mse_z

    # 2. Maximum Overshoot (%) on Altitude z
    max_z = max(z)
    overshoot_pct = max(0.0, (max_z - z_ref) / z_ref * 100.0) if z_ref > 0 else 0.0

    # 3. Rise Time (10% to 90% of z_ref)
    t_10, t_90 = None, None
    for t_val, z_val in zip(time, z):
        if t_10 is None and z_val >= 0.1 * z_ref:
            t_10 = t_val
        if t_90 is None and z_val >= 0.9 * z_ref:
            t_90 = t_val
            break
    rise_time = (t_90 - t_10) if (t_10 is not None and t_90 is not None) else duration_fallback(time)

    # 4. Settling Time (staying within 2% of z_ref)
    settling_time = time[-1]
    band = 0.02 * z_ref
    for i in range(N - 1, -1, -1):
        if abs(z[i] - z_ref) > band:
            settling_time = time[i]
            break

    # 5. Fault Recovery Time (after t = fault_time)
    recovery_time = 0.0
    fault_indices = [i for i, t in enumerate(time) if t >= fault_time]
    if fault_indices:
        idx_start = fault_indices[0]
        rec_idx = N - 1
        for i in range(N - 1, idx_start, -1):
            dist_3d = math.sqrt(ex[i]**2 + ey[i]**2 + ez[i]**2)
            if dist_3d > 0.05 * math.sqrt(x_ref**2 + y_ref**2 + z_ref**2):
                rec_idx = i
                break
        recovery_time = max(0.0, time[rec_idx] - fault_time)

    return {
        'total_mse': round(total_mse, 4),
        'mse_x': round(mse_x, 4),
        'mse_y': round(mse_y, 4),
        'mse_z': round(mse_z, 4),
        'overshoot_pct': round(overshoot_pct, 2),
        'rise_time_s': round(rise_time, 3),
        'settling_time_s': round(settling_time, 3),
        'recovery_time_s': round(recovery_time, 3)
    }

def duration_fallback(time_array):
    return time_array[-1] if len(time_array) > 0 else 0.0
