"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPTS 4 & 12: CONTROLLERS
Includes Classical PID, Decoupled SISO FOPID, and Coupled MIMO FOPID.
==========================================================================
"""

import math
from .oustaloup import OustaloupFilter
from .matrix import mat_vec_mul, vec_sub, mat_zeros

class ClassicalPID:
    """Standard Integer-Order PID Controller with Anti-Windup"""
    def __init__(self, Kp=3.0, Ki=0.5, Kd=2.0):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, ref, val, dt):
        error = ref - val
        self.integral += error * dt
        self.integral = max(-10.0, min(10.0, self.integral))
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.prev_error = error

        return self.Kp * error + self.Ki * self.integral + self.Kd * derivative

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0


class DecoupledFOPID:
    """
    Decoupled SISO FOPID Controller (Prompt 4):
    U(s) = Kp * e(s) + Ki * s^-alpha * e(s) + Kd * s^beta * (de/dt)
    """
    def __init__(self, Kp=3.0, Ki=0.5, Kd=2.0, alpha=0.98, beta=0.02):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.alpha = alpha
        self.beta = beta

        self.frac_int = OustaloupFilter(gamma=-alpha, N=4, wl=1e-2, wh=50.0)
        self.frac_der = OustaloupFilter(gamma=beta, N=4, wl=1e-2, wh=50.0)
        self.prev_error = 0.0

    def compute(self, ref, val, dt):
        error = ref - val
        d_error = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.prev_error = error

        e_int = self.frac_int.step(error, dt)
        e_der = self.frac_der.step(d_error, dt)

        return self.Kp * error + self.Ki * e_int + self.Kd * e_der

    def reset(self):
        self.frac_int.reset()
        self.frac_der.reset()
        self.prev_error = 0.0


class QuadrotorAxisControllers:
    """
    Holds 4 independent controllers for [z, phi, theta, psi].
    """
    def __init__(self, is_fopid=True, Kp_set=None, Ki_set=None, Kd_set=None, alpha=0.98, beta=0.02):
        self.is_fopid = is_fopid
        # Gains for altitude & attitude loops
        Kp = Kp_set if Kp_set else [2.5, 2.0, 2.0, 1.5]
        Ki = Ki_set if Ki_set else [0.5, 0.3, 0.3, 0.2]
        Kd = Kd_set if Kd_set else [3.0, 1.0, 1.0, 0.8]

        if is_fopid:
            self.ctrl_z     = DecoupledFOPID(Kp[0], Ki[0], Kd[0], alpha, beta)
            self.ctrl_phi   = DecoupledFOPID(Kp[1], Ki[1], Kd[1], alpha, beta)
            self.ctrl_theta = DecoupledFOPID(Kp[2], Ki[2], Kd[2], alpha, beta)
            self.ctrl_psi   = DecoupledFOPID(Kp[3], Ki[3], Kd[3], alpha, beta)
        else:
            self.ctrl_z     = ClassicalPID(Kp[0], Ki[0], Kd[0])
            self.ctrl_phi   = ClassicalPID(Kp[1], Ki[1], Kd[1])
            self.ctrl_theta = ClassicalPID(Kp[2], Ki[2], Kd[2])
            self.ctrl_psi   = ClassicalPID(Kp[3], Ki[3], Kd[3])

    def compute(self, X_ref, X, dt, u_hover=12.7533):
        phi, dphi, theta, dtheta, psi, dpsi = X[0], X[1], X[2], X[3], X[4], X[5]
        x, dx, y, dy, z, dz = X[6], X[7], X[8], X[9], X[10], X[11]

        x_ref, y_ref, z_ref, psi_ref = X_ref[0], X_ref[1], X_ref[2], X_ref[3]

        theta_ref = 0.05 * (x_ref - x) - 0.08 * dx
        phi_ref   = -0.05 * (y_ref - y) + 0.08 * dy

        theta_ref = max(-0.26, min(0.26, theta_ref))
        phi_ref   = max(-0.26, min(0.26, phi_ref))

        u_dev     = self.ctrl_z.compute(z_ref, z, dt)
        tau_phi   = self.ctrl_phi.compute(phi_ref, phi, dt)
        tau_theta = self.ctrl_theta.compute(theta_ref, theta, dt)
        tau_psi   = self.ctrl_psi.compute(psi_ref, psi, dt)

        u = max(0.0, min(30.0, u_hover + u_dev))
        tau_phi   = max(-2.0, min(2.0, tau_phi))
        tau_theta = max(-2.0, min(2.0, tau_theta))
        tau_psi   = max(-1.0, min(1.0, tau_psi))

        return [u, tau_phi, tau_theta, tau_psi]

    def reset(self):
        self.ctrl_z.reset()
        self.ctrl_phi.reset()
        self.ctrl_theta.reset()
        self.ctrl_psi.reset()


class CoupledMIMOController:
    """
    Prompt 12 (Advanced/Novel): Coupled MIMO Fractional State-Feedback Controller
    """
    def __init__(self, Kp_mat=None, Ki_mat=None, alpha=0.98):
        self.alpha = alpha
        self.Kp_mat = Kp_mat if Kp_mat else mat_zeros(4, 12)
        self.Ki_mat = Ki_mat if Ki_mat else mat_zeros(4, 12)

        if Kp_mat is None:
            self.Kp_mat[0][10] = 2.5; self.Kp_mat[0][11] = 3.0
            self.Kp_mat[1][0]  = 2.0; self.Kp_mat[1][1]  = 1.0; self.Kp_mat[1][8] = -0.1
            self.Kp_mat[2][2]  = 2.0; self.Kp_mat[2][3]  = 1.0; self.Kp_mat[2][6] = 0.1
            self.Kp_mat[3][4]  = 1.5; self.Kp_mat[3][5]  = 0.8

        if Ki_mat is None:
            self.Ki_mat[0][10] = 0.5
            self.Ki_mat[1][0]  = 0.3
            self.Ki_mat[2][2]  = 0.3
            self.Ki_mat[3][4]  = 0.2

        self.frac_integrators = [OustaloupFilter(gamma=-alpha, N=4, wl=1e-2, wh=50.0) for _ in range(12)]

    def compute(self, X_ref_12, X, dt, u_hover=12.7533):
        e = vec_sub(X_ref_12, X)
        e_frac = [self.frac_integrators[i].step(e[i], dt) for i in range(12)]

        u_prop = mat_vec_mul(self.Kp_mat, e)
        u_int  = mat_vec_mul(self.Ki_mat, e_frac)

        u_dev = [u_prop[i] + u_int[i] for i in range(4)]

        u = max(0.0, min(30.0, u_hover + u_dev[0]))
        tau_phi   = max(-2.0, min(2.0, u_dev[1]))
        tau_theta = max(-2.0, min(2.0, u_dev[2]))
        tau_psi   = max(-1.0, min(1.0, u_dev[3]))

        return [u, tau_phi, tau_theta, tau_psi]

    def reset(self):
        for fi in self.frac_integrators:
            fi.reset()
