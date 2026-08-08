"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPT 5: CONTROL ALLOCATION & FAULT MODEL
Maps thrust & moments (u, tau_phi, tau_theta, tau_psi) to rotor thrusts f1..f4
and applies actuator effectiveness matrix Gamma = diag(gamma1, gamma2, gamma3, gamma4).
==========================================================================
"""

class ControlAllocation:
    """
    Prompt 5: Plus (+) Configuration Control Allocator & Fault Effectiveness Matrix Gamma.
    l = arm length (0.25 m)
    c_drag = rotor drag-to-thrust ratio (0.016 m)
    """
    def __init__(self, l=0.25, b=0.016):
        self.l = l
        self.b = b
        self.gamma = [1.0, 1.0, 1.0, 1.0] # 1.0 = healthy, 0.0 = dead, 0.5 = 50% degraded

    def set_fault_effectiveness(self, gamma_list):
        """Set rotor health factors gamma = [gamma1, gamma2, gamma3, gamma4]."""
        self.gamma = [max(0.0, min(1.0, g)) for g in gamma_list]

    def allocate(self, U_commanded):
        """
        Maps U_commanded = [u, tau_phi, tau_theta, tau_psi] to rotor thrusts f1..f4.
        Then applies Gamma fault matrix: f_actual = Gamma * f_commanded.
        Recomputes actual U_actual = [u_act, tau_phi_act, tau_theta_act, tau_psi_act].
        """
        u, tau_phi, tau_theta, tau_psi = U_commanded

        # Plus (+) configuration allocation equations
        f1_cmd = u / 4.0 - tau_theta / (2.0 * self.l) + tau_psi / (4.0 * self.b)
        f2_cmd = u / 4.0 - tau_phi   / (2.0 * self.l) - tau_psi / (4.0 * self.b)
        f3_cmd = u / 4.0 + tau_theta / (2.0 * self.l) + tau_psi / (4.0 * self.b)
        f4_cmd = u / 4.0 + tau_phi   / (2.0 * self.l) - tau_psi / (4.0 * self.b)

        # Enforce non-negative rotor thrusts
        f1_cmd = max(0.0, f1_cmd)
        f2_cmd = max(0.0, f2_cmd)
        f3_cmd = max(0.0, f3_cmd)
        f4_cmd = max(0.0, f4_cmd)

        # Apply fault effectiveness Gamma matrix
        f1_act = self.gamma[0] * f1_cmd
        f2_act = self.gamma[1] * f2_cmd
        f3_act = self.gamma[2] * f3_cmd
        f4_act = self.gamma[3] * f4_cmd

        # Reconstruct actual thrust & moments under fault
        u_act         = f1_act + f2_act + f3_act + f4_act
        tau_phi_act   = self.l * (f4_act - f2_act)
        tau_theta_act = self.l * (f3_act - f1_act)
        tau_psi_act   = self.b * (f1_act - f2_act + f3_act - f4_act)

        U_actual = [u_act, tau_phi_act, tau_theta_act, tau_psi_act]
        F_rotors = [f1_act, f2_act, f3_act, f4_act]

        return U_actual, F_rotors
