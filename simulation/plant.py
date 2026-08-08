"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPTS 1, 2, 3: PLANT MODEL & LINEARIZATION
12-State Newton-Euler Nonlinear Dynamics and Hover Linearization.
==========================================================================
"""

import math
from .matrix import mat_zeros

class QuadrotorPlant:
    """
    6-DOF Quadrotor Dynamics (Prompts 1, 2, 3)
    States: X = [phi, dphi, theta, dtheta, psi, dpsi, x, dx, y, dy, z, dz]
    Inputs: U = [u, tau_phi, tau_theta, tau_psi]
    """
    def __init__(self, m=1.3, Ixx=0.02, Iyy=0.02, Izz=0.04, l=0.25, g=9.81, b=1e-5):
        self.m = m          # kg
        self.Ixx = Ixx      # kg*m^2
        self.Iyy = Iyy      # kg*m^2
        self.Izz = Izz      # kg*m^2
        self.l = l          # m
        self.g = g          # m/s^2
        self.b = b          # drag coefficient
        self.u_hover = m * g # Nominal hover thrust (N)

    def nonlinear_dynamics(self, X, U, F_wind=(0.0, 0.0, 0.0)):
        """
        Compute dX/dt for 12 states:
        X[0]=phi,   X[1]=dphi,   X[2]=theta, X[3]=dtheta, X[4]=psi, X[5]=dpsi,
        X[6]=x,     X[7]=dx,     X[8]=y,     X[9]=dy,     X[10]=z,  X[11]=dz
        U[0]=u (total thrust), U[1]=tau_phi, U[2]=tau_theta, U[3]=tau_psi
        """
        phi, dphi, theta, dtheta, psi, dpsi = X[0], X[1], X[2], X[3], X[4], X[5]
        x, dx, y, dy, z, dz = X[6], X[7], X[8], X[9], X[10], X[11]
        u, tau_phi, tau_theta, tau_psi = U[0], U[1], U[2], U[3]

        c_phi, s_phi = math.cos(phi), math.sin(phi)
        c_theta, s_theta = math.cos(theta), math.sin(theta)
        c_psi, s_psi = math.cos(psi), math.sin(psi)

        # Rotational accelerations (Newton-Euler)
        ddphi   = ((self.Iyy - self.Izz) * dtheta * dpsi + tau_phi) / self.Ixx
        ddtheta = ((self.Izz - self.Ixx) * dphi * dpsi + tau_theta) / self.Iyy
        ddpsi   = ((self.Ixx - self.Iyy) * dphi * dtheta + tau_psi) / self.Izz

        # Translational accelerations
        ddx = (u / self.m) * (c_psi * s_theta * c_phi + s_psi * s_phi) + (F_wind[0] / self.m)
        ddy = (u / self.m) * (s_psi * s_theta * c_phi - c_psi * s_phi) + (F_wind[1] / self.m)
        ddz = (u / self.m) * (c_theta * c_phi) - self.g + (F_wind[2] / self.m)

        return [
            dphi,   ddphi,
            dtheta, ddtheta,
            dpsi,   ddpsi,
            dx,     ddx,
            dy,     ddy,
            dz,     ddz
        ]

    def get_linearized_matrices(self):
        """
        Prompt 2: Linearize about Hover (phi=theta=psi=0, z=0)
        Returns A (12x12) and B (12x4) matrices.
        """
        A = mat_zeros(12, 12)
        B = mat_zeros(12, 4)

        # Kinematic state derivatives: X_dot[0]=X[1], X_dot[2]=X[3], X_dot[4]=X[5]
        A[0][1] = 1.0
        A[2][3] = 1.0
        A[4][5] = 1.0

        # Position derivatives: X_dot[6]=X[7], X_dot[8]=X[9], X_dot[10]=X[11]
        A[6][7] = 1.0
        A[8][9] = 1.0
        A[10][11] = 1.0

        # Gravity coupling: ddx = g*theta, ddy = -g*phi
        A[7][2] = self.g     # ddx / dtheta
        A[9][0] = -self.g    # ddy / dphi

        # Input matrix B: U = [u_dev, tau_phi, tau_theta, tau_psi]
        B[1][1]  = 1.0 / self.Ixx   # tau_phi   -> ddphi
        B[3][2]  = 1.0 / self.Iyy   # tau_theta -> ddtheta
        B[5][3]  = 1.0 / self.Izz   # tau_psi   -> ddpsi
        B[11][0] = 1.0 / self.m     # u_dev     -> ddz

        return A, B
