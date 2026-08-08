"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPTS 7, 8, 9: RK4 SOLVER & TEST SCENARIOS
Integrator: RK4 Fixed-Step dt=0.025s.
Includes baseline hover reproduction and fault/wind disturbance scenarios.
==========================================================================
"""

import math
import random
from .plant import QuadrotorPlant
from .allocation import ControlAllocation
from .controller import QuadrotorAxisControllers, CoupledMIMOController
from .matrix import vec_add, vec_scale

class RK4Solver:
    """
    Prompts 7, 8, 9: Fixed-Step RK4 Solver & Fault Scenario Execution Engine.
    dt = 0.025 s (25 ms)
    """
    def __init__(self, dt=0.025):
        self.dt = dt
        self.plant = QuadrotorPlant()
        self.allocator = ControlAllocation()

    def run_simulation(self, controller, target_ref=(22.94, 22.65, 11.40, 0.0), duration=90.0, scenario="nominal"):
        """
        Runs complete simulation for duration seconds.
        scenario options:
          - "nominal": Healthy hover
          - "single_fault": Rotor 1 thrust -> 0 at t=30s
          - "double_fault": Rotors 1 & 3 -> 0 at t=30s
          - "degradation": Rotor 1 thrust -> 50% at t=30s
          - "wind_gust": 2N force along +x for t=20s to t=25s
          - "sensor_noise": std dev = 1 deg (0.0175 rad) on attitude readings
        """
        dt = self.dt
        steps = int(duration / dt)
        controller.reset()
        self.allocator.set_fault_effectiveness([1.0, 1.0, 1.0, 1.0])

        # Initial state: X = [phi, dphi, theta, dtheta, psi, dpsi, x, dx, y, dy, z, dz]
        X = [0.0] * 12
        history = {
            'time': [],
            'x': [], 'y': [], 'z': [],
            'phi': [], 'theta': [], 'psi': [],
            'u': [], 'tau_phi': [], 'tau_theta': [], 'tau_psi': [],
            'f1': [], 'f2': [], 'f3': [], 'f4': [],
            'error_x': [], 'error_y': [], 'error_z': []
        }

        x_ref, y_ref, z_ref, psi_ref = target_ref

        for step in range(steps):
            t = step * dt

            # Handle Scenario Triggers (Prompt 9)
            F_wind = [0.0, 0.0, 0.0]
            if scenario == "wind_gust" and 20.0 <= t <= 25.0:
                F_wind[0] = 2.0  # 2 N force along +x

            if scenario == "single_fault" and t >= 30.0:
                self.allocator.set_fault_effectiveness([0.0, 1.0, 1.0, 1.0])

            if scenario == "double_fault" and t >= 30.0:
                self.allocator.set_fault_effectiveness([0.0, 1.0, 0.0, 1.0])

            if scenario == "degradation" and t >= 30.0:
                self.allocator.set_fault_effectiveness([0.5, 1.0, 1.0, 1.0])

            # Sensor noise handling
            X_sensed = list(X)
            if scenario == "sensor_noise":
                noise_std = math.radians(1.0) # 1 degree std dev
                X_sensed[0] += random.gauss(0, noise_std) # phi
                X_sensed[2] += random.gauss(0, noise_std) # theta
                X_sensed[4] += random.gauss(0, noise_std) # psi

            # Compute control command
            if isinstance(controller, CoupledMIMOController):
                X_ref_12 = [0,0, 0,0, psi_ref,0, x_ref,0, y_ref,0, z_ref,0]
                U_cmd = controller.compute(X_ref_12, X_sensed, dt, self.plant.u_hover)
            else:
                U_cmd = controller.compute([x_ref, y_ref, z_ref, psi_ref], X_sensed, dt, self.plant.u_hover)

            # Control allocation under fault Gamma matrix
            U_actual, F_rotors = self.allocator.allocate(U_cmd)

            # RK4 Integration step for nonlinear dynamics
            k1 = self.plant.nonlinear_dynamics(X, U_actual, F_wind)
            X_k2 = vec_add(X, vec_scale(k1, 0.5 * dt))
            k2 = self.plant.nonlinear_dynamics(X_k2, U_actual, F_wind)
            X_k3 = vec_add(X, vec_scale(k2, 0.5 * dt))
            k3 = self.plant.nonlinear_dynamics(X_k3, U_actual, F_wind)
            X_k4 = vec_add(X, vec_scale(k3, dt))
            k4 = self.plant.nonlinear_dynamics(X_k4, U_actual, F_wind)

            dX = [ (k1[i] + 2*k2[i] + 2*k3[i] + k4[i]) / 6.0 for i in range(12) ]
            X = vec_add(X, vec_scale(dX, dt))

            # Record metrics
            history['time'].append(t)
            history['phi'].append(X[0])
            history['theta'].append(X[2])
            history['psi'].append(X[4])
            history['x'].append(X[6])
            history['y'].append(X[8])
            history['z'].append(X[10])
            history['u'].append(U_actual[0])
            history['tau_phi'].append(U_actual[1])
            history['tau_theta'].append(U_actual[2])
            history['tau_psi'].append(U_actual[3])
            history['f1'].append(F_rotors[0])
            history['f2'].append(F_rotors[1])
            history['f3'].append(F_rotors[2])
            history['f4'].append(F_rotors[3])
            history['error_x'].append(x_ref - X[6])
            history['error_y'].append(y_ref - X[8])
            history['error_z'].append(z_ref - X[10])

        return history
