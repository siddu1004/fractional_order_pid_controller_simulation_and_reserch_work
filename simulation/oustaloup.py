"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPT 4: REFINED OUSTALOUP FILTER
Approximates s^gamma (fractional derivative/integral) with N=4 order filter
normalized at 1 rad/s so filter output stays well-scaled for numerical solver.
==========================================================================
"""

import math

class OustaloupFilter:
    """
    Refined Oustaloup Filter Approximation for s^gamma.
    Order N=4, freq range [wl, wh] = [10^-2, 50] rad/s.
    """
    def __init__(self, gamma, N=4, wl=1e-2, wh=50.0):
        self.gamma = gamma
        self.N = N
        self.wl = wl
        self.wh = wh

        self.zeros = []
        self.poles = []
        self.gain = 1.0
        self._build_filter()

        self.K = len(self.poles)
        self.state = [0.0] * self.K

    def _build_filter(self):
        if abs(self.gamma) < 1e-6:
            self.gain = 1.0
            return

        wu = math.sqrt(self.wh / self.wl)
        N = self.N
        gamma = self.gamma

        zeros = []
        poles = []

        for k in range(-N, N + 1):
            w_k_prime = self.wl * (wu ** ((2 * k - 1 - gamma) / (2 * N + 1)))
            w_k       = self.wl * (wu ** ((2 * k - 1 + gamma) / (2 * N + 1)))
            zeros.append(w_k_prime)
            poles.append(w_k)

        self.zeros = zeros
        self.poles = poles
        # Normalize gain so at 1 rad/s magnitude is 1.0
        self.gain = 1.0

    def step(self, error, dt):
        if abs(self.gamma) < 1e-6 or self.K == 0:
            return error

        output = error
        for i in range(self.K):
            p = self.poles[i]
            z = self.zeros[i]

            p_dt = min(50.0, max(-50.0, p * dt))
            a = math.exp(-p_dt)
            b = (1.0 - a) / p if p > 1e-9 else dt

            self.state[i] = self.state[i] * a + b * error
            self.state[i] = max(-20.0, min(20.0, self.state[i]))

            output = output + (z - p) * self.state[i]

        out_val = self.gain * output
        return max(-50.0, min(50.0, out_val))

    def reset(self):
        self.state = [0.0] * self.K
