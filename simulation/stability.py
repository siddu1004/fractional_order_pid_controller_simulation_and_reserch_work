"""
==========================================================================
QUADROTOR FOPID SIMULATION - PROMPT 6: MATIGNON'S STABILITY CRITERION
Checks |arg(lambda)| > alpha * pi / 2 for closed-loop eigenvalues.
==========================================================================
"""

import math
from .matrix import complex_arg

class MatignonStability:
    """
    Prompt 6: Matignon's Fractional Order Stability Criterion
    System D^alpha X = A_cl X is asymptotically stable iff:
    |arg(eigenvalues(A_cl))| > alpha * pi / 2
    """
    def __init__(self, alpha=0.98):
        self.alpha = alpha
        self.critical_angle = alpha * (math.pi / 2.0)

    def check_eigenvalue_stability(self, eigenvalues):
        """
        eigenvalues: list of float or complex numbers representing closed-loop poles.
        Returns (is_stable, margin_list)
        """
        margins = []
        is_stable = True

        for ev in eigenvalues:
            arg = abs(complex_arg(ev))
            margin = arg - self.critical_angle
            margins.append({
                'eigenvalue': str(ev),
                'phase_rad': round(arg, 4),
                'phase_deg': round(math.degrees(arg), 2),
                'critical_deg': round(math.degrees(self.critical_angle), 2),
                'stable': bool(arg > self.critical_angle)
            })
            if arg <= self.critical_angle:
                is_stable = False

        return is_stable, margins
