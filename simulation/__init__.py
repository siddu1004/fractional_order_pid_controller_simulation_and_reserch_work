"""
Quadrotor FOPID Simulation Package
Synthesized from Delgado-Reyes et al. & Rosmadi/Devan et al.
"""

from .plant import QuadrotorPlant
from .oustaloup import OustaloupFilter
from .controller import ClassicalPID, DecoupledFOPID, QuadrotorAxisControllers, CoupledMIMOController
from .allocation import ControlAllocation
from .stability import MatignonStability
from .solver import RK4Solver
from .optimizer import FOPIDOptimizer
from .metrics import calculate_metrics

__all__ = [
    'QuadrotorPlant',
    'OustaloupFilter',
    'ClassicalPID',
    'DecoupledFOPID',
    'QuadrotorAxisControllers',
    'CoupledMIMOController',
    'ControlAllocation',
    'MatignonStability',
    'RK4Solver',
    'FOPIDOptimizer',
    'calculate_metrics'
]
