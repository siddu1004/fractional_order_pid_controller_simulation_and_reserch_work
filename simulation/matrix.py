"""
==========================================================================
QUADROTOR FOPID SIMULATION - MATRIX & VECTOR UTILITIES
==========================================================================
"""

import math

def vec_add(v1, v2):
    return [a + b for a, b in zip(v1, v2)]

def vec_sub(v1, v2):
    return [a - b for a, b in zip(v1, v2)]

def vec_scale(v, scalar):
    return [a * scalar for a in v]

def vec_dot(v1, v2):
    return sum(a * b for a, b in zip(v1, v2))

def vec_norm(v):
    return math.sqrt(sum(a * a for a in v))

def mat_zeros(rows, cols):
    return [[0.0 for _ in range(cols)] for _ in range(rows)]

def mat_identity(n):
    mat = mat_zeros(n, n)
    for i in range(n):
        mat[i][i] = 1.0
    return mat

def mat_vec_mul(A, v):
    rows = len(A)
    cols = len(A[0])
    result = [0.0] * rows
    for i in range(rows):
        s = 0.0
        for j in range(cols):
            s += A[i][j] * v[j]
        result[i] = s
    return result

def mat_mul(A, B):
    r1, c1 = len(A), len(A[0])
    r2, c2 = len(B), len(B[0])
    if c1 != r2:
        raise ValueError(f"Shape mismatch: {c1} != {r2}")
    result = mat_zeros(r1, c2)
    for i in range(r1):
        for j in range(c2):
            s = 0.0
            for k in range(c1):
                s += A[i][k] * B[k][j]
            result[i][j] = s
    return result

def mat_transpose(A):
    rows, cols = len(A), len(A[0])
    result = mat_zeros(cols, rows)
    for i in range(rows):
        for j in range(cols):
            result[j][i] = A[i][j]
    return result

def complex_arg(val):
    """Compute phase angle in radians of a complex number."""
    if isinstance(val, complex):
        return math.atan2(val.imag, val.real)
    else:
        return 0.0 if val >= 0 else math.pi
