"""LQR controller for the planar quadrotor.

Step 1: linearize the dynamics about hover:  x_dot = A x + B du
        (du = each rotor's thrust above hover thrust)
Step 2: check controllability
Step 3: design the LQR gain K
Step 4: fly to a waypoint

Run:  .venv\\Scripts\\python lqr.py
"""

import numpy as np
import scipy.linalg


from quadrotor import I, L, g, m

# ---- Step 1: linearize about hover ----
# State x = [y, z, theta, y_dot, z_dot, theta_dot]
# Input du = [du1, du2]  (u1 = left rotor, u2 = right rotor)

A = np.zeros((6, 6))
B = np.zeros((6, 2))

# TODO: fill in the nonzero entries of A and B.
# Rows 0-2 are the position rates (y_dot, z_dot, theta_dot).
# Rows 3-5 are the accelerations (y_ddot, z_ddot, theta_ddot).
# Python counts from 0, so A[3, 2] is row "y_ddot", column "theta".

A[0,3] = 1
A[1, 4] = 1
A[2, 5] = 1
A[3, 2] = -g

B[4,0] = 1/m
B[4,1] = 1/m
B[5,0] = -L/I
B[5,1] = L/I

print("A =\n", A)
print("B =\n", B)

# ---- Step 2: controllability ----

C = np.hstack([np.linalg.matrix_power(A, k) @ B for k in range(6)])
rank = np.linalg.matrix_rank(C)
print("Controllability matrix rank =", rank, "out of 6")

# ---- Step 3: LQR gain ----
Q = np.eye(6)
R = np.eye(2)

P = scipy.linalg.solve_continuous_are(A, B, Q, R)
K = np.linalg.inv(R) @ B.T @ P
print("K =\n", K)
eigs = np.linalg.eigvals(A - B @ K)
print("Closed-loop eigenvalues: ", eigs)
