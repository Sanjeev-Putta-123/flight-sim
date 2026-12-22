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
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt
from quadrotor import dynamics, HOVER_THRUST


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
Q = np.diag([10,10,1,1,1,1])
R = np.eye(2)

P = scipy.linalg.solve_continuous_are(A, B, Q, R)
K = np.linalg.inv(R) @ B.T @ P
print("K =\n", K)
eigs = np.linalg.eigvals(A - B @ K)
print("Closed-loop eigenvalues: ", eigs)

# --- Step 4: fly to a waypoint ---
x_target = np.array([2.0,1.0, 0, 0, 0, 0])


def controller (x):
    du = - K @ (x - x_target)
    return np.clip(HOVER_THRUST + du, 0 , None)

def closed_loop(t, x):
    return dynamics(t, x, controller(x))

t_end = 8
sol = solve_ivp(closed_loop, (0, t_end), np.zeros(6),
                t_eval = np.linspace(0, t_end, 800))

print("Final position: y = ", sol.y[0,-1], "z =", sol.y[1, -1])


# ---- Plots ----
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))

# Left: position and angle over time
ax1.plot(sol.t, sol.y[0], label="y (m)")
ax1.plot(sol.t, sol.y[1], label="z (m)")
ax1.plot(sol.t, sol.y[2], label="theta (rad)")
ax1.axhline(2.0, color="gray", linestyle="--", linewidth=0.8)
ax1.axhline(1.0, color="gray", linestyle="--", linewidth=0.8)
ax1.set_xlabel("time (s)")
ax1.set_title("State over time")
ax1.legend()
ax1.grid(alpha=0.3)

# Right: the flight path seen from the side
ax2.plot(sol.y[0], sol.y[1], label="path")
ax2.plot(0, 0, "go", label="start")
ax2.plot(2, 1, "r*", markersize=14, label="target")
ax2.set_xlabel("y (m)")
ax2.set_ylabel("z (m)")
ax2.set_title("Flight path")
ax2.set_aspect("equal")
ax2.legend()
ax2.grid(alpha=0.3)

fig.tight_layout()
fig.savefig("lqr_flight.png", dpi=150)
print("Saved lqr_flight.png")
