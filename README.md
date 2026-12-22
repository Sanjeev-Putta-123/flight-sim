# Planar quadrotor flight control

A 2D quadrotor simulation in Python. An LQR controller flies the drone from the origin to a target 2 m to the right and 1 m up, then holds it there.

![State over time and flight path](lqr_flight.png)

The drone tilts clockwise to speed up toward the target, tilts back the other way to brake, and levels off.

## Model

The state is $x = [y, z, \theta, \dot y, \dot z, \dot\theta]$: sideways position, height, tilt (positive counterclockwise) and their rates. The inputs are the left and right rotor thrusts, $u_1$ and $u_2$. Newton's laws give:

$$\ddot y = -\frac{(u_1 + u_2)\sin\theta}{m}$$

$$\ddot z = \frac{(u_1 + u_2)\cos\theta}{m} - g$$

$$\ddot\theta = \frac{L (u_2 - u_1)}{I}$$

The mass is $m$ = 0.5 kg, the arm length is $L$ = 0.15 m and the moment of inertia is $I$ = 0.005 kg·m².

`sim_check.py` tests the model with no controller. With equal hover thrust the drone stays still. With 1% extra thrust on the left rotor it tips over within 2 seconds, so it needs a controller to stay up.

## Controller

1. **Linearize about hover.** For small tilts, $\sin\theta \approx \theta$ and $\cos\theta \approx 1$, which turns the model into $\dot x = Ax + B \delta u$, where $\delta u$ is the thrust above hover.
2. **Check controllability.** The controllability matrix has rank 6, so the two rotors can steer all six states, including sideways position, which they only reach by tilting.
3. **Compute the gain.** LQR picks the feedback $\delta u = -K(x - x_{target})$ that balances being off target (weighted by $Q$) against using thrust (weighted by $R$). SciPy solves the Riccati equation for $K$.
4. **Check stability.** All eigenvalues of $A - BK$ have negative real parts, so small errors die out.

The controller is designed on the linear model but tested on the full nonlinear one. Rotor thrust is limited to zero or above.

## Tuning

I compared three choices of $Q$, with $R$ as the identity:

| $Q$ (diagonal) | Time to within 5 cm | Largest tilt | Sideways overshoot |
|---|---|---|---|
| 1, 1, 1, 1, 1, 1 | 4.2 s | 13° | none |
| 7, 7, 1, 1, 1, 1 | 1.8 s | 27° | 3 cm |
| 10, 10, 1, 1, 1, 1 | 2.0 s | 31° | 7 cm |

Weighting position more heavily gets the drone there in less than half the time, but it tilts harder and slightly overshoots. Going from 7 to 10 doesn't help: the larger overshoot makes it settle a little later. The code uses 10.

## Limitations

The simulation has no wind, drag, sensor noise or motor lag, and the controller is given the exact state. There is no upper limit on thrust.

## Run it

On Windows:

```
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
.venv\Scripts\python sim_check.py
.venv\Scripts\python lqr.py
```

| File | What it does |
|---|---|
| `quadrotor.py` | Equations of motion |
| `sim_check.py` | Tests the model without a controller |
| `lqr.py` | Designs the controller, flies to the target and saves the plot |

I built this project with help from Claude Code, which explained the control theory and drafted the starter files and most of the math-heavy code. I worked through the model and controller step by step, entered and debugged the code, set the rotor sign convention and tuned the controller.
