# Nonlinear vehicle dynamics for MPC | Technical report

At 5 m/s initial speed, [validate.py](validate.py) runs 50 steps of 20 ms each at zero steering. Analytical displacement after one second is 5 + a/2 metres.

| Acceleration (m/s²) | Target (m) | Euler absolute error (m) | RK4 absolute error (m) |
|---:|---:|---:|---:|
| −1 | 4.5 | 0.010 | < 1e−10 |
| 0 | 5.0 | < 1e−10 | < 1e−10 |
| +1 | 5.5 | 0.010 | < 1e−10 |

The public version removes an unfinished solver declaration and fixes a scalar indexing error that applied the first derivative to all six states. The test checks all six states against straight-line kinematics. Cornering behaviour, tyre coefficients and closed-loop performance still need validation.
