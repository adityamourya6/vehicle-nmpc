# Nonlinear vehicle dynamics for MPC

Six-state CasADi bicycle model with Euler and RK4 integration checks for a future nonlinear predictive controller.

[Technical report and validation](RESULTS.md) · [Engineering portfolio](https://github.com/adityamourya6)

## First check

Run from the repository root in a fresh Python 3.11 environment.

```sh
python -m pip install -r requirements.txt
python validate.py
```

## Model

[SupportFilesCar](support_file.py) computes global position, heading, longitudinal and lateral velocity, and yaw rate. Acceleration and front steering angle drive the model. Front and rear slip angles enter nonlinear tyre force curves.

Use `python test.py` for a single turning step. The optional `nmpc_vehicle_test.py` checks the acados Python interface in a separately configured environment. It does not solve an optimal control problem. See the [linear parameter-varying controller](https://github.com/adityamourya6/Model-Predictive-Control-Systems-Linear-Parameter-Variance-) for a complete control loop.
