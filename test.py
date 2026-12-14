import casadi as ca
import numpy as np
import support_file
# Example vehicle model (use your SupportFilesCarNoDrivetrain with RK4 inside)
car = support_file.SupportFilesCar()

# For testing: build an Euler integrator
Ts = car.constants['Ts']
Xk = ca.SX.sym('Xk', 6)
Uk = ca.SX.sym('Uk', 2)

# Option 1: positional indexing
Xk1_euler = Xk + Ts * car.f(Xk, Uk)

integrator_euler = ca.Function('integrator_euler', [Xk, Uk], [Xk1_euler])


x0 = np.array([0, 0, 0, 5, 0, 0])   # [px, py, phi, vx, vy, omega]
u  = np.array([1.0, 0.1])           # [a, delta]

# One step with Euler
x1_euler = integrator_euler(x0, u).full().flatten()

# One step with RK4
x1_rk4 = car.integrator(x0, u).full().flatten()

print("Euler step:", x1_euler)
print("RK4 step: ", x1_rk4)

