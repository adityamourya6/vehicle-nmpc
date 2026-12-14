"""Compare one-second open-loop rollouts against straight-line kinematics."""
import numpy as np
from support_file import SupportFilesCar

model = SupportFilesCar()
for acceleration in (-1., 0., 1.):
    x = np.array([0., 0., 0., 5., 0., 0.])
    euler = x.copy()
    u = [acceleration, 0.]
    for _ in range(50):
        euler += .02 * model.f(euler, u).full().ravel()
        x = model.integrator(x, u).full().ravel()
    target = [5 + .5 * acceleration, 0., 0., 5 + acceleration, 0., 0.]
    np.testing.assert_allclose(x, target, atol=1e-10, rtol=0)
    print(acceleration, "position error (m), Euler / RK4:",
          abs(euler[0] - target[0]), abs(x[0] - target[0]))
