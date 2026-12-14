import numpy as np

import casadi as ca
class SupportFilesCar:
    ''' The following functions interact with the main file'''

    def __init__(self):
        ''' Load the constants that do not change'''

        # Constants
        g=9.81
        m=1500
        Iz=3000
        lf=2
        lr=3
        Ts=0.02
        mju=0.02 # friction coefficient
        Bf, Cf_pace, Df = 9.0, 0.1, 100.0  # Pacejka front
        Br, Cr_pace, Dr = 17.0, 0.13, 120.0  # Pacejka rear
        self.constants = {
            'g': g, 'm': m, 'Iz': Iz, 'lf': lf, 'lr': lr, 'Ts': Ts,
            'Bf': Bf, 'Cf_pace': Cf_pace, 'Df': Df,
            'Br': Br, 'Cr_pace': Cr_pace, 'Dr': Dr
        }

        # placeholders
        self.f = None
        self.integrator = None
        self._build_dynamics()

        return None

    def _build_dynamics(self):
        C = self.constants
        # states: px,py,phi,vx,vy,omega
        x = ca.SX.sym('x', 6)
        u = ca.SX.sym('u', 2)  # a, delta

        px, py, phi, vx, vy, omega = x[0], x[1], x[2], x[3], x[4], x[5]
        a, delta = u[0], u[1]

        vx_safe = vx + 1e-3  # avoid div by zero(slip angles are divisible
                             # by vx if vx becomes zero it causes an error in model)

        # slip angles
        alpha_f = -ca.atan((omega * C['lf'] + vy) / vx_safe) + delta
        alpha_r = ca.atan((omega * C['lr'] - vy) / vx_safe)

        # lateral tire forces
        Ffy = C['Df'] * ca.sin(C['Cf_pace'] * ca.atan(C['Bf'] * alpha_f))
        Fry = C['Dr'] * ca.sin(C['Cr_pace'] * ca.atan(C['Br'] * alpha_r))

        # dynamics
        px_dot = vx * ca.cos(phi) - vy * ca.sin(phi)
        py_dot = vx * ca.sin(phi) + vy * ca.cos(phi)
        phi_dot = omega
        vx_dot = a - (Ffy * ca.sin(delta)) / C['m'] + vy * omega
        vy_dot = (Fry + Ffy * ca.cos(delta)) / C['m'] - vx * omega
        omega_dot = (C['lf'] * Ffy * ca.cos(delta) - C['lr'] * Fry) / C['Iz']

        xdot = ca.vertcat(px_dot, py_dot, phi_dot, vx_dot, vy_dot, omega_dot)

        self.f = ca.Function('f', [x, u], [xdot], ['x', 'u'], ['xdot'])

        # RK4 integrator
        Ts = C['Ts']
        Xk = ca.SX.sym('Xk', 6)
        Uk = ca.SX.sym('Uk', 2)

        k1 = self.f(Xk, Uk)
        k2 = self.f(Xk + Ts / 2 * k1, Uk)
        k3 = self.f(Xk + Ts / 2 * k2, Uk)
        k4 = self.f(Xk + Ts * k3, Uk)

        Xk1 = Xk + (Ts / 6) * (k1 + 2 * k2 + 2 * k3 + k4)

        self.integrator = ca.Function('integrator', [Xk, Uk], [Xk1], ['xk', 'uk'], ['xk1'])

