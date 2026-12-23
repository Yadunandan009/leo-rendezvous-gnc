# Convex approach guidance

State s = (x, y, z, xdot, ydot, zdot), thrust acceleration u = (ux, uy, uz), target frame
with x radial out and y along-track.

## Discrete dynamics

    sdot = A s + B u,   B = [0; I]
    s(k+1) = Phi(dt) s(k) + Bd u(k)          u held constant over the step
    Bd = integral_0^dt Phi(tau) B dtau = [ integral Phi_rv ; integral Phi_vv ]

With c = cos(n dt), sn = sin(n dt):

    integral Phi_rv = [ (1-c)/n^2          2(n dt - sn)/n^2              0         ]
                      [ 2(sn - n dt)/n^2   (4(1-c) - 1.5 (n dt)^2)/n^2   0         ]
                      [ 0                  0                             (1-c)/n^2 ]

    integral Phi_vv = Phi_rv(dt)             since Phi_vv = d/dt Phi_rv and Phi_rv(0) = 0

Check for small dt: Bd -> [ dt^2/2 I ; dt I ].

## Problem

    minimise    sum_k |u(k)| dt                                  (delta-v)
    subject to  s(k+1) = Phi s(k) + Bd u(k)                      linear equality
                |u(k)| <= u_max = F_max / m                      second-order cone
                sqrt(x(k)^2 + z(k)^2) <= -y(k) tan(theta)        second-order cone
                s(0) = hold point,  s(N) = 0                     linear equality

The hold point is behind the target (y < 0), hence the minus sign in the cone. Every
constraint is convex and so is the cost, so a solution found is the global optimum of the
discretised problem.

## Assumptions

- One thruster that can point anywhere (cost uses the 2-norm). Fixed thrusters on three
  axes would use the 1-norm.
- Constant mass.
- The cone is enforced at the time points only, not between them.
