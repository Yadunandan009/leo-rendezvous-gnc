# Relative navigation EKF

State s = (x, y, z, xdot, ydot, zdot), target frame, x radial out and y along-track.

## Measurement model

Range and two angles of the chaser's position, with rho = sqrt(x^2 + y^2):

    r     = sqrt(x^2 + y^2 + z^2)
    alpha = atan2(y, x)            azimuth, in the x-y plane, from the radial axis
    beta  = atan2(z, rho)          elevation, out of the plane

atan2 (not arctan(y/x)) keeps the quadrant and works at x = 0, which is where the hold
point is. Differences of angles are wrapped to [-pi, pi).

## Jacobian

    H = [  x/r             y/r             z/r        0 0 0 ]
        [ -y/rho^2         x/rho^2         0          0 0 0 ]
        [ -x z/(r^2 rho)  -y z/(r^2 rho)   rho/r^2    0 0 0 ]

The velocity columns are zero because no measurement depends on velocity. Velocity is still
estimated: the prediction step mixes it into position (the Phi_rv block), which builds
position-velocity correlations in P, and the gain P H' S^-1 then corrects velocity from a
position measurement.

H is undefined on the z axis (rho = 0), which includes the target itself.

## Filter

    predict   x = Phi x + Bd u             P = Phi P Phi' + Q,   Q = sigma_a^2 Bd Bd'
    update    x_0 = x^-,  and repeat for i:
                H_i = H(x_i)
                K_i = P H_i' (H_i P H_i' + R)^-1
                x_(i+1) = x^- + K_i ( z - h(x_i) - H_i (x^- - x_i) )
              P = (I - K H) P (I - K H)' + K R K'          (Joseph form)

## Why iterated, and why this much process noise

- Range is precise (0.1 m) while the initial position uncertainty is 100 m at 5 km. The
  range sphere departs from its tangent plane by about 100^2 / (2 x 5000) = 1 m over that
  uncertainty, ten times the range noise. One linearisation leaves the filter
  overconfident; relinearising at the estimate removes this.
- CW's error against the truth model changes slowly, unlike white noise. A process noise of
  1e-5 m/s^2 gives a mean NEES near 67 (ideal 6). 1e-4 gives 3.5: slightly cautious.
