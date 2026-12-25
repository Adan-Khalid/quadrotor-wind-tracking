# 1. Theory

Every block of the code follows the equations on this page. Symbols: bold lower case for vectors, `R` for the rotation from body to world, `e3 = (0, 0, 1)`.

## 1.1 Frames and attitude

World frame: x east, y north, z up. Body frame: x forward, y left, z up (the frames of the x500 model files). Attitude is a unit quaternion `q = (qw, qx, qy, qz)` in the simulator. Euler angles (yaw `psi`, pitch `theta`, roll `phi`, applied in the order Z, Y, X so that `R = Rz(psi) Ry(theta) Rx(phi)`) are used only in the linear design model and for error angles.

From a rotation matrix: `psi = atan2(R(2,1), R(1,1))`, `theta = -asin(R(3,1))`, `phi = atan2(R(3,2), R(3,3))`.

## 1.2 Rigid body (Newton-Euler)

With position `p`, velocity `v` (world), body rates `w`, mass `m` and inertia `J` (body):

```
p' = v
v' = (R f_b) / m - g e3
q' = 1/2 q (x) (0, w)
w' = J^-1 (tau - w x J w)
```

`f_b` is the total body-frame force (thrust plus rotor drag) and `tau` the total body torque. `(x)` is the quaternion product. Mass and inertia include the four rotor links as point masses: `J = J_base + sum_k m_r (|r_k|^2 I - r_k r_k^T)`.

## 1.3 Motors, thrust and torque

Rotor `k` at body position `r_k` spins at `Omega_k`. As in the Gazebo motor model the x500 parameters come from, the commanded speed is capped at `Omega_max` and the rotor speed follows a first-order lag:

```
Omega_k' = (Omega_cmd,k - Omega_k) / tau,   tau = tau_up if Omega_cmd,k > Omega_k else tau_down
f_k = k_f Omega_k^2
tau_z,k = -s_k k_m f_k        (s_k = +1 for ccw, -1 for cw)
```

Collective thrust and torques follow from the allocation matrix:

```
[T; tau_x; tau_y; tau_z] = Lambda f,   Lambda = [1 ... 1; y_1 ... y_4; -x_1 ... -x_4; -s_1 k_m ... -s_4 k_m]
```

The torque rows come from `r_k x (f_k e3) = (y_k f_k, -x_k f_k, 0)`. `Lambda` (`V.A` in the code) is square and invertible for the X layout, so a wanted `[T; tau]` gives `f = Lambda^-1 [T; tau]`. The yaw row is the rotors' reaction torque, not the rotor drag of section 1.4. Each command is then limited to `0 <= f_k <= f_max = k_f Omega_max^2`.

## 1.4 Rotor drag

With wind `w_air` (world), the air-relative velocity in the body frame is `v_r = R^T (v - w_air)`; its part in the rotor plane is `v_perp = (v_r,x, v_r,y, 0)`. Each rotor adds

```
F_drag,k = -Omega_k c_d v_perp          (force, body frame, at r_k)
M_roll,k = -Omega_k c_r v_perp          (moment, body frame)
```

so the drag also gives a moment `sum_k r_k x F_drag,k`. Near hover the drag force is `-k_d v_perp` with `k_d = 4 Omega_h c_d`, linear in the air-relative speed, the form of Faessler et al. (2018). The rotor's own rotation (`w x r_k`) is left out of `v_r` because it is small next to the vehicle's speed.

## 1.5 Wind

`w_air(t) = w_mean + w_gust(t) + w_turb(t)`.

**Gust.** The MIL-F-8785C discrete gust rises as a 1-cosine: `V(x) = (V_m / 2)(1 - cos(pi x / d_m))` over the gust length `d_m`, then holds `V_m`. Here the rise is written in time, held, and mirrored to fall:

```
t0 <= t < t0 + t_r :           V = (V_m / 2)(1 - cos(pi (t - t0) / t_r))
t0 + t_r <= t < t1 :           V = V_m,                t1 = t0 + t_r + t_h
t1 <= t < t1 + t_f :           V = (V_m / 2)(1 + cos(pi (t - t1) / t_f))
otherwise :                    V = 0
```

**Turbulence.** MIL-F-8785C Dryden form at low altitude (`h` in feet, `W20` the wind speed at 20 ft):

```
L_w = h,        L_u = L_v = h / (0.177 + 0.000823 h)^1.2
sigma_w = 0.1 W20,     sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
```

Shaping filters, with `V` the speed at which the frozen turbulence passes the vehicle:

```
H_u(s) = sigma_u sqrt(2 L_u / (pi V)) / (1 + (L_u / V) s)
H_v(s) = sigma_v sqrt(L_v / (pi V)) (1 + sqrt(3) (L_v / V) s) / (1 + (L_v / V) s)^2
H_w(s) = sigma_w sqrt(L_w / (pi V)) (1 + sqrt(3) (L_w / V) s) / (1 + (L_w / V) s)^2
```

These give the one-sided spectra `Phi(omega) = |H(j omega)|^2`, whose integral over `0 <= omega < inf` is `sigma^2`. Driving `H` with white noise of two-sided spectral density `pi` therefore gives variance `(1 / 2pi) * pi * (2 sigma^2) = sigma^2`. The code puts each filter in state-space form, discretises it exactly (Van Loan's method: `expm` of a block matrix gives the transition and the noise covariance), and starts it from its stationary covariance. Three tests check this: the stationary variance of each discretised filter equals `sigma^2`; `|H(j omega)|^2` of each state-space filter equals the spectrum formula at nine frequencies to a relative 1e-9; and the averaged periodogram of a long generated record of `w` (300 segments of 120 s) is within 20 % of the formula in three bands around `V / L_w`. The frozen-turbulence speed `V` is the mean wind (with a floor of 1 m/s), not the vehicle's airspeed. At 3 m/s, `L_u / V` is close to the 23 s flight, so the `u` and `v` turbulence act mostly as a slow offset that differs from seed to seed; the sharp event is the gust. `u` lies along the mean wind, `v` across it (horizontal), `w` vertical.

## 1.6 Figure of eight and feedforward

The path is `f(s) = (A_x sin s, A_y sin 2s, z0)`. The path parameter starts at rest and speeds up smoothly over `T_r`:

```
s' = omega sigma(t / T_r),   sigma(tau) = 35 tau^4 - 84 tau^5 + 70 tau^6 - 20 tau^7   (tau <= 1),  1 after
```

`sigma` has zero first, second and third derivatives at both ends, so position is smooth up to the fourth derivative. Chain rule:

```
p'    = f' s'
p''   = f'' s'^2 + f' s''
p'''  = f''' s'^3 + 3 f'' s' s'' + f' s'''
p'''' = f'''' s'^4 + 6 f''' s'^2 s'' + 3 f'' s''^2 + 4 f'' s' s''' + f' s''''
```

**Feedforward (differential flatness, yaw held at zero).** The thrust vector that flies the reference in still air is `t = m (a_ref + g e3) + k_d (v_ref,x, v_ref,y, 0)`. Then `T_ff = |t|` and `z_B = t / |t|`. The reference attitude has zero yaw and is built as `R_ref = R_y(theta) R_x(phi)` with `phi = -asin(z_B,y)` and `theta = atan2(z_B,x, z_B,z)`, so that `R_ref e3 = z_B` (`tilt_rot.m`). With `z_B' = (t' - (z_B . t') z_B) / T_ff` and `t' = m j_ref + k_d (a_ref,x, a_ref,y, 0)`, the Euler rates are `phi' = -z_B,y' / sqrt(1 - z_B,y^2)` and `theta' = (z_B,z z_B,x' - z_B,x z_B,z') / (z_B,x^2 + z_B,z^2)`, and with zero yaw rate the body rates are `w_ref = (phi', cos(phi) theta', -sin(phi) theta')`. The feedforward torque is `tau_ff = J w_ref' + w_ref x J w_ref` (`w_ref'` by a central difference of the analytic `w_ref`), and the motor feedforward is `f_ff = Lambda^-1 [T_ff; tau_ff]`. All three controllers get exactly this feedforward.

## 1.7 Hover linearisation

About hover (`R = I`, `v = 0`, each rotor at `f_h = m g / 4`), with state `x = (p, v, eta, w)`, `eta = (phi, theta, psi)`, and input `u = (dT, tau)`:

```
p'   = v
v'   = g (theta, -phi, 0) - (k_d / m)(v_x, v_y, 0) + (0, 0, dT / m)
eta' = w
w'   = J^-1 (tau + M_v v)
```

`M_v = -Omega_h c_d [r_sum]x P - 4 Omega_h c_r P`, with `r_sum = sum_k r_k`, `[.]x` the cross-product matrix and `P = diag(1, 1, 0)`, is the drag moment per unit velocity. A test compares this hand linearisation with a numerical Jacobian of the nonlinear model. Three position-integral states `z' = p` are appended for integral action, giving 15 states.

The model is put in discrete time for a sample time `T_s` with a zero-order hold: `[A_d B_d; 0 I] = expm([A B; 0 0] T_s)`.

## 1.8 LQR

Continuous time (Astrom and Murray, eq. 7.30 and 7.33): `K = R^-1 B^T S` with `A^T S + S A - S B R^-1 B^T S + Q = 0`. Discrete time: `K = (R + B^T S B)^-1 B^T S A` with `S = A^T S A - A^T S B (R + B^T S B)^-1 B^T S A + Q`.

Solvers written here:
- continuous: the stable invariant subspace of the Hamiltonian `[A, -B R^-1 B^T; -Q, -A^T]` from an ordered real Schur form, `S = U21 U11^-1`;
- discrete: the structured doubling algorithm, `A_{k+1} = A_k (I + G_k H_k)^-1 A_k`, `G_{k+1} = G_k + A_k (I + G_k H_k)^-1 G_k A_k^T`, `H_{k+1} = H_k + A_k^T H_k (I + G_k H_k)^-1 A_k`, starting from `A_0 = A`, `G_0 = B R^-1 B^T`, `H_0 = Q`; `H_k` converges quadratically to `S`.

Weights follow Bryson's rule (Astrom and Murray, Exercise 7.16): `Q = diag(1 / x_max^2)`, `R = diag(1 / u_max^2)`, where `x_max` and `u_max` are the largest error and input I am willing to accept on each channel. In this section `R` is the input weight; elsewhere `R` is a rotation.

**Closed form for a damped double integrator** (`x1' = x2`, `x2' = -a x2 + b u`, `Q = diag(q1, q2)`, `R = r`). Writing `S = [s1 s2; s2 s3]`, the three distinct entries of (7.33) give

```
s2 = sqrt(q1 r) / b
s3 = (r / b^2) (-a + sqrt(a^2 + (b^2 / r)(2 s2 + q2)))
K  = (b / r) [s2, s3] = [sqrt(q1 / r),  (-a + sqrt(a^2 + (b^2 / r)(2 sqrt(q1 r) / b + q2))) / b]
```

With `a = 0` this is `K = [sqrt(q1 / r), sqrt(q2 / r + (2 / b) sqrt(q1 / r))]`. Textbook case: in Astrom and Murray's Example 7.9 the vertical channel has `a = c / m`, `b = 1 / m`, `q1 = q2 = 1`, `r = rho = 1`, so with the book's `m = 4`, `c = 0.05` the vertical gain row must be `K = [1, 4 (-0.0125 + sqrt(0.0125^2 + 0.5625))]`. At hover this vehicle's altitude channel (`a = 0`, `b = 1/m`) and yaw channel (`a = 0`, `b = 1/J_zz`) are of the same kind.

The motor thrust deviations `df = Lambda^-1 du` are the inputs the MPC uses. A cost `du^T R du` equals `df^T (Lambda^T R Lambda) df`, so an LQR designed on `du` with `R` and one designed on `df` with `R_f = Lambda^T R Lambda` are the same controller: `K_f = Lambda^-1 K`.

## 1.9 MPC with motor limits

Same discrete model and weights, inputs `df_0 ... df_{N-1}`, terminal weight `S` from the discrete Riccati equation:

```
minimise   sum_{k=0}^{N-1} (x_k^T Q x_k + df_k^T R_f df_k) + x_N^T S x_N
subject to x_{k+1} = A_d x_k + B_d df_k,    -f_ff,k <= df_k <= f_max - f_ff,k
```

Stacking `X = Phi x_0 + Gamma U` (the condensed form: the states are eliminated, only the inputs remain) gives `minimise 1/2 U^T H_qp U + x_0^T F_qp^T U` with constant `H_qp = 2 (Gamma^T Qbar Gamma + Rbar)` and `F_qp = 2 Gamma^T Qbar Phi`. The terminal weight `S` stands in for the cost of every step after the horizon. Only bounds appear, so the problem is always feasible. With no bound active, the first move equals the discrete LQR input `-K_f x_0` (dynamic programming with the Riccati terminal cost), which a test checks. The implementation first computes the unconstrained solution `-H_qp^-1 F_qp x_0`; if it is inside the bounds it is the answer, otherwise `quadprog` solves the bounded problem, warm-started from the previous solution shifted by one step. If `quadprog` returns no solution, the unconstrained plan clipped to the bounds is used and the step is counted as a solver failure. The bounds use the feedforward thrusts of the next `N` steps, so the MPC sees 0.2 s of the path ahead; the PID and LQR use only the current step.

## 1.10 Cascaded PID by pole placement

Position loop on the double integrator `p'' = a_cmd`, with `a_cmd = a_ref + k_P e_p + k_D e_v + k_I int e_p` (errors reference minus actual; `D.kp`, `D.kd`, `D.ki` in the code). Placing the closed-loop poles at the roots of `(s^2 + 2 zeta_p omega_p s + omega_p^2)(s + omega_i)`:

```
k_D = 2 zeta_p omega_p + omega_i,   k_P = omega_p^2 + 2 zeta_p omega_p omega_i,   k_I = omega_p^2 omega_i
```

The thrust vector `m (a_cmd + g e3) + k_d (v_ref,x, v_ref,y, 0)` (with `k_d` the rotor drag of 1.4) gives the collective thrust (projected on the current body z axis) and the desired attitude `R_d` (yaw zero, built as in 1.6). Attitude: a P loop on the attitude error gives a rate command, a P loop on the rate error gives torque:

```
w_cmd = -k_att e_R + R^T R_d w_ref,       tau = J k_rate (w_cmd - w) + tau_ff
```

with `e_R` the geometric attitude error `1/2 vee(R_d^T R - R^T R_d)` and `tau_ff` the shared feedforward of 1.6 (which already holds the gyroscopic term at the reference rates). The rate loop runs at the 100 Hz control rate, slower than the rate loop of a real flight controller. For one axis at small angles this is `J theta'' + J k_rate theta' + J k_rate k_att theta = ...`, so `k_rate = 2 zeta_a omega_a` and `k_att = omega_a / (2 zeta_a)` put the poles at natural frequency `omega_a` and damping `zeta_a` (yaw likewise with `omega_y`, `zeta_y`). These formulas place each loop's poles on that loop's own model. The closed-loop poles of the whole cascade on the 15-state hover model (with the PID law linearised by central differences) are listed next to the LQR's in `reports/design/closed_loop_poles.csv`.

## 1.11 Shared rules and metrics

All three controllers get the same reference and feedforward, run at the same rate with the same full-state measurement, share one allocation and one clipping rule, and freeze their position integral while any motor command is within `1e-3 f_max` of a bound or beyond it (conditional integration). The one difference in information is the MPC's 0.2 s preview of the feedforward in its bounds (1.9). Metrics:

- tracking RMSE: `sqrt(mean |p - p_ref|^2)` after the start ramp;
- worst deviation in the gust: `max |p - p_ref|` from the gust's start to 3 s after its end;
- share of time at a motor limit: control steps after the start ramp where at least one motor command is within `1e-3 f_max` of a bound or beyond it (an MPC that plans along a bound counts too);
- share of time clipped: control steps after the start ramp where a command outside `[0, f_max]` had to be cut, which is zero for the MPC whenever its problem was solved;
- solver failures: control steps where `quadprog` returned no solution;
- compute per step: wall time of the controller call only, median and 99th percentile.

A flight whose position error passes 20 m, or whose state stops being finite, is stopped and counted as having left the path. It is left out of every mean, and its seed is dropped from any paired comparison it is part of, so `pairs.csv` reports how many seeds each comparison used.
