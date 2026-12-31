# Learning notes

One section per core module: what it does, the maths in short (the full equations are in [01_theory.md](01_theory.md)), why I built it this way, what I decided against, and three questions with short answers.

## 1. Rigid-body dynamics and motors (`+vehicle`, `+sim`)

**What it does.** Moves the simulated x500 forward in time: position, velocity, attitude, body rates and the four rotor speeds, 17 numbers in all.

**Maths.** Newton-Euler in the world frame for translation (`v' = R f_b / m - g e3`) and in the body frame for rotation (`w' = J^-1 (tau - w x J w)`), quaternion kinematics `q' = 1/2 q (x) (0, w)`, thrust `f_k = k_f Omega_k^2`, yaw torque `k_m f_k` with the rotor's sense of turning, rotor drag proportional to rotor speed and the in-plane air-relative velocity, and a first-order lag on each rotor speed (12.5 ms speeding up, 25 ms slowing down). Fixed-step RK4 at 1 kHz, ten steps per control step, with the motor command held between control steps.

**Design choice.** A quaternion for attitude, renormalised after every RK4 step; the rotors' masses added to the inertia as point masses; parameters copied from PX4's x500 model files, so the vehicle is a real reference design and not numbers I picked.

**Alternatives I rejected.**
- Euler angles as states: singular at 90 degrees of pitch, and the equations are longer. I use them only in the linear design model, where angles stay small.
- `ode45`: its variable step does not line up with a 100 Hz zero-order-hold controller, and run times would vary with the flight. Fixed-step RK4 at ten times the control rate is accurate enough here and every flight costs the same.
- Leaving out the motor lag: the controller would then get thrust changes instantly, which makes every controller look better than it can be, most of all when the thrust has to drop quickly.

### Questions and short answers

1. **Why renormalise the quaternion?** RK4 does not keep the quaternion at unit length, and a quaternion of the wrong length gives a rotation matrix that also scales. Dividing by its norm after each step keeps it a pure rotation.
2. **Why is slowing a rotor slower than speeding it up?** The motor drives the propeller up, but without active braking only aerodynamic drag slows it down. PX4's model has a down time constant twice as long as the up one, and I kept that.
3. **How do you know the dynamics are right?** Tests with known answers: hover is an equilibrium, a torque-free spinning body keeps its kinetic energy and angular momentum, the allocation gives the expected thrust and torques, and the motor follows its first-order step response.

## 2. Linearisation about hover (`+vehicle/hover_model.m`)

**What it does.** Gives the linear model the LQR and the MPC are designed on: 12 states (position, velocity, Euler angles, body rates) plus 3 position integrals, and inputs of collective thrust and three torques, or the four motor thrusts.

**Maths.** At hover, a small tilt turns the thrust `m g` sideways, so `v' = g (theta, -phi, 0)` plus the linearised rotor drag `-(k_d / m)(v_x, v_y, 0)` with `k_d = 4 Omega_h c_d`, and `w' = J^-1 (tau + M_v v)` with the drag moment `M_v`. Discrete time with a zero-order hold: `[A_d B_d; 0 I] = expm([A B; 0 0] T_s)`.

**Design choice.** One hover model for both model-based controllers, derived by hand and checked against a numerical Jacobian of the full nonlinear model. Integral states so that steady wind, drag and model error leave no steady offset.

**Alternatives I rejected.**
- Relinearising along the path (a time-varying model): more accurate in fast laps, but the Riccati solution and the MPC matrices would change every step, which costs compute and makes the LQR and MPC harder to compare. It is listed as a next step.
- Forward-Euler discretisation: simple but wrong at 100 Hz for the fast attitude modes. The matrix exponential is exact for inputs held between samples.

### Questions and short answers

1. **Why does pitch show up in the x acceleration?** Thrust is about `m g` near hover; tilting it by a small angle `theta` gives a horizontal part of about `m g theta`, so `x'' = g theta`.
2. **What are the integral states for?** A steady disturbance (mean wind, drag, wrong mass) otherwise leaves a steady position error. Integrating the position error removes it. The integral is frozen while a motor is at a limit, so it does not wind up.
3. **When is the hover model wrong?** When the vehicle tilts far or flies fast, the drag and the thrust direction change more than the linear model assumes. That is the stress case: the LQR and the MPC use one model linearised at hover, and the fast laps tilt the vehicle far from hover, so part of any difference between controllers there can come from linearisation error. `experiments/e3_stress.m` writes the peak tilt of the still-air reference on each stress lap to `reports/stress/periods.csv` (column `peak_tilt_deg`), so the distance from hover is on record next to the results. The mass-error experiment (E6) tests something else: a wrong mass in the design, and so a wrong hover thrust and feedforward. It does not measure linearisation error.

## 3. Cascaded PID (`+ctrl/design_pid.m`, `pid_step.m`)

**What it does.** The structure most flight software uses: a position loop gives a wanted acceleration, that becomes a thrust vector (thrust size and wanted attitude), an attitude loop gives wanted body rates, and a rate loop gives torques.

**Maths.** Position: `a_cmd = a_ref + k_P e_p + k_D e_v + k_I int e_p` (capital subscripts, so the derivative gain is not confused with the drag coefficient `k_d`). Placing the closed-loop poles at the roots of `(s^2 + 2 zeta_p omega_p s + omega_p^2)(s + omega_i)` gives `k_D = 2 zeta_p omega_p + omega_i`, `k_P = omega_p^2 + 2 zeta_p omega_p omega_i`, `k_I = omega_p^2 omega_i`. Attitude: `w_cmd = -k_att e_R + R^T R_d w_ref` with the geometric attitude error `e_R = 1/2 vee(R_d^T R - R^T R_d)` (the reference rates are rotated from the desired frame into the current body frame), torque `tau = J k_rate (w_cmd - w) + tau_ff`, with `k_rate = 2 zeta_a omega_a` and `k_att = omega_a / (2 zeta_a)`. The torque feedforward `tau_ff = J w_ref' + w_ref x J w_ref` comes from `src/+quadwind/+traj/reference.m` and is the same for all three controllers. The PID law adds no second gyroscopic term `w x J w` with the measured rates (`src/+quadwind/+ctrl/pid_step.m`): the gyroscopic torque of the reference motion is already in `tau_ff`, and a second term would give the PID a torque the LQR and the MPC do not get. Leaving it out keeps the three controllers on exactly the same feedforward.

**Design choice.** Gains from pole placement, so every gain follows from a stated bandwidth and damping (`config/control.json`: position 2 rad/s, damping 0.9, integral pole at a quarter of that; attitude 12 rad/s, damping 0.8; yaw 4 rad/s) and not from hand tuning. The attitude loop is six times faster than the position loop. One limitation of the comparison: the rate loop runs at the shared 100 Hz control rate, while real flight stacks run their rate loop at 250 Hz or more, so the PID here is flown without the faster inner loop it would normally have.

**Alternatives I rejected.**
- Copying PX4's exact loop structure and default gains: those are tuned on real airframes with sensor delays and filters this simulation does not have, and would not be a fair base here.
- Incremental nonlinear dynamic inversion (INDI): strong in gusts, but it needs measured angular accelerations and is a different study.

### Questions and short answers

1. **Why must the inner loop be faster?** The position loop assumes the attitude follows its command almost at once. Six times faster is only just enough here. The lateral position pair was placed at 2 rad/s (damping 0.9) and the attitude pair at 12 rad/s (damping 0.8), each on its own loop; closed together on the hover model they become real poles at 1.45 and 11.1 rad/s and an oscillating pair at 6.1 rad/s with damping 0.60 (`reports/design/closed_loop_poles.csv`).
2. **What does the PID do when a motor saturates?** Nothing special: the clipped motor no longer delivers the torque the loop asked for, and the PID does not know. Its integral is frozen so it does not wind up, and the desaturation experiment tests whether a smarter allocation helps.
3. **Where does the feedforward enter?** The reference acceleration in the position loop, the reference body rates in the attitude loop and the reference torque in the rate loop. All three controllers get the same feedforward, so the feedback is what is compared.

## 4. LQR and the Riccati solvers (`+ctrl/dare.m`, `care.m`, `design_lqr.m`)

**What it does.** One gain matrix from all 15 states to the four motor thrusts, the best linear feedback for a quadratic cost on the hover model.

**Maths.** Discrete LQR: `K = (R + B^T S B)^-1 B^T S A` with `S` the solution of the discrete algebraic Riccati equation. I solve it with the structured doubling algorithm (`A_{k+1} = A_k (I + G_k H_k)^-1 A_k`, and so on, with `H_k` converging to `S`), and the continuous equation from the stable invariant subspace of the Hamiltonian matrix (ordered real Schur form). Weights by Bryson's rule: `Q = diag(1 / x_max^2)`, `R = diag(1 / u_max^2)`. A design on `du = (dT, tau)` with weight `R` equals one on the motor thrusts `df = Lambda^-1 du` with weight `Lambda^T R Lambda`, so `K_f = Lambda^-1 K` (`Lambda` is the allocation matrix of theory 1.3).

**Design choice.** My own solvers instead of a toolbox call, each checked by a test: the discrete solution satisfies its equation, the discrete gain tends to the continuous one as the sample time shrinks, and the altitude and yaw gains match the closed form of a damped double integrator, including the vertical-channel case of Astrom and Murray's Example 7.9.

**Alternatives I rejected.**
- Iterating the Riccati difference equation until it stops changing: it converges only linearly, and slowly for the slow modes of this model.
- Newton-Kleinman iteration: fast, but it needs a stabilising gain to start from.
- A toolbox solver: not in my set of toolboxes, and it would hide the part I wanted to understand.

### Questions and short answers

1. **Why does the doubling algorithm converge so fast?** Each step doubles the horizon: after `k` steps it has the Riccati recursion's result after `2^k` steps, so the error falls quadratically.
2. **What does Bryson's rule say?** Scale each state and input so that its largest acceptable value costs 1. It is a starting point; the tuning experiment gives every controller the same budget to improve on it.
3. **Why design on motor thrusts at all?** The MPC's limits are on motor thrusts, so it needs the model and the weights in those inputs. Writing the LQR the same way makes the two directly comparable.

## 5. MPC with motor limits (`+ctrl/design_mpc.m`, `mpc_step.m`)

**What it does.** Plans the next 20 control steps (0.2 s) of motor thrusts so that every planned thrust stays between zero and its limit, and applies the first step.

**Maths.** Same model and weights as the LQR, terminal weight `S` from the discrete Riccati equation, bounds `-f_ff,k <= df_k <= f_max - f_ff,k` along the horizon. Stacking the predictions gives a quadratic program in the 80 planned thrusts: `minimise 1/2 U^T H U + x_0^T F^T U` with `H` and `F` fixed. Each step first computes the unconstrained answer `-H^-1 F x_0`; only if it breaks a bound does `quadprog` (active set, warm-started from the previous plan shifted by one step) solve the bounded problem.

**Design choice.** With the Riccati terminal cost, the unconstrained first move is exactly the LQR's `-K_f x_0`, so with no limit active the MPC and the LQR fly identically, and any difference between them comes from the limits. A test checks this to rounding error.

**Alternatives I rejected.**
- The sparse formulation (states as decision variables too): better for long horizons, but at 20 steps the condensed problem has only 80 variables and a fixed `H`.
- Explicit MPC: the number of regions for 15 states and 80 inputs makes the lookup table impractical.
- Nonlinear MPC: closer to the true dynamics, far more compute per step, and no longer comparable with the LQR.

### Questions and short answers

1. **Why does the MPC equal the LQR when no bound is active?** With the Riccati solution as terminal cost, the cost of the remaining infinite horizon is exactly accounted for, so the best first move is the LQR's.
2. **Why compute the unconstrained answer first?** Most steps need no limit, and then the answer is one matrix-vector product. The compute experiment reports times with and without `quadprog` separately.
3. **Where does its advantage come from?** It sees the limits over the next 0.2 s, including where the path itself will need the most thrust, and redistributes the motor thrusts so the roll and pitch torques it needs are actually delivered, instead of having one motor clipped. The LQR with prioritised desaturation has no look-ahead and comes out level with it, so the gain seen here comes from delivering those torques, not from looking ahead.

## 6. Wind model (`+wind`)

**What it does.** The air velocity at the vehicle: a mean wind, Dryden turbulence and a 1-cosine gust.

**Maths.** Gust: `V = (V_m / 2)(1 - cos(pi (t - t0) / t_r))` while rising, `V_m` while holding, mirrored while falling. Turbulence: MIL-F-8785C Dryden shaping filters for the three axes, with length scales and intensities for low altitude (10 m here, light level), put in state space, discretised exactly with Van Loan's method and started from their stationary covariance. The frozen-turbulence speed is the mean wind speed, with a floor of 1 m/s.

**One-sided spectra.** The MIL-F-8785C spectra `Phi(omega)` are one-sided: defined per rad/s for `omega >= 0` only, with `int_0^inf Phi d omega = sigma^2`. Driving a filter `H` with white noise of intensity `pi` makes `|H(j omega)|^2` equal that one-sided spectrum, because the two-sided output spectrum `pi |H|^2`, integrated over all frequencies and divided by `2 pi`, gives `int_0^inf |H|^2 d omega = sigma^2`.

**Time scales in this flight.** The frozen-turbulence speed `V` is the mean wind (3 m/s, floor 1 m/s, `config/wind.json`), not the vehicle's airspeed, which changes along the path and would make the wind depend on the vehicle. At 10 m, `dryden_params.m` gives `L_u = L_v` of about 67 m, so `L_u / V` is about 22 s, close to the 23 s flight (3 s ramp plus two 10 s laps). The `u` and `v` turbulence therefore change little within one flight and act mostly as a slow offset that differs from seed to seed. The vertical scale is `L_w = h = 10 m`, so `L_w / V` is about 3.3 s. The sharp event in each flight is the 1-cosine gust.

**Checks** (`tests/TestWind.m`). Besides the stationary variance and the spread of generated vertical turbulence, two tests check the spectrum itself. `drydenFiltersFollowTheMilSpectra` checks that `|H(j omega)|^2` of each shaping filter equals the one-sided MIL-F-8785C spectrum per rad/s at nine frequencies from 0.01 to 100 times `V / L`, to a relative tolerance of 1e-9 (this holds because the driving noise has intensity `pi`). `generatedTurbulenceHasTheMilSpectrum` generates 300 segments of 120 s of vertical turbulence, averages their periodograms, scaled to a one-sided spectrum per rad/s, and checks the mean in three frequency bands around `V / L_w` (0.3 to 1, 1 to 3 and 3 to 10 times it) against the formula, within 20 %.

**Design choice.** A deterministic gust so every controller meets the same gust, plus seeded random turbulence so results come with confidence intervals over seeds.

**Alternatives I rejected.**
- The von Karman spectrum: closer to measured turbulence, but not rational, so it needs approximate filters. Dryden filters are exact in state space and easy to test.
- A sum of sinusoids: simple, but its statistics depend on the chosen frequencies.

### Questions and short answers

1. **Why test the variance?** Factors of 2 and pi in the noise density are easy to get wrong. The test checks that each filter's stationary variance equals `sigma^2`, and that generated vertical turbulence has the right spread. The two spectrum tests then check the shape over frequency, which a variance alone cannot show.
2. **What is the frozen-turbulence speed?** The turbulence is a pattern in space that moves past the vehicle; the speed converts the spatial pattern into a time signal. With little mean wind it would make the turbulence unrealistically slow, hence the floor.
3. **Why does the same seed give the same wind for every controller?** The wind does not depend on what the vehicle does, so all three fly through identical air, and their differences can be paired seed by seed.

## 7. Allocation and prioritised desaturation (`+ctrl/desaturate.m`)

**What it does.** Turns a wanted thrust and torques into four motor thrusts that fit between zero and the limit, giving up the least important part first.

**Maths.** Split the command into collective thrust, roll and pitch torque, and yaw torque parts (each through `Lambda^-1`). Scale roll and pitch down only if their spread alone exceeds the limit, shift the collective thrust to fit, then keep the largest share of the yaw torque that still fits.

**Design choice.** Used only in the ablation, for PID and LQR, so the main comparison keeps one shared clipping rule.

**Alternatives I rejected.**
- Per-motor clipping alone (the baseline here, shared by all three controllers in the main comparison): simple, but cutting one motor changes the collective thrust and all three torques at once, in a mix nobody chose. It stays the baseline so the ablation has something to compare against.
- Scaling all torques down together: keeps the direction of the torque vector, but a yaw demand that does not fit would then also cost roll and pitch torque, which matter more.
- A QP-based allocation (the motor thrusts closest to the wanted thrust and torques, within the bounds): the most general, but it puts a solver inside PID and LQR, which blurs the line between them and the MPC and adds compute to every step. The fixed priority order needs no solver and can be checked by hand.

### Questions and short answers

1. **Why yaw last?** The yaw torque a controller can command comes from the rotors' reaction torques: each rotor gives `k_m f_k`, with a sign set by its spin direction (`k_m` is the moment constant, 0.016 m in `config/vehicle.json`). Roll and pitch torque come from thrust on a lever arm of 0.174 m, so yaw torque is the weak one. Losing some of it costs little, while losing roll or pitch torque throws the vehicle off its path.
2. **What does the ablation ask?** Whether a better allocator alone gives PID and LQR most of what the MPC gains from knowing the limits.
3. **Why not use it everywhere?** Then the comparison would mix two changes. The ablation isolates it.

## 8. Statistics (`+metrics/paired_ci.m`)

**What it does.** For two controllers flown on the same seeds, the mean of the per-seed differences and its 95 % percentile bootstrap interval (10,000 resamples, fixed stream).

**Alternatives I rejected.**
- An unpaired comparison of means: it ignores that both controllers flew the same air on each seed, so the seed-to-seed spread stays in the comparison and can hide a real difference.
- A normal-approximation interval (mean plus or minus 1.96 standard errors): with 30 seeds and skewed differences, the mean is not guaranteed to be close to normally distributed.
- A Wilcoxon signed-rank test: paired and free of the normal assumption, but it gives a p-value for a shift, not an interval in metres for the mean difference, which is what the tables report.

The paired percentile bootstrap over seeds suits this setup. The same seed gives the same wind to every controller, so pairing cancels the part of the spread that the seed causes in both flights. With only 30 seeds it does not lean on normality. It gives an interval in the metric's own units, not only a p-value. It is not exact either: with few seeds the percentile interval tends to be slightly too narrow, and the number of seeds behind each interval is written next to it (`pairs.csv`, column `seeds`).

### Questions and short answers

1. **Why paired?** The same seed gives the same air to both controllers, so most of the seed-to-seed spread cancels in the difference.
2. **Why bootstrap?** It does not assume the differences are normally distributed, and worst-case deviations often are not.
3. **Why separate tuning and scoring seeds?** Seeds 1 to 10 are for tuning and quick checks, seeds 201 to 230 for scoring (`config/wind.json`: `test_first` 201, `test_count` 30), so no design choice has seen the numbers it is judged on. An earlier scoring block, 101 to 130, was dropped before the full run, because the first two smoke runs had flown seeds 101 and 102, and the seed 101 fast-lap flight had been looked at while choosing the stress-case share. Every quick run since then uses tuning seeds only, so seeds 201 to 230 are flown for the first time in the full run. The README pictures use seed 201, the first scoring seed.

## 9. Trajectory and feedforward (`+traj/figure8.m`, `reference.m`, `+vehicle/tilt_rot.m`)

**What it does.** Gives every controller the path to fly and the inputs that would fly it in still air: position, velocity and acceleration, the attitude and body rates along the way, and the feedforward thrust, torques and motor thrusts.

**Maths.**
- Path: `p(t) = (A_x sin s, A_y sin 2s, z0)` with `A_x = 3 m`, `A_y = 1.5 m`, `z0 = 10 m` (`config/trajectory.json`). After the start ramp the path parameter grows at `omega = 2 pi / T`, with lap period `T = 10 s` and two laps. During the ramp (`T_r = 3 s`) it speeds up from rest: `s' = omega sigma(t / T_r)` with `sigma(tau) = 35 tau^4 - 84 tau^5 + 70 tau^6 - 20 tau^7`, whose first three derivatives are zero at both ends. Velocity, acceleration, jerk and snap follow analytically by the chain rule, up to `p'''' = f'''' s'^4 + 6 f''' s'^2 s'' + 3 f'' s''^2 + 4 f'' s' s''' + f' s''''`.
- Thrust vector in still air: `t = m (a + g e3) + k_d v_h` with `v_h = (v_x, v_y, 0)`. The thrust holds the weight, gives the acceleration and cancels the rotor drag `-k_d v_h` on the horizontal velocity. It uses the hover drag constant and the world horizontal velocity, so the drag part is exact only near hover; feedback takes up the rest. Then `T_ff = |t|` and `z_B = t / |t|`.
- Attitude with zero yaw: `R = Ry(pitch) Rx(roll)` has `R e3 = (sin(pitch) cos(roll), -sin(roll), cos(pitch) cos(roll))`, so `roll = -asin(z_B,y)` and `pitch = atan2(z_B,x, z_B,z)`, and the Z-Y-X yaw angle is exactly zero.
- Body rates: differentiate those two formulas using `z_B' = (t' - (z_B . t') z_B) / |t|` and `t' = m j + k_d a_h`, then turn Euler rates into body rates with zero yaw rate: `w = [roll'; cos(roll) pitch'; -sin(roll) pitch']`.
- Torque and motor feedforward: `tau_ff = J w' + w x J w`, with `w'` from a central difference of the analytic body rates at `t +/- 1e-4 s`. With `u_ff = [T_ff; tau_ff]`, the motor feedforward is `f_ff = Lambda^-1 u_ff`.

**Design choice.** Every controller gets the same reference and the same feedforward, so the comparison is of feedback only. The path is a closed formula, so every derivative is exact and nothing is differentiated from samples. `w'` is the one exception to writing derivatives out by hand: the analytic expression would run through the snap and be long, so the code differentiates the analytic rates numerically. They are evaluated from the closed-form path at `t +/- 1e-4 s`, not read from samples, so the difference has only small truncation and rounding errors (the at-rest test allows for a residue near 1e-9 N per motor). Checks in `tests/TestTrajectory.m`: the path starts at rest, each analytic derivative matches a finite difference of the one below it, the feedforward at rest is hover, and the feedforward alone, flown open loop, keeps the vehicle within 0.1 m of the path for 0.3 s.

**Alternatives I rejected.**
- No feedforward: feedback acts only after an error has built up, so on a 10 s lap every controller would trail the path all the time, and the scores would measure that lag more than the response to the wind.
- Numerical differentiation of a sampled path: each difference amplifies sampling and rounding error, and four of them in a row, to reach snap, leave a noisy torque feedforward.
- A minimum-snap polynomial path: the right tool for a path through waypoints, but it needs piecewise polynomials and an optimisation for their coefficients, more machinery than one fixed closed curve needs. The figure of eight already has exact derivatives.

### Questions and short answers

1. **Why must the ramp polynomial have zero first, second and third derivatives at both ends?** Then `s'` to `s''''` start at zero and join the constant-rate part without a jump. The vehicle starts at rest with zero acceleration, jerk and snap, the feedforward starts at hover with zero body rates and torques, and the torque feedforward has no step at the end of the ramp.
2. **Why is the reference yaw rate not zero when yaw is held at zero?** Body rates are not Euler-angle rates. In the Z-Y-X sequence the pitch axis, seen from a rolled body, points along `(0, cos(roll), -sin(roll))`, so a pitch rate needs the body z rate `-sin(roll) pitch'` to keep the heading.
3. **Why add `k_d v_h` to the thrust vector?** In still air the rotor drag pulls back against the horizontal velocity with force `-k_d v_h`. Without the term the feedforward would fly a vehicle with no drag, and every controller would have to make up the difference with feedback, more so on the fast stress laps.

## 10. Metrics and what they measure (`+metrics/score.m`, `+sim/fly.m`, `experiments/flight_setup.m`)

**What it does.** Turns one flight log into the numbers in the results tables, and decides which flights count.

**Definitions.**
- Tracking RMSE: `sqrt(mean |p - p_ref|^2)` of the 3D position error over the control steps from the end of the start ramp (3 s) to the end of the flight.
- Worst deviation in the gust: the largest 3D position error from the gust's start to its end plus 3 s. With `config/wind.json` (start 12 s, rise 1 s, hold 3 s, fall 1 s) that is 12 s to 20 s.
- Time at a motor limit: share of scored control steps in which any motor command, before limiting, is within 0.1 % of `f_max` of 0 or of `f_max`, or beyond. An MPC that plans a motor along a limit counts too.
- Clipped share: share of scored control steps in which a command outside `[0, f_max]` had to be cut (by more than the same 0.1 % tolerance). It is zero for the MPC whenever its QP was solved, because the plan already respects the bounds. Read together, the two shares separate "used the full range on purpose" (at a limit, not clipped) from "asked for more than exists" (clipped).
- quadprog failures: steps where `quadprog` ran and returned no solution (exit flag not positive), so the MPC used its unconstrained plan, clipped to the bounds.
- Compute per control step: wall time of the controller call only (`tic` and `toc` around it in `fly.m`), median and 99th percentile over the flight, with MATLAB held to one computation thread (`maxNumCompThreads(1)` in `run_all.m`). The runs are on MATLAB Online, so these times are used as ratios between controllers, not as flight-controller timings.
- Divergence: a flight stops when the position error passes 20 m or the state stops being finite. It is counted (`diverged`), left out of the means, and its seed is dropped from every paired comparison that includes that flight (`experiments/paired_table.m`), so the number of seeds behind an interval can be below the number flown.

**Design choice.** Errors in metres, so they can be read directly, and a fixed gust window, so all three controllers are scored on the same event. The largest error after the ramp (`maxError`) and the peak motor command as a share of `f_max` (`peakShare`) are logged as secondary columns.

**Alternatives I rejected.**
- ITAE or other time-weighted integrals of the error: common in control textbooks, but their units (m s^2 for ITAE) are hard to read, and the weight depends on where the clock starts.
- The whole-flight maximum error as the headline: on the fast laps it can come from a hard corner of the path far from the gust, so it would not say what caused it. The gust window ties the number to the gust.
- Means over seeds without pairing: the spread between seeds would hide differences between controllers that flew the same air (section 8).

### Questions and short answers

1. **Why keep both time at a limit and the clipped share?** One alone cannot tell an MPC that plans along a limit from a PID that asks for thrust a motor cannot give. The MPC can spend a long time at a limit with no clipping; a high clipped share means the vehicle got commands that differ from what the controller asked for.
2. **Why the 99th percentile of compute time, not the mean or the maximum?** A real-time loop has to finish every step before the next one, so the slow tail matters more than the mean. The single maximum can be set by one pause of the operating system or of MATLAB, which says nothing about the controller.
3. **Why drop a diverged seed from the pair instead of scoring it?** A stopped flight has no error for the rest of the path, so any number put in its place would be made up. Dropping only that seed keeps the remaining pairs on identical air, and the divergence count is reported, so a controller that leaves the path more often is not hidden.

## 11. PX4's model files for the pictures (`+report/sdf_model.m`, `read_collada.m`, `sdf_pose.m`)

**What it does.** Reads PX4's x500 simulator model, the SDFormat file that places every part and the COLLADA and STL meshes it names, into triangle meshes in the body frame, so the animation and the social preview show the vehicle the parameters come from. Nothing here feeds a number in the results.

**Maths.**
- SDF pose `x y z roll pitch yaw`: `T = [Rz(yaw) Ry(pitch) Rx(roll), t; 0 0 0 1]`, a fixed-axis turn about x, then y, then z. A mesh vertex `x` of a visual lands in the model frame at `T_link T_visual diag(s) x`, with `s` the visual's scale.
- COLLADA: a node's transform is the product of its `matrix`, `translate`, `rotate` and `scale` elements in the order written, and nested nodes multiply from the outside in: `M = A T_1 T_2 ... T_n`. `A` converts the file's unit (the `meter` attribute) and its up axis (Y up to z up: `(x, y, z) -> (x, -z, y)`). A `matrix` element lists its 16 numbers row by row, so `reshape(v, 4, 4)'`.
- Triangles: the `p` list holds one index per input for each corner. With stride `n = max offset + 1`, the position index of corner `c` is `p(n c + o_VERTEX)`.
- On screen: the body is placed with `p + k R x` (`pose_matrix`, `k` the drawing scale); a propeller turns about its hub `h` with `[Rz(a), h - Rz(a) h; 0 0 0 1]` (`spin_matrix`).

**Design choice.** Use the files PX4 publishes, pinned to the same commit as the vehicle parameters, and check each one's size and hash when the run downloads it (`fetch_resource.m`). The readers cover only what these files use (triangles, colours, one texture) and are tested on small files written by the tests (`tests/TestReport.m`). Parts are drawn with flat lighting, because the meshes share vertices across sharp edges and smooth shading would blur them, and `reducepatch` keeps about 8 % of the triangles for the 115 animation frames.

**Alternatives I rejected.**
- A frame built from cylinders and plates (the first version): only the rotor positions were real, and it looked made up.
- Converting the meshes once outside MATLAB and committing the result: one more tool in the chain, and third-party files in the repository.
- A toolbox importer: base MATLAB reads STL (`stlread`) but not COLLADA, and a short reader for the subset these files use was simpler than adding a toolbox.

### Questions and short answers

1. **Why the transpose after `reshape` for a COLLADA matrix?** MATLAB fills a matrix column by column, but COLLADA lists it row by row, so `reshape(v, 4, 4)` gives the transpose. The test puts a translation in the last column of a nested node's matrix; it lands in the right place only with the transpose.
2. **In what order do roll, pitch and yaw act in an SDF pose, and how does the test check it?** Roll first, then pitch, then yaw, all about fixed axes: `R = Rz Ry Rx`. The test rolls by 90 degrees and yaws by 90 degrees: the y axis must end on z (roll takes y to z, yaw leaves z alone); in the other order it would end on -x.
3. **Why check a hash for every downloaded file?** If a model or photo changed upstream, the pictures would change with no change in this repository. With the size and hash recorded, the run stops instead, and the record says exactly which file was used.
