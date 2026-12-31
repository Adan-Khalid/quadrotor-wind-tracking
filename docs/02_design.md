# 2. Design calculations

Every number in this step comes from `design/design_calculations.m`, which reads the four files in `config/` and writes `reports/design/design_table.csv` (block, quantity, value, unit, formula, meaning). `run_all` runs it first. This page explains what each group of rows is for; the values themselves are in the CSV.

## 2.1 Vehicle

- Mass and inertia: the frame values plus four rotor point masses (parallel axis), then the payload as a point mass at the centre.
- Thrust per motor: `f_max = k_f ω_max²`. Hover share: `m g / (4 f_max)`.
- Allocation matrix `Lambda` (theory 1.3): its rank must be 4 and its condition number says how unevenly a torque request loads the motors.

## 2.2 Payload choice (DECISIONS D3)

For each payload in `config/vehicle.json`, the script computes the peak collective thrust the calm figure of eight needs (`m |a + g e_z| + k_d |v_xy|` at the worst point) as a share of `4 f_max`. The headline payload is the heaviest one with that share below 0.9, so the calm flight leaves at least 10 % for the controllers. The idea was that the gust would then push the motors to their limits; the runs showed that on the normal path it does not, which is why the fast laps were added (DECISIONS D15).

## 2.3 Trajectory

Peak speed, acceleration and tilt of the figure of eight follow from the half lengths, the period and the start ramp (theory 1.6). The tilt sets how far the linear hover model is stretched.

## 2.4 Wind

- Dryden scale lengths and intensities at the flight altitude for the chosen turbulence level (theory 1.5).
- Filter time constants `L / V`, which must be much longer than the 1 ms integration step.
- Headline gust: the drag force it adds (`k_d` times the gust speed), the steady tilt needed to hold against it and the thrust share at the peak.

## 2.5 Controllers

- PID: the position gains from the pole placement `(s² + 2ζωs + ω²)(s + ω_i)` and the attitude and rate gains (theory 1.10).
- LQR: the altitude and yaw gains in closed form for the double integrator with Bryson weights; the test `TestRiccati` checks the Riccati solver against the same numbers.
- MPC: horizon in steps and seconds, number of decision variables and bounds, the memory of the condensed Hessian and the multiply-adds of the unconstrained plan.
- Closed-loop poles: `design/closed_loop_poles.m` closes the PID and the LQR around the 15-state hover model at the control rate and writes every pole (natural frequency and damping) to `reports/design/closed_loop_poles.csv`, drawn in `closed_loop_poles.png`. This is how the two rule-based designs' bandwidths can be compared; motor lag and the hold delay are not in that model.

## 2.6 Simulation budget

Control steps per flight and the number of flights in the gust sweep. The measured time of each step of a run is in `reports/logs/progress_<mode>.csv`.
