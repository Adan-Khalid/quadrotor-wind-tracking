# 6. Results

All numbers below come from the full run (`run_all('full')`), with the files named in each section. Results over several seeds use the 30 scoring seeds (201 to 230); still air and the compute timing are one flight each, and the tuning search used seeds 1 to 10. Intervals are 95 % paired bootstrap intervals over seeds. A flight that leaves the path would be counted (`diverged` in each `summary.csv`) and left out of the means; no scoring flight did, but some candidates of the PID's tuning search did (6.8). The run's own check is in `reports/run_check.txt`.

## 6.1 Design and wind

![Thrust margin per payload](../reports/design/thrust_margin.png)

*Thrust share of the busiest motor, hovering and at the still-air peak of the normal path, for each payload. The payload was chosen by a rule on the collective thrust (peak below 0.9 of all four motors together, [02_design.md](02_design.md) 2.2).* Table: `reports/design/design_table.csv`.

![Wind over one flight](../reports/wind/gust_and_turbulence.png)

*The 9 m/s gust on the mean wind, with three turbulence seeds.*

![Closed-loop poles](../reports/design/closed_loop_poles.png)

*Closed-loop poles of the PID and LQR designs on the hover model.* Table: `reports/design/closed_loop_poles.csv`. PID: slowest pole 0.50 rad/s, fastest 11.1 rad/s, lowest damping 0.60. LQR: slowest 0.40 rad/s, fastest 15.1 rad/s, lowest damping 0.74. The two rule-based designs do not have the same bandwidth, which is one reason E7 gives both the same tuning budget.

## 6.2 Still air

`reports/calm/summary.csv`: RMSE 0.0171 m (PID), 0.0085 m (LQR) and 0.0085 m (MPC); largest error 0.023 m, 0.012 m and 0.012 m. No motor command reached a limit (largest 0.77 of the limit), and the MPC's RMSE equals the LQR's to 8.2e-17 m (`reports/run_check.txt`), as it must with no bound active.

## 6.3 Gust strength, normal path

![Scores against gust strength](../reports/gust_sweep/metrics_vs_gust.png)

![Paired differences against gust strength](../reports/gust_sweep/paired_differences.png)

`reports/gust_sweep/summary.csv`, `pairs.csv`: the worst deviation grows with gust strength, from 0.030 m to 0.186 m for the LQR and from 0.050 m to 0.267 m for the PID between 0 and 12 m/s. No motor reaches its limit at any strength (largest command 0.82 of the limit, at 12 m/s), so the MPC flies exactly like the LQR: every paired difference is below 1e-15 m. The LQR beats the PID at every strength, for example by 0.065 m in worst deviation at 9 m/s (95 % interval 0.064 to 0.067 m).

## 6.4 Faster laps (stress case)

![Scores against the motor demand of the path](../reports/stress/metrics_vs_share.png)

![Paired differences against the motor demand of the path](../reports/stress/paired_differences.png)

`reports/stress/summary.csv`, `periods.csv` (lap period and peak tilt per share), `pairs.csv`:

| Share of the limit the path needs | 0.85 | 0.90 | 0.95 | 1.00 |
| --- | --- | --- | --- | --- |
| Lap period (s) | 7.08 | 6.38 | 5.89 | 5.51 |
| Peak tilt of the reference (deg) | 27 | 32 | 37 | 40 |
| Worst deviation, PID / LQR / MPC (m) | 0.210 / 0.138 / 0.138 | 0.233 / 0.156 / 0.156 | 0.209 / 0.139 / 0.139 | 0.329 / 0.233 / 0.135 |
| Share of time at a motor limit, PID / LQR / MPC | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0.216 / 0.258 / 0.242 |

Up to 0.95 no motor saturates (largest command 0.997 of the limit at 0.95), so the MPC equals the LQR and both beat the PID by 0.070 to 0.076 m. At 1.00 the motors saturate, and on the same seeds the MPC's worst deviation is 0.098 m below the LQR's (95 % interval 0.085 to 0.111 m) and 0.194 m below the PID's (0.176 to 0.214 m); its RMSE is 0.015 m below the LQR's (0.014 to 0.016 m). All of this is for a gust that starts 12 s into the flight, close to the worst moment of the lap for the clipped LQR; `reports/gust_timing/` spreads the start over the lap, and the MPC's lead is then much smaller on average. The MPC never cuts a command (clipped share 0), while the PID and LQR have commands cut on 20.7 % and 25.0 % of the steps. `quadprog` returned a solution on every step.

![With and without the gust](../reports/stress/gust_effect.png)

*The fast-lap case (share 1.00) flown with and without the gust on the same seeds.* `reports/stress/gust_effect.csv` (the error the gust adds, per controller) and `gust_added_pairs.csv` (that added error compared between controllers): without the gust the worst deviations are 0.095 m (PID), 0.063 m (LQR) and 0.048 m (MPC), so the fast path alone already saturates the motors (15 to 22 % of the time). The gust adds 0.234 m (95 % interval 0.219 to 0.250 m), 0.169 m (0.157 to 0.181 m) and 0.087 m (0.081 to 0.092 m). The MPC's added error is 0.083 m smaller than the LQR's (0.071 to 0.094 m), and the LQR's 0.065 m smaller than the PID's (0.056 to 0.074 m).

## 6.5 Payload

![Scores against payload](../reports/payload/metrics_vs_payload.png)

`reports/payload/summary.csv`, `pairs.csv`: on the normal path with the 9 m/s gust, no motor reaches its limit even with 1.0 kg (largest command 0.97 of the limit), so the MPC again equals the LQR. Worst deviation for 0, 0.5 and 1.0 kg: 0.151, 0.144 and 0.139 m (LQR and MPC), 0.215, 0.209 and 0.205 m (PID). It falls slightly with payload. Each payload has its own design, and the rotor drag coefficient also grows with payload (0.248 to 0.302 N s/m, `reports/design/design_table.csv`), so this run does not isolate the cause.

## 6.6 A better motor limiter for the PID and LQR

![Clipping against prioritised desaturation](../reports/desat/ablation.png)

`reports/desat/summary.csv`, `pairs.csv`: on the fast-lap case, prioritised desaturation lowers the PID's worst deviation from 0.329 m to 0.237 m (paired difference -0.092 m, 95 % interval -0.108 to -0.077 m) and the LQR's from 0.233 m to 0.133 m (-0.100 m, -0.113 to -0.087 m). It needs no solver; its own time per step is in `reports/compute/limiting.csv`. This is the fairer baseline: PX4's default for multirotors is a sequential desaturation with roll and pitch protected first ([`ActuatorEffectivenessMultirotor.hpp`](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessMultirotor.hpp), v1.16.0), not plain clipping. The order used here is similar but not PX4's code: `desaturate.m` may also raise the collective thrust to keep roll and pitch, which PX4 does only with its airmode switched on. The LQR with desaturation (0.133 m) is level with the MPC (0.135 m), and slightly ahead of it on the same seeds (`reports/desat/against_rule_mpc.csv`). So in this case most of what the MPC gains over plain clipping can be had without solving an optimisation problem.

## 6.7 Wrong mass in the design

![Scores against the design mass](../reports/model_error/mass_error.png)

`reports/model_error/summary.csv`, `pairs.csv`: on the fast-lap case with each controller's rule-based design computed for a wrong mass, worst deviation:

| Design mass | PID | LQR | MPC | MPC minus LQR (95 % interval) |
| --- | --- | --- | --- | --- |
| 0.8 x true | 0.581 m | 0.310 m | 0.138 m | -0.172 m (-0.185 to -0.160) |
| 1.0 x true | 0.329 m | 0.233 m | 0.135 m | -0.098 m (-0.111 to -0.085) |
| 1.2 x true | 0.368 m | 0.192 m | 0.161 m | -0.030 m (-0.040 to -0.021) |

Underestimating the mass hurts the PID and LQR most. Overestimating it is different: the LQR's worst deviation falls (0.233 to 0.192 m) and the MPC's rises (0.135 to 0.161 m), though the MPC stays lower. With prioritised desaturation the LQR loses this disadvantage (`reports/mass_desat/`). Mass errors were not tested on the tuned designs. Designed for 1.2 times the mass, the MPC calls `quadprog` on 61 % of the steps (median compute 1.1 ms).

## 6.8 Equal-budget tuning

![Rule-based against tuned designs](../reports/tuning/tuned_vs_rule.png)

`reports/tuning/evals.csv`, `best.csv`, `summary.csv`, `pairs.csv`: the best of 16 candidates lowered the tuning cost (mean of RMSE plus worst gust deviation on seeds 1 to 10) to 0.38 (PID), 0.39 (LQR) and 0.59 (MPC) of the rule-based design's. In the PID's search, 35 of the 160 flights left the path: all ten seeds of candidates 3, 6 and 12 and five of candidate 13, the four whose attitude loop is least fast compared with the position loop (1.6 to 4.1 times its natural frequency; every other candidate has 6 or more). No LQR or MPC candidate lost a flight. Scored on seeds 201 to 230, the tuned worst deviations are 0.128 m (PID), 0.082 m (LQR) and 0.082 m (MPC). The tuned MPC and LQR differ by 0.0003 m (95 % interval -0.0011 to +0.0016 m) in worst deviation and by -0.0014 m (-0.0016 to -0.0013 m) in RMSE; both beat the tuned PID by 0.046 m. The tuned LQR's worst deviation (0.082 m) is well below the rule-based MPC's (0.135 m, `reports/stress/summary.csv`) and the tuned PID's (0.128 m) close to it; `reports/tuning/against_rule_mpc.csv` pairs them seed by seed. The tie between the tuned LQR and MPC belongs to the one gust start and direction they were tuned and scored on: over other starts and directions the tuned MPC is ahead of the plainly clipped tuned LQR on average (`reports/gust_timing/pairs.csv`). Tuning changed the result more than the choice between LQR and MPC did. The best candidate is the same for the LQR and MPC (number 2, with the position maximum scaled by 0.56 and the attitude maximum by 1.76), and it lies near a corner of the search range (half to double each knob), so a wider search might find a better design for any of the three.

## 6.9 Compute

![Compute per control step](../reports/compute/timing.png)

`reports/compute/compute.csv` (one flight each, seed 201, one thread, MATLAB Online): median per step on the normal path 12 µs (PID), 9 µs (LQR) and 14 µs (MPC). On the fast-lap case 12, 9 and 16 µs, but the MPC's 99th percentile is 2.1 ms and its slowest step 5.7 ms: it calls `quadprog` on 27 % of the steps, at a median of 1.2 ms per call. The MPC has 80 decision variables and 69 kB of stored matrices. These times are measured again on every run, so they move a little between runs ([EXPERIMENTS.md](EXPERIMENTS.md), Full run).

## 6.10 What this does not show

- In still air, on the normal path at every gust strength and with every payload, the MPC gives exactly the LQR's flight and only costs more compute.
- On the fast-lap case, a prioritised desaturation step brings the LQR's worst deviation level with the MPC's, also on average over other gust starts and directions (`reports/gust_timing/`). After equal tuning the two cannot be told apart in worst deviation at this gust start (the tuned MPC's RMSE is 0.0014 m lower), but over other starts and directions the tuned MPC is ahead of the plainly clipped tuned LQR on average. The MPC's clear advantage is over plainly clipped designs, most of all when the mass is underestimated by 20 %; with the mass overestimated by 20 % its own error grows.
- In MATLAB, 99 % of the MPC's steps fit well inside the 10 ms control period: the largest 99th percentile of any flight is 2.9 ms on the fast-lap case (`reports/stress/summary.csv`) and 4.8 ms with the design for 1.2 times the mass (`reports/model_error/summary.csv`). The slowest single step is recorded only for the timed flight (5.7 ms, `reports/compute/compute.csv`). `quadprog` has no fixed limit on its time per call, and this says nothing about a flight controller's processor.
- Everything rests on one simulated vehicle, one path, one gust shape, true full-state feedback and a hover model. The limitations section of the README lists these and more.
