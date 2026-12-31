# Decisions

One entry per design decision: what was chosen, the alternatives, and why. D1 to D14 were set on 2026-12-25 before any code was run. Entries added or changed later say when, and what evidence they rest on (experiment IDs in [EXPERIMENTS.md](EXPERIMENTS.md)).

## D1. One tool, own implementations

Everything is MATLAB, written from the equations: dynamics, motor model, wind, trajectory, the three controllers, the Riccati solvers, the integrator, metrics and figures. Toolboxes: base MATLAB, plus the Optimization Toolbox for `quadprog` in the MPC. Control System Toolbox, Simulink, Aerospace Blockset and Model Predictive Control Toolbox are not used: writing the Riccati solvers, the integrator and the MPC by hand is part of what the project shows, and base MATLAB plus one toolbox keeps the code runnable on most installations. `ode45` (base MATLAB) is used only in tests, as an independent check of the fixed-step integrator.

## D2. Where runs happen

All runs, quick and full, are made in MATLAB Online from one code zip unpacked into `tempdir`, with checkpoints in MATLAB Drive so `run_all('full')` can resume. Compute times are therefore from that machine and include MATLAB's call overhead. They are used for ratios between controllers, not as flight-controller timings. For the small-processor question the design table gives the multiply-adds of the MPC's unconstrained plan, and E8 the memory of its stored matrices.

## D3. Vehicle

PX4's x500 simulation model (BSD-3-Clause, `docs/RESEARCH_LOG.md` section 6): 2.0 kg frame, four rotor links treated as point masses at their poses, X layout with 0.246 m arms, maximum thrust 8.55 N per rotor. It is a published, openly licensed, inspection-sized airframe, and it would let a later PX4 software-in-the-loop check fly the same vehicle. Alternatives: the Crazyflie (27 g, parameters spread over many papers with wide variation) and textbook example vehicles (not a real airframe).

Frames: world x east, y north, z up; body x forward, y left, z up, as in the source files. This avoids sign changes when copying rotor positions.

Payload: options 0, 0.5 and 1.0 kg as a point mass at the centre (inertia unchanged, stated as a simplification). The headline payload is fixed by the design table before any gust run: the heaviest option whose calm-air figure of eight needs less than 90 % of the maximum collective thrust at its peak. Calm flight then does not saturate, and the gust was meant to push the motors to their limits. On the normal path it does not (D15). The other options form a sensitivity study.

## D4. Dynamics

Rigid body, Newton-Euler, with a unit quaternion for attitude in the simulator (no gimbal lock). Z-Y-X Euler angles appear only in the linear design model. Each motor is a first-order lag on rotor speed with the source's separate up and down time constants, and rotor speed is limited to 0 to 1000 rad/s. Rotor drag is linear in the air-relative velocity (the form of Faessler et al. and of the x500 motor model). Left out: body drag, blade flapping, ground effect, rotor inflow changes with wind. These go into the limitations.

## D5. Wind

Three parts, added together:
1. a mean wind (3 m/s from the config);
2. Dryden turbulence, MIL-F-8785C low-altitude form at 10 m, light level, from a seeded random source, so every seed gives a different but repeatable background;
3. one deterministic gust: the standard 1-cosine rise, a hold, and a mirrored 1-cosine fall, across the figure of eight. The standard shape rises and holds; the fall is added so recovery can be scored. Rise, hold and fall are given in seconds rather than metres because the drone moves slowly compared with the air.

All three controllers fly through exactly the same wind for a given seed. The turbulence is frozen and carried past the drone at the mean wind speed (floor 1 m/s). The wind is uniform over the vehicle. A Dryden-only background with no gust is the alternative that was rejected for the headline, because every controller would then meet a different worst moment and the "same gust" comparison would be lost.

## D6. Trajectory

A horizontal figure of eight (1:2 Lissajous, 6 m by 3 m, 10 s per lap, two laps) at 10 m height, with a smooth start so the reference begins at rest. Position and its first four derivatives are analytic, which gives the feedforward thrust and attitude exactly. Yaw is held at zero.

## D7. What the three controllers share (fairness)

- the same reference and the same flatness feedforward (thrust and attitude from the reference acceleration, with no knowledge of the wind);
- the same control rate (100 Hz, zero-order hold) and the same plant integration (fixed-step RK4 at 1 kHz);
- full state measured exactly (no estimator, no sensor noise: a stated limitation that affects all three alike);
- integral action on position error in all three, so none is penalised by a steady offset under mean wind;
- the same motor allocation and the same clipping of each motor command to its range.

Ablation: PID and LQR with a prioritised desaturation (roll and pitch kept first, then collective thrust, then yaw), so MPC's handling of the limits is also compared with a better non-optimising fix, not only with plain clipping. This is closer to common practice: PX4 allocates multirotor motors with a sequential desaturation by default ([`ActuatorEffectivenessMultirotor.hpp`](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessMultirotor.hpp), v1.16.0).

## D8. Cascaded PID

PX4-like structure: a position PID gives an acceleration command; with the feedforward it gives a thrust vector, which sets the collective thrust and the desired attitude; an attitude loop then gives body torques. Gains come from pole placement on the hover model, from the natural frequencies and damping in `config/control.json` (worked out in `design/design_calculations.m`), with the attitude loop about six times faster than the position loop. Anti-windup by conditional integration: the position integral stops while any motor command is at or beyond a limit, the same rule for all three controllers (D7). The torque feedforward is the shared one; the PID law adds no gyroscopic term of its own (D18).

## D9. LQR

Discrete-time LQR on the hover linearisation (12 states plus 3 position integrals), discretised by zero-order hold at 100 Hz, acting on the error from the feedforward. Weights by Bryson's rule from the largest acceptable errors and inputs in `config/control.json`. Both Riccati equations are solved by my own routines. The continuous solver (Hamiltonian, ordered Schur form) reproduces the textbook case of D13 and the closed-form double-integrator gains of this vehicle's altitude and yaw channels. The discrete solver (structured doubling) satisfies its own equation to 1e-9 and converges to the continuous gains as the step shrinks. The hand linearisation matches a numerical Jacobian of the nonlinear model.

## D10. MPC

The same discrete model and weights as the LQR, horizon 20 steps (0.2 s), terminal cost from the LQR Riccati solution. The inputs are the four motor thrusts, so the motor limits are simple bounds on the decision variables and the problem is always feasible. With no bound active, this MPC gives exactly the LQR input (a unit test), so any difference between the two comes from the limits. Solved with `quadprog` on the condensed problem (constant Hessian), warm-started from the shifted previous solution.

Not done, and listed as a next step: my own fast gradient method for the bounded problem, with a fixed iteration count. It would have a predictable compute time, which matters on a small processor, with `quadprog` as its reference.

## D11. Metrics

- **Tracking RMSE:** 3D position error over the scored part of the flight (after the start ramp).
- **Worst deviation in the gust:** largest 3D position error from the gust's start to 3 s after its end.
- **Time at a motor limit:** share of scored control steps in which at least one motor command is within 0.1 % of `f_max` of a bound or beyond it. An MPC that plans along a bound counts, so this measures how hard the motors are driven.
- **Time clipped:** share of scored control steps in which a command outside `[0, f_max]` had to be cut. It separates asking for more than the motors have (PID, LQR) from using the full range on purpose (MPC). Added in D18.
- **Solver failures:** control steps where `quadprog` returned no solution. Added in D18.
- **Compute per step:** wall time of the controller call only (the clipping or desaturation after it is timed apart, in E8), median and 99th percentile, one computation thread for all controllers.
- **Leaving the path:** a flight whose error passes 20 m or whose state stops being finite is stopped, counted, left out of the means, and its seed dropped from the pairs it is in. Added in D18.

## D12. Tuning, seeds and statistics

The headline uses the rule-based designs (D8 to D10): the same Bryson weights for the LQR and MPC, and pole placement for the PID, whose bandwidth is not the same. An equal-budget tuning pass (same number of evaluations, same cost, tuning seeds only) is reported as an experiment beside it. Turbulence seeds 1 to 10 are for tuning, seeds 201 to 230 for scoring; the gust shape, timing and amplitude grid are fixed before any scoring run. Quick runs use tuning seeds only, so the scoring seeds are flown for the first time in the full run. (The scoring block was first 101 to 130. The first two smoke runs flew seeds 101 and 102 before quick runs were limited to tuning seeds, and the seed 101 fast-lap flight was looked at when the headline stress share was chosen (D15). The block was therefore replaced by 201 to 230 before the full run, on 2026-12-25.) All controllers fly the same seeds, so comparisons are paired: the difference per seed, with a 95 % bootstrap interval over seeds. The weak cases (calm air, where MPC should equal LQR at a higher compute cost; a mass error in the model) are reported next to the wins.

## D13. Textbook check of the gains

The project counts as finished only when the computed gains match a known textbook case. The case is Example 7.9 of Astrom and Murray's Feedback Systems (an LQR for a planar vectored-thrust aircraft, with the book's parameters and weights): its vertical channel is a damped double integrator with a closed-form LQR gain, and my Riccati solver, run on the whole example, must return that gain to a relative 1e-9 (`docs/RESEARCH_LOG.md` section 6). The same check is applied to this vehicle's altitude and yaw channels with the Bryson weights. The PID gain formulas must place each loop's poles where specified (a test on each loop's own model); the poles of the whole PID and LQR designs on the hover model are tabulated (`reports/design/closed_loop_poles.csv`, D18) so their bandwidths can be compared. (Updated 2026-12-25 after opening the book, before any code was run.)

## D14. Scope

Simulation only, stated plainly everywhere. No hardware, no PX4 software-in-the-loop (a possible later extension on Ubuntu), no state estimation, no sensor noise.

## D15. Stress case: faster laps chosen by a rule

The rule: the stress case flies the same figure of eight faster. The lap period is not picked by hand. For each target share (0.85, 0.90, 0.95, 1.00), a bisection finds the period at which the still-air feedforward needs that share of one motor's limit at the hardest point of the path (`quadwind.traj.period_for_share`, to 1 ms). The flight length (23 s), the gust timing and the payload stay those of the normal flight. The headline share is 1.00. All four shares are reported, and `reports/stress/periods.csv` gives each one's period and peak tilt. At the headline share every seed is also flown without the gust (added in D18), so the error the gust adds is reported apart from the error the fast path causes by itself.

Why (2026-12-25, from the first two smoke runs, which flew seeds 101 and 102): on the normal path no motor reached its limit, even with a 1 kg payload, a sharper gust or a 12 m/s gust, so the MPC never met a bound and flew exactly like the LQR. With this vehicle's thrust margin and only rotor drag on the airframe, a gust alone does not push the motors to their limits. The first headline share was 0.95; there the motors came close to the limit but did not reach it, so the headline became 1.00. That choice was made after looking at the smoke-run flight on seed 101, then a scoring seed; since then quick runs use tuning seeds only, and the scoring seeds were replaced (D12).

Rejected: adding body drag to make the gust stronger (it would need a cited drag area for this frame; it is a next step as a sensitivity study), and lowering the motor limit (it would no longer be this vehicle).

## D16. The four further experiments

- E5, desaturation ablation: PID and LQR on the headline stress case, each with plain clipping and with prioritised desaturation (`quadwind.ctrl.desaturate`: keep roll and pitch torque, then shift collective thrust, then keep as much yaw torque as fits). It asks how much of the MPC's gain a better allocator alone recovers.
- E6, mass error: all three controllers and the feedforward designed for 0.8, 1.0 and 1.2 times the true mass (inertia unchanged), flown on the true vehicle in the headline stress case.
- E7, equal-budget tuning: two knobs per controller (PID: position and attitude natural frequencies; LQR and MPC: Bryson maxima for position and for attitude), the same 16 candidates for every controller (the rule-based design first, then 15 random points between half and double each knob, stream seed 7), each scored on the 10 tuning seeds by mean RMSE plus worst gust deviation. The best of each is then flown on the 30 scoring seeds.
- E8, compute: per-step controller time on one thread for each controller on the normal and the stress path, split for the MPC into steps that needed quadprog and steps that did not, with the MPC's decision variables and stored-matrix memory. Times compare controllers on one machine only.

All comparisons are paired per seed with 95 % bootstrap intervals (10,000 resamples, stream seed 1), written as `pairs.csv` next to each summary.

## D17. Figures and README pictures

- The hero picture, the animation and the social preview show one flight per controller of the headline stress case through the headline gust, on the first scoring seed (201). That seed was fixed in `config/wind.json` before the full run, so the example is not picked for looking good. Quick runs use tuning seed 1 instead.
- Points in the figures are means over seeds with 95 % percentile bootstrap intervals of the mean; the paired-difference figures show the same intervals as `pairs.csv`.
- The animation shows the whole 23 s flight at twice real time (one frame per 0.2 s of flight), with a fixed 256-colour palette so colours do not flicker. If the file exceeds 8 MB it is written again with half the frames and twice the frame delay, so it still plays at twice real time.
- The animation and the social preview draw PX4's own x500 simulator model (the frame, motor and propeller meshes and `model.sdf` from the same commit of PX4-gazebo-models as the vehicle parameters, read by `quadwind.report.sdf_model`) at each logged position and attitude, with the propellers turning. A first version drew a model built from cylinders and plates, with drawn wind streaks on a floor grid; it was replaced on 2026-12-29 because drawn stand-ins read as made up, while the real model files show the vehicle the numbers come from. In the animation the ground is a CC0 photo of grass at true scale with the drone's shadow on it, 1.3 m below the path so the view stays compact, and an arrow sized by the gust replaces the streaks; the preview sits on a CC0 photo of a hilltop (sources and hashes in `config/visuals.json` and the data card). Against a 6 m path a real-size drone would be a few pixels wide, so the animation draws it 3 times its size and the preview 2.5 times. The animation keeps about 8 % of each mesh part's triangles (3 % for the shadows) so 115 frames draw in minutes; the preview keeps 35 %. The animation gives each controller its own panel with the same camera; the preview shows the MPC drone at its steepest tilt while the gust is at full strength, the MPC and LQR paths through that lap, and one result: the MPC's mean worst deviation in the headline gust from `reports/stress/summary.csv`, with the LQR and PID values beside it (since D19: the means over the gust start times, from `reports/gust_timing/summary.csv`).

## D18. Changes after a review before publishing (2026-12-25)

The code and every document were read against each other before the full run, with comparable public repositories as the yardstick. Changes, all made before any scoring seed was flown:

- **Scoring seeds** moved to 201 to 230 (D12).
- **Gust-free control** in the stress case: at the headline share every seed is also flown without the gust, and `gust_effect.csv` and `gust_added_pairs.csv` report the error the gust adds per controller and between controllers (D15). Without it, the stress case could not tell the gust's effect from the fast path's.
- **PID feedforward:** the PID added `w x J w` on top of the shared torque feedforward, which already holds the gyroscopic term at the reference rates, so it counted that term twice. It now uses the shared feedforward only, like the LQR and MPC (D8). The term is small here because `J_xx = J_yy` and the yaw rate stays near zero, but the controllers should differ only in their feedback laws.
- **Scores:** time clipped, solver failures and the rule for flights that leave the path (D11). Means and pairs are over completed flights, and each pair reports how many seeds it used.
- **Checks:** two turbulence spectrum tests, a slow-down case in the motor-lag test, the closed-loop pole table of the PID and LQR designs, and a final run check (`run_check.txt`); a failed design or test step now stops the run.
- **Continuous integration** also runs MISS_HIT style and lint, and the MATLAB release is pinned to R2026b.

## D19. Changes after a review of v1.0.0 (2026-12-31)

The released version was read again as a critical reader would, and the headline flights were rebuilt in a separate simulation with other random winds. The published means held, except the PID's with plain clipping, which rises whenever a seed makes it lose control. What changed:

- **Saved flights are no longer taken on trust.** The per-flight tables are part of the repository, and v1.0.0 skipped every flight it found in them. So `run_all('full')` in a fresh copy redrew the tables without flying the scored flights again, and a changed gain or wind setting returned the old numbers. Now flights are reused only within a run of the same flight code and settings (`quadwind.util.keep_flights`), and `'force'` flies them again (`tests/TestResume.m`). A step that follows a failed one is no longer marked as finished, because it may have read incomplete tables (`quadwind.util.step_marker`).
- **Plain clipping is named as the weak baseline it is.** PX4's default for multirotors is a sequential desaturation with roll and pitch protected first (D7), so the results with prioritised desaturation now stand next to the clipped ones. Two comparisons that v1.0.0 left open are made seed by seed: the LQR with desaturation, and each tuned design, against the rule-based MPC (`against_rule_mpc.csv`).
- **E9, many seeds.** No flight left the path on the 30 scoring seeds, but 30 flights cannot rule out something that happens once in a hundred, and in the separate check the untuned, plainly clipped PID did lose the path now and then. E9 flies the rule-based designs on 300 new seeds (1001 to 1300, not used anywhere else) and counts the flights that pass 1 m of error or leave the path. The size, the seeds and the 1 m limit were set before any of these flights.
- **E10, wrong mass with a better limiter.** The MPC's largest lead was under a wrong design mass, measured against plain clipping only. E10 repeats those flights for the PID and LQR with prioritised desaturation.
- **E11, gust timing.** Every flight so far met the gust at the same moment of the lap and from the same side, so the intervals cover the turbulence and not that choice. The separate check showed that the choice matters: 12 s, set before any scoring flight, is close to the worst start for the plainly clipped LQR, and with the start spread over the lap the MPC's lead over it was much smaller. The social preview now shows the means over the start times. E11 spreads the start evenly over one lap (one start per scoring seed) and flies the gust towards four sides. The starts and sides are fixed by this rule, not picked.
- **Timing of the limiter.** v1.0.0 said desaturation costs no extra compute, but the timer stopped before it ran. It is now timed apart (`reports/compute/limiting.csv`).
- **"Same specifications" was wrong for the PID.** The LQR and MPC share their weights; the PID's gains come from pole placement and its bandwidth is different.
- **Tests** for the scores, the bootstrap interval, the interval of a share and the reuse of flights (`tests/TestMetrics.m`, `tests/TestResume.m`).
