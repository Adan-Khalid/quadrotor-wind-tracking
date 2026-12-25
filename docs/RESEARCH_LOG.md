# Research log

Literature and code check made on 2026-12-25. Every source below was opened on that date unless the entry says otherwise. Numbers quoted from papers are the authors' own, on their own vehicles and set-ups; they are not a shared benchmark and are not compared with this repo's numbers.

## 1. The question

Delivery and inspection drones have to hold a path in gusty wind with a limited amount of motor thrust. Cascaded PID is what most flight stacks use. LQR uses a model of the vehicle and weighs all states at once. Model predictive control (MPC) can respect the motor limits explicitly, but it solves an optimisation problem at every control step.

**Candidate research question:** on one vehicle, one figure of eight and one gust, at what gust strength (and how little spare thrust) does an MPC that knows the motor limits fly measurably better than cascaded PID and LQR, and what does that cost in compute per control step?

This is a candidate question only. The check below found no single public study that answers it in this form, but the check was limited (section 5).

## 2. Closest papers

| Source (opened) | Compares | Wind or disturbance | Path | Reports | Does not test |
| --- | --- | --- | --- | --- | --- |
| Kamel, Burri, Siegwart, "Linear vs Nonlinear MPC for Trajectory Tracking Applied to Rotary Wing Micro Aerial Vehicles", arXiv:1611.09240 (submitted to IFAC 2017) | linear MPC, nonlinear MPC | steady wind of about 11 m/s, force estimated by an EKF | hover, step, aggressive polynomial | RMSE, rise time, solve time | PID or LQR; a gust profile; worst deviation; a saturation statistic |
| Sun, Romero, Foehn, Kaufmann, Scaramuzza, "A Comparative Study of Nonlinear MPC and Differential-Flatness-Based Control for Quadrotor Agile Flight", arXiv:2109.01365 (IEEE T-RO 2022) | nonlinear MPC, flatness-based control, each with and without an inner INDI loop | constant external forces in simulation; no wind model | ellipses at 5 to 20 m/s, lemniscate, race tracks | RMSE, compute time; per-rotor thrust limits handled | wind or gust models; PID or LQR |
| Okasha, Kralev, Islam, "Design and Experimental Comparison of PID, LQR and MPC Stabilizing Controllers for Parrot Mambo Mini-Drone", Aerospace 9(6):298, 2022, doi:10.3390/aerospace9060298 | PID, LQR, linear MPC | no wind model (take-off and ground effect) | rectangle with a sinusoidal part; hover | attitude deviation, error norms | wind; compute time; time at saturation |
| Farid, Khan, Ullah, "Robust Vehicular Dynamics and Sliding Mode Control of Multi-Rotor UAVs in Harsh Wind Fields", Machines 14(3):277, 2026, doi:10.3390/machines14030277 | sliding mode, LQR, MPC and two others | Dryden turbulence, gusts of 5 to 8 m/s, wind shear | circle | RMSE, control effort | a 6-degree-of-freedom model (it uses a point-mass model); compute per step; saturation; public code |
| Paredes et al., "Development, Implementation, and Experimental Outdoor Evaluation of Quadcopter Controllers for Computationally Limited Embedded Systems", arXiv:2105.14231 | PD, PID, LQR, LQR with integral, explicit MPC | outdoor flights in negligible wind | inclined circle | compute time per step (mean and worst) on an embedded processor | a modelled gust; worst deviation in a gust |
| Hentzen, Stastny, Siegwart, Brockers, "Disturbance Estimation and Rejection for High-Precision Multirotor Position Control", arXiv:1908.03166 (IROS 2019) | PID, nonlinear MPC, each with a disturbance estimate | fan gusts of 3 to 12 m/s | path following, landings | worst horizontal deviation, compute time | LQR; RMSE; time at saturation |
| Faessler, Franchi, Scaramuzza, "Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag for Accurate Tracking of High-Speed Trajectories", RA-L 3:620-626, 2018, arXiv:1712.02402 | flatness-based control with rotor drag | none | high-speed paths | used here only for the drag model: rotor drag is linear in the vehicle's velocity relative to the air | (not a comparison) |

Not opened, so not cited yet:
- Bouabdallah, Noth, Siegwart, "PID vs LQ control techniques applied to an indoor micro quadrotor", IROS 2004. The IEEE page came back empty and the EPFL page refused the request. Cite only after reading it.
- Mahony, Kumar, Corke, the 2012 IEEE Robotics and Automation Magazine multirotor tutorial. Same problem with the IEEE page.
- The 2023 Applied Sciences comparison of PID, LQR, MPC and others hosted at iris.polito.it (HTTP 403).

## 3. Closest public code

| Repo or page (opened) | Language, licence | Controllers | Wind | What it does not show |
| --- | --- | --- | --- | --- |
| willkraus9/GustGurus-Drone-Project | ROS 2 and Gazebo, MIT | PID, LQR, sliding mode | step inputs and one gust profile; Crazyflie 2.1 hardware | MPC; compute time; saturation data; simulation results are qualitative |
| bobzwik/Quadcopter_SimCon | Python, MIT | PX4-style cascade | constant and sinusoidal wind | LQR or MPC; any reported tracking numbers |
| spencerfolk/rotorpy | Python, MIT | geometric (SE(3)) controller, templates for others | wind classes, aerodynamic wrenches | a controller comparison |
| utiasDSL/gym-pybullet-drones | Python, MIT | PID, MRAC examples | none stated (downwash example) | LQR, MPC, wind |
| UMich ME 561 (W20) quadcopter control project page | MATLAB and Simulink | LQR (finite and infinite horizon), PID | none stated | disturbance tests and metrics on the page |
| MathWorks example "Control of Quadrotor Using Nonlinear Model Predictive Control" (R2026b) | MATLAB, needs Model Predictive Control, Symbolic Math and Optimization toolboxes | nonlinear MPC | none | other controllers; wind |

Second search of public code, 2026-12-25, before publishing (GitHub search; each repository's page and README opened):

| Repository | Language, licence | Controllers | Wind | Results shown |
| --- | --- | --- | --- | --- |
| MohnishM21/quadrotor-control-benchmark | Python, MIT | PID, LQR, geometric, MPC | one of 11 scenarios, including a figure of eight | one number per controller and scenario; a test that the MPC equals the LQR with no active constraint |
| R-0xy/quadrotor-gust-benchmark | Python, MIT | PID, LQR and disturbance-observer variants | 3D gusts, five scenarios | an RMSE table over the five scenarios |
| abdul-mannan-khan/quadrotor-wind-corridors | Python, MIT | geometric PID, with and without a disturbance observer | urban wind corridors | per-mission tables over many seeds |
| Dz298/AdaptiveQuadBench | Python, MIT | geometric, nonlinear MPC, adaptive and learned controllers | Dryden wind, payload, rotor faults | results in the accompanying paper |
| learnsyslab/safe-control-gym | Python, MIT | PID, LQR, iLQR, linear and learning-based MPC, RL | parameter and input disturbances | environments and benchmarks for learning-based control |
| ethz-asl/mav_control_rw | C, Apache-2.0 | linear and nonlinear MPC with a disturbance observer | estimated disturbances, flight tests | hardware use, papers |

The closest is the first: the same three controller families plus a geometric one on one simulator, with a fairness section and the same MPC-equals-LQR check. Next to it, this repo is narrower and differs in what it measures: standard gust and turbulence models (MIL-F-8785C Dryden and 1-cosine), the motor thrust limit as the swept variable, every comparison over 30 seeds with paired bootstrap intervals, a gust-free control, a desaturation ablation and equal-budget tuning. None of the six reports confidence intervals over seeds in its README. This is a comparison with what I found, not a novelty claim.

## 4. What seems open

In what I found, no single public study flies cascaded PID, LQR and an MPC that respects motor thrust limits on the same 6-degree-of-freedom vehicle, the same path and the same deterministic gust, and reports tracking RMSE, worst deviation in the gust, time at motor saturation and compute per step together, with code anyone can run. The closest pieces are Hentzen et al. (worst deviation in gusts, PID against MPC), Paredes et al. (compute per step on an embedded processor) and Farid et al. (gust and turbulence models, but a point-mass vehicle). This is a gap in a limited search, not a novelty claim.

## 5. Limits of this check

English sources only, and only pages that opened. Several well-known references (section 2) could not be read and are not used. The search of public code was repeated before publishing (section 3, second table).

## 6. Model sources

**Vehicle:** PX4's x500 simulation model, `PX4-gazebo-models` (BSD-3-Clause): `models/x500_base/model.sdf` gives base mass 2.0, inertia 0.02167, 0.02167, 0.04, four rotor links of 0.01608 at (plus or minus 0.174, plus or minus 0.174, 0.06); `models/x500/model.sdf` gives the motor model: time constants 0.0125 (up) and 0.025 (down), maximum rotor speed 1000, motor constant 8.54858e-06, moment constant 0.016, rotor drag coefficient 8.06428e-05, rolling moment coefficient 1e-06, rotor turning directions ccw, ccw, cw, cw. The files give no units; SI units are assumed. Values are copied into `config/vehicle.json`.

How these numbers are used, checked on 2026-12-25 in the source of the Gazebo multicopter motor model (`gz-sim`, `src/systems/multicopter_motor_model/MulticopterMotorModel.cc`, main branch, Apache 2.0):
1. The commanded rotor speed is capped at the maximum rotor speed, filtered by a first-order lag (time constant "up" when the command rises, "down" when it falls), and thrust = motor constant x (real rotor speed)^2. The slowdown factor of 10 only scales the joint's displayed speed. So the maximum thrust per rotor is 8.55 N.
2. Reaction torque about the rotor axis = minus (turning direction) x moment constant x thrust, with "ccw" = +1 and "cw" = -1.
3. Rotor drag force = minus |rotor speed| x drag coefficient x (velocity of the rotor relative to the wind, minus its component along the rotor axis). Rolling moment: the same form with the rolling moment coefficient.

**Gusts:** MathWorks Aerospace Blockset pages (R2026b), opened 2026-12-25.
- "Discrete Wind Gust Model": the 1-cosine shape, V = 0 before the gust, (V_m / 2)(1 - cos(pi x / d_m)) during the rise, V_m after it; cites MIL-F-8785C (5 November 1980).
- "Dryden Wind Turbulence Model (Continuous)": low-altitude form below 1000 ft, MIL-F-8785C by default. The page states the wind speed at 20 ft as 15 knots for light, 30 for moderate and 45 for severe turbulence. The page's equations came through as flattened text without their square-root signs; the forms in `docs/01_theory.md` agree with that text, and a test checks the one property that pins the gains down: each filter, driven by the white noise the spectra assume, has variance exactly sigma^2.

**Textbook check for the gains:** K. J. Astrom and R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, second edition, electronic version v3.1.5 (2020-07-24), chapter 7 (State Feedback), opened at https://www.cds.caltech.edu/~murray/books/AM08/pdf/fbs-statefbk_24Jul2020.pdf. Section 7.5 gives the LQR gain K = Qu^-1 B^T S (7.30) and the algebraic Riccati equation (7.33); Exercise 7.16 gives Bryson's rule; Example 7.9 designs an LQR for a vectored thrust aircraft (a planar quadrotor) with m = 4 kg, J = 0.0475 kg m^2, r = 0.25 m, g = 9.8 m/s^2, c = 0.05 N s/m, Q = I and R = rho I with rho = 1. The book does not print the gains. In that example the vertical channel is a damped double integrator whose Riccati equation solves in closed form (derived in `docs/01_theory.md`), so the textbook case is: my Riccati solver, run on the full Example 7.9 model, must return exactly that closed-form vertical gain.
