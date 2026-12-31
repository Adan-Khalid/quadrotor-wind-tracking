# Quadrotor Trajectory Tracking in Wind

**Cascaded PID, LQR and an MPC that respects motor thrust limits fly the same figure of eight through the same gust on a quadrotor model with PX4 x500 parameters, compared over 30 turbulence seeds with paired confidence intervals. Simulation only.**

![MATLAB](https://img.shields.io/badge/MATLAB-R2026b-orange)
![License](https://img.shields.io/badge/license-MIT-green)
![CI](https://github.com/Adan-Khalid/quadrotor-wind-tracking/actions/workflows/ci.yml/badge.svg)
[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=Adan-Khalid/quadrotor-wind-tracking)

<p align="center">
  <img src="assets/flight.gif" alt="Animation of three x500 quadrotors drawn from PX4's simulator model, one per controller, flying the same figure of eight side by side over a photographed patch of grass, with an arrow that grows while the gust blows; under each drone, bars for the thrust of its four motors turn red at the motor limit" width="760">
</p>
<p align="center"><em>The three controllers on the same fast figure of eight through the same gust, twice real time. Each drone is PX4's own x500 simulator model, placed at its simulated position and attitude and drawn 3 times its real size; the ground is a photo of grass at true scale, drawn 1.3 m below the path (the flight is at 10 m). The blue arrow grows and shrinks with the gust. Under each one: its motors' thrust as a share of the limit, red while the command is at a limit.</em></p>

## In plain words

A delivery or inspection drone has to stay on its path when the wind gusts, and its motors can only push so hard. I wrote the drone's equations of motion out in code instead of using a ready-made block, added a standard gust and turbulence model, and built three controllers: a chain of PID loops (the same cascaded layout as PX4 and ArduPilot, not their code or gains), an LQR that weighs all errors at once, and a model predictive controller (MPC) that plans 0.2 s ahead and never asks a motor for more than it can give. All three fly the same figure of eight through the same gust and the same turbulence. I measured how far each one is pushed off the path, how often a motor sits at its limit, and how long each takes to compute a command, over 30 random turbulence seeds.

## Results at a glance

The fast-lap case: the figure of eight flown fast enough that the path alone needs the full thrust of the busiest motor, through a 9 m/s gust. The x500 carries a 0.5 kg payload, so hovering alone takes 74 % of its maximum thrust (`reports/design/design_table.csv`). Each controller uses its rule-based design, not tuned on flights, unless a row says otherwise: the LQR and MPC share the same weights, while the PID's gains come from pole placement, so part of the gap between the PID and the other two is a difference in bandwidth. The worst deviation is the largest 3D position error from the start of the gust to 3 s after its end. Means over turbulence seeds 201 to 230. The seeds change only the light turbulence; the path, the gust and the vehicle are the same in every flight. That includes the moment the gust starts, 12 s into the flight, and this moment matters: it is close to the worst one for the clipped LQR. With other start times the MPC's lead over it runs from about as large to none and is much smaller on average, while the LQR with the better limiter stays level with the MPC on average (`reports/gust_timing/`: means in `summary.csv` and `pairs.csv`, every start in `flights.csv`). These seeds were first flown in the full run and played no part in any design or tuning choice, but the lap speed itself was chosen after looking at one smoke-run flight on seed 101 (see [What changed along the way](#what-changed-along-the-way)).

| Question (rule-based designs unless noted) | Cascaded PID | LQR | MPC | Source |
| --- | --- | --- | --- | --- |
| Worst deviation in the gust | 0.329 m | 0.233 m | 0.135 m | `reports/stress/summary.csv` |
| The same, with prioritised motor limiting for the PID and LQR instead of plain clipping | 0.237 m | 0.133 m | 0.135 m (its plan already fits the limits) | `reports/desat/summary.csv` |
| Of the first row, added by the gust (same seeds flown without it) | 0.234 m | 0.169 m | 0.087 m | `reports/stress/gust_effect.csv` |
| Path error, RMSE | 0.122 m | 0.073 m | 0.059 m | `reports/stress/summary.csv` |
| Share of time with a motor command at a limit, and cut at the limit | 21.6 % / 20.7 % | 25.8 % / 25.0 % | 24.2 % / 0 % (it plans within the limits) | same |
| Worst deviation in the gust after the same tuning budget for each | 0.128 m | 0.082 m | 0.082 m | `reports/tuning/summary.csv` |
| Compute per control step (median, one timed flight on seed 201, one thread) | 12 µs | 9 µs | 16 µs (99th percentile 2.1 ms) | `reports/compute/compute.csv` |
| Normal path in still air, RMSE (where the MPC has nothing to add) | 0.017 m | 0.0085 m | 0.0085 m | `reports/calm/summary.csv` |

Except in the second row, the PID and LQR have each motor command clipped on its own. That is the simplest limiter, not the usual one: for multirotors PX4 desaturates in a fixed order by default, protecting roll and pitch first ([`ActuatorEffectivenessMultirotor.hpp`](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessMultirotor.hpp), read at v1.16.0). My version is a similar order, not PX4's code. So the first row shows what knowing the limits is worth against plain clipping, and the second what is left of it against a better limiter.

With the rule-based designs, plain clipping and this one gust start, on the same 30 seeds, the MPC's worst deviation is 0.098 m below the LQR's (95 % interval 0.085 to 0.111 m) and 0.194 m below the PID's (0.176 to 0.214 m), from `reports/stress/pairs.csv`. Compute times are MATLAB on a shared cloud machine; they compare the controllers with each other, not with flight hardware.

**What the numbers say**

- **The MPC only helps when a motor saturates.** On the normal path no motor reaches its limit even in a 12 m/s gust (largest command 0.82 of the limit), so the MPC and LQR fly the same paths (paired differences below 1e-15 m) and the MPC only adds compute. The same holds on the fast laps up to 0.95 of the limit.
- **A better motor limiter closes the gap; tuning closes it for this gust start.** On the fast-lap case, limiting the motors in a fixed order (prioritised desaturation: roll and pitch torque first, then thrust, then yaw) brings the LQR's worst deviation from 0.233 m to 0.133 m, against the MPC's 0.135 m (`reports/desat/summary.csv`); on the same seeds the LQR is even slightly ahead (`reports/desat/against_rule_mpc.csv`). With the same tuning budget (16 candidates each, tuned on seeds 1 to 10), the tuned LQR and MPC differ by 0.0003 m (95 % interval -0.0011 to +0.0016 m, `reports/tuning/pairs.csv`), and the tuned LQR's worst deviation (0.082 m) is well below the rule-based MPC's 0.135 m, with the tuned PID (0.128 m) close to it (`reports/tuning/summary.csv`; paired in `reports/tuning/against_rule_mpc.csv`). That tie does not hold for every gust: with the start spread over the lap and the gust from other sides, the tuned MPC is ahead of the plainly clipped tuned LQR on average (`reports/gust_timing/pairs.csv`).
- **Against plain clipping, the MPC holds up best when the mass is underestimated.** With the rule-based designs computed for 0.8 times the true mass, its worst deviation is 0.138 m against 0.310 m for the LQR and 0.581 m for the PID; the MPC minus LQR difference is -0.172 m (-0.185 to -0.160 m, `reports/model_error/pairs.csv`). Overestimating the mass is different: designed for 1.2 times the mass, the MPC's error rises from 0.135 m to 0.161 m while the LQR's falls from 0.233 m to 0.192 m. With the better limiter the MPC's lead under a wrong mass goes too (`reports/mass_desat/`). Mass errors were not tested on the tuned designs.

## The problem

Gusts are one of the disturbances a small multirotor has to reject, and a gust hurts most when the vehicle is already using most of its thrust (heavy payload, fast manoeuvre). Cascaded PID is simple and cheap but does not know the motor limits: when a motor saturates, the torques it asked for are no longer delivered. An MPC can keep every motor command inside its range, at the price of solving an optimisation problem at every step. The candidate research question here: on one vehicle, one path and one gust, when does knowing the limits pay off, and what does it cost per control step?

The closest public code I found, [MohnishM21/quadrotor-control-benchmark](https://github.com/MohnishM21/quadrotor-control-benchmark), compares PID, LQR, a geometric controller and MPC on one simulator over 11 scenarios, one number per controller and scenario. Other repositories study gusts with disturbance-observer controllers ([R-0xy/quadrotor-gust-benchmark](https://github.com/R-0xy/quadrotor-gust-benchmark)) or benchmark adaptive and learned controllers ([Dz298/AdaptiveQuadBench](https://github.com/Dz298/AdaptiveQuadBench)). This repository is narrower: standard gust and turbulence models (MIL-F-8785C), the share of the motor limit that the path needs as the variable that is swept, and every difference reported per seed with a 95 % interval. The search and its limits are in [docs/RESEARCH_LOG.md](docs/RESEARCH_LOG.md).

## Approach

```mermaid
flowchart LR
    T["Figure of eight<br/>position and derivatives"] --> FF["Flatness feedforward<br/>attitude, rates, motor thrusts"]
    FF --> C["Controller, 100 Hz<br/>PID, LQR or MPC"]
    S["Full state<br/>position, velocity, attitude,<br/>rates, rotor speeds"] --> C
    C --> SAT["Motor limits<br/>0 to f_max per motor"]
    SAT --> M["Motors<br/>first-order lag"]
    W["Wind<br/>mean + Dryden turbulence<br/>+ 1-cosine gust"] --> P
    M --> P["Rigid body, RK4 at 1 kHz<br/>thrust, rotor drag"]
    P --> S
    P --> SC["Scores<br/>RMSE, worst gust deviation,<br/>time at limit, compute"]
```

- **Vehicle:** PX4's x500 simulation model (2.0 kg plus four rotors, motor constants and time constants from its model files) with a 0.5 kg payload, chosen by a rule fixed before any gust run ([docs/02_design.md](docs/02_design.md)). Six-degree-of-freedom Newton-Euler equations with a quaternion, first-order motor lag and rotor drag, integrated with fixed-step RK4 at 1 kHz.
- **Wind:** a 3 m/s mean wind, light Dryden turbulence (MIL-F-8785C forms, discretised exactly, with tests on their variance and spectrum) and a 1-cosine gust that rises over 1 s, holds for 3 s and falls over 1 s.
- **Path:** a 6 m by 3 m figure of eight at 10 m with analytic derivatives up to the fourth. A feedforward from differential flatness (the thrust, attitude and body rates that fly the path exactly in still air) is shared by all three controllers.
- **Controllers:**
  - cascaded PID with gains from pole placement;
  - an LQR on the hover model with Bryson weights (each error and input scaled by the largest value I accept) and my own Riccati solvers, checked against a closed-form textbook case;
  - an MPC that plans the four motor thrusts 20 steps (0.2 s) ahead with the LQR's weights, the LQR's Riccati matrix as the cost of everything after the horizon, and each motor's range as bounds. When the plan without bounds already respects them it is used as it is, so with no limit in play the MPC gives exactly the LQR's command; otherwise `quadprog` solves the bounded problem.

The equations are in [docs/01_theory.md](docs/01_theory.md), the design numbers in [docs/02_design.md](docs/02_design.md), and the reasoning behind each module in [docs/LEARNING.md](docs/LEARNING.md).

## Keeping the comparison fair

- Same reference, feedforward, 100 Hz control rate, full state and motor allocation for all three. Each motor command is clipped to its range; PID and LQR are also flown with prioritised desaturation, because plain clipping alone would be a weak baseline.
- All three have integral action on the position error, frozen by the same rule while any motor command is at a limit, so none loses to a steady offset in the mean wind.
- Same turbulence seeds for every controller. Differences are taken seed by seed and given with a 95 % bootstrap interval. A flight that leaves the path is counted and left out of the means and pairs.
- The main results use rule-based designs: the same Bryson weights for the LQR and MPC, pole placement for the PID. The LQR and MPC therefore differ only in how they treat the motor limits. The PID and LQR do not have the same bandwidth (their closed-loop poles on the hover model are in `reports/design/closed_loop_poles.csv`), which is why an equal-budget tuning pass (16 candidates per controller, tuning seeds only) is reported beside them.
- What still differs between them:
  - the MPC sees the feedforward of the next 0.2 s in its bounds;
  - the LQR and MPC use one model linearised at hover, while the PID's attitude loop needs no linearisation, which matters on the fast laps;
  - the PID's inner rate loop runs at 100 Hz, slower than on a real flight controller.

## Results

<p align="center">
  <img src="assets/hero.png" alt="Left: top view of the reference figure of eight and the three flown paths, with the part flown during the gust shaded and an arrow for the gust direction. Right: thrust of the most loaded motor against time for the three controllers, with the motor limit and the gust window." width="760">
</p>
<p align="center"><em>One flight of the fast-lap case on the first scoring seed (201), fixed in the configuration before the full run. The PID and LQR ask a motor for more than it can give at almost every turn of the path, and far more during the gust (shaded); the excess is cut. The MPC plans its commands to stay within the limit.</em></p>

<p align="center">
  <img src="reports/stress/metrics_vs_share.png" alt="Three panels: path error, worst deviation in the gust and share of time at a motor limit against how much of the motor limit the path itself needs, one line per controller with 95 % intervals" width="760">
</p>
<p align="center"><em>Faster laps leave less spare thrust. Up to 0.95 of the limit no motor saturates and the MPC and LQR lines lie on top of each other; at 1.00 the motors sit at a limit 22 to 26 % of the time and the lines separate.</em></p>

<p align="center">
  <img src="reports/stress/gust_effect.png" alt="Bars for each controller with and without the gust on the fast laps: worst deviation, path error and share of time at a motor limit, with 95 % intervals" width="760">
</p>
<p align="center"><em>The fast-lap case with and without the gust on the same seeds. The light bars are the error the fast path causes by itself. The gust adds 0.087 m to the MPC's worst deviation, 0.169 m to the LQR's and 0.234 m to the PID's.</em></p>

<p align="center">
  <img src="reports/gust_sweep/paired_differences.png" alt="MPC minus LQR and MPC minus PID worst deviation and path error against gust strength on the normal path, with 95 % intervals and a zero line" width="680">
</p>
<p align="center"><em>On the normal path, paired differences against gust strength. Below zero means the MPC did better on the same seeds.</em></p>

| Experiment | Seeds | PID | LQR | MPC | Source |
| --- | --- | --- | --- | --- | --- |
| Still air, normal path, RMSE (m) | one flight | 0.017 | 0.0085 | 0.0085 | `reports/calm/summary.csv` |
| 9 m/s gust, normal path, worst deviation (m) | 30 scoring seeds | 0.209 | 0.144 | 0.144 | `reports/gust_sweep/summary.csv` |
| Fast-lap case, worst deviation (m) | 30 scoring seeds | 0.329 | 0.233 | 0.135 | `reports/stress/summary.csv` |
| Fast-lap case without the gust, worst deviation (m) | same 30 seeds | 0.095 | 0.063 | 0.048 | same |
| 1.0 kg payload, normal path, 9 m/s gust, worst deviation (m) | 30 scoring seeds | 0.205 | 0.139 | 0.139 | `reports/payload/summary.csv` |
| Fast-lap case, designed for 0.8 x true mass, worst deviation (m) | 30 scoring seeds | 0.581 | 0.310 | 0.138 | `reports/model_error/summary.csv` |
| Fast-lap case, designed for 1.2 x true mass, worst deviation (m) | 30 scoring seeds | 0.368 | 0.192 | 0.161 | same |
| Fast-lap case, tuned with the same budget, worst deviation (m) | tuned on seeds 1 to 10, scored on the 30 scoring seeds | 0.128 | 0.082 | 0.082 | `reports/tuning/summary.csv` |

Settings for every row are in `config/` (`trajectory.json`, `wind.json`, `experiments.json`).

**Ablation, allocation:** with prioritised desaturation (keep roll and pitch torque first, then collective thrust, then yaw) instead of plain clipping, the worst deviation on the fast-lap case falls from 0.329 m to 0.237 m for the PID (paired difference -0.092 m, interval -0.108 to -0.077 m) and from 0.233 m to 0.133 m for the LQR (-0.100 m, -0.113 to -0.087 m) (`reports/desat/`). It is a fixed sequence of steps that needs no solver; its own time per step is in `reports/compute/limiting.csv`.

**Weak cases:** in still air, on the normal path at every gust strength and with every payload, the MPC gives exactly the LQR's flight and only costs more compute (on the timed normal-path flight, a median of 14 µs per step against 9 µs, `reports/compute/compute.csv`). On the fast laps it calls `quadprog` on 26 % of the steps (mean over the 30 seeds, `reports/stress/summary.csv`), at a median of 1.2 ms per call on the timed flight; designed for 1.2 times the true mass, on 61 % (`reports/model_error/summary.csv`).

All tables and figures: [docs/06_results.md](docs/06_results.md). Every run, its settings and seeds: [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md).

## What changed along the way

- A stress case was added. The plan was a gust sweep on the normal path. In the first smoke runs no motor reached its limit there, even in the strongest gust, so the MPC had nothing to do: with only rotor drag on the airframe, the gust's force is small next to the spare thrust. I added faster laps, with the lap time set by a rule so the path alone needs a fixed share of the motor limit. On the fastest laps every seed is also flown without the gust, so the gust's own effect stays visible ([D15](docs/DECISIONS.md)).
- The scoring seeds were replaced. The first two smoke runs flew seeds 101 and 102 from the first scoring block, and I looked at the seed 101 flight on the fast laps when choosing their speed. That block (101 to 130) was retired before the full run; the scores use seeds 201 to 230 ([D12](docs/DECISIONS.md)).
- Reading the code against the documents before the full run found a bug. The PID added the gyroscopic torque twice, once in the shared feedforward and once in its own law; it now uses the shared feedforward only. The same pass added the clipped-time score, a count of solver failures, a rule for flights that leave the path, turbulence spectrum tests, the pole table and a final run check ([D18](docs/DECISIONS.md)).

## Quickstart

Tested on MATLAB R2026b (MATLAB Online). Needs the Optimization Toolbox (for `quadprog`); everything else is base MATLAB.

```matlab
% in MATLAB, from the repository folder
run_all('quick')   % design tables, all tests, every experiment on tuning seeds, figures
run_all('full')    % the full study; time per step in reports/logs/progress_full.csv
```

Both end with `RUN CHECK: PASS` or `RUN CHECK: FAIL` and write `run_check.txt` next to the results: every step finished, every test passed, every table, figure and README picture exists, and in still air the MPC flew exactly like the LQR. `run_all` is resumable: each finished step leaves a marker, and the long experiments resume flight by flight. It goes on only from flights made by the same code and settings; in a fresh copy, or after a change to either, it flies everything again. Progress goes to `reports/logs/`. The tests alone:

```matlab
addpath('src'); results = runtests('tests')
```

The first run of the pictures step downloads about 34 MB into `tempdir`: PX4's x500 model files and two photos, each checked against the size and hash in `config/visuals.json` (see Data). In MATLAB Online, use the button at the top, or upload the folder (or a zip of it) to MATLAB Drive, unzip it into `tempdir`, change to it and run the same commands.

## Data

No recorded data: everything is simulated. The vehicle parameters come from PX4's x500 simulation model ([PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models), BSD-3-Clause, pinned to one commit) and the wind model forms from MIL-F-8785C. Sources, versions and licences are in [docs/DATA_CARD.md](docs/DATA_CARD.md) and [data/README.md](data/README.md).

Pictures only: the drone in the animation and the social preview is drawn from the same PX4 model's meshes (BSD-3-Clause, Copyright (c) 2022, Rudis Laboratories), the ground is [Aerial Grass Rock](https://polyhaven.com/a/aerial_grass_rock) by Rob Tuytel and the preview's background is [Kloofendal 48d Partly Cloudy](https://polyhaven.com/a/kloofendal_48d_partly_cloudy) by Greg Zaal, both from Poly Haven (CC0). The run downloads them and checks each file's hash (`config/visuals.json`); none is stored here.

## Limitations and next steps

- Simulation only. No hardware, no PX4 software-in-the-loop, no flight test.
- Every controller gets the true full state with no sensor noise or estimation delay; a real vehicle would see both.
- One vehicle, one path and one gust shape. Except in `reports/gust_timing/`, the gust always starts at the same moment of the lap and blows from the same side, so the intervals cover the turbulence only, not that choice.
- Only rotor drag acts on the airframe (no body drag), so the gust's force is modest. The gust-free control shows how much of the error the gust adds.
- The LQR and MPC use one model linearised at hover, which also leaves out the motors' lag (12.5 ms speeding up, 25 ms slowing down). On the fast laps the reference tilts the vehicle up to 40 degrees (`reports/stress/periods.csv`), where that model is least accurate. The PID's attitude loop needs no linearisation, so only the LQR and MPC carry this error.
- The turbulence is frozen and carried at the mean wind speed (3 m/s), so its slow components change over about the length of one flight and act mostly as an offset that differs from seed to seed. Its strength is the standard's light level, which belongs to a stronger mean wind (15 knots, 7.7 m/s, at 20 ft) than the 3 m/s flown here.
- Compute times are MATLAB on a shared cloud machine and include MATLAB's call overhead; they rank the controllers but say nothing about a flight controller's microprocessor.
- **Next:** a body-drag sensitivity study; LQR and MPC relinearised along the reference; a noisy state estimate in the loop; an own fixed-iteration QP solver, then C code timed on embedded hardware.

## Tool experience summary

- MATLAB (base): six-degree-of-freedom dynamics, RK4 integrator, Dryden filters, Riccati solvers, PID and LQR, experiments and every figure ([`src/+quadwind`](src/+quadwind), [`run_all.m`](run_all.m)); PX4's x500 simulator model read from its SDFormat, COLLADA and STL files for the animation ([`sdf_model.m`](src/+quadwind/+report/sdf_model.m), [`read_collada.m`](src/+quadwind/+report/read_collada.m))
- Optimization Toolbox: bounded quadratic program of the MPC with `quadprog` and warm start ([`mpc_step.m`](src/+quadwind/+ctrl/mpc_step.m))
- matlab.unittest: known-truth tests for the vehicle, wind, path, controllers and scores, including a textbook LQR case and the turbulence spectra ([`tests/`](tests))
- MISS_HIT: style and lint rules for every MATLAB file, checked on every push ([`miss_hit.cfg`](miss_hit.cfg))
- GitHub Actions with MathWorks' MATLAB actions: the tests on every push ([`ci.yml`](.github/workflows/ci.yml))

## Repository layout

```
config/       vehicle, wind, trajectory, control and experiment settings (JSON)
design/       design calculations from the problem statement, closed-loop pole table
docs/         theory, design, block diagram, implementation, verification, results,
              decisions, experiments log, research log, data card, learning notes
src/+quadwind one subpackage per block: vehicle, wind, traj, ctrl, sim, metrics, report
experiments/  one function per experiment, plus the figures and README pictures
tests/        matlab.unittest classes
reports/      generated tables and figures
assets/       README pictures
run_all.m     the whole pipeline, 'quick' or 'full'
```

## Citation

If this helps your work, please cite the repository (see [`CITATION.cff`](CITATION.cff)) and the PX4 model and MIL-F-8785C sources listed in the data card.

## Licence

Code: MIT. The x500 parameters and model files keep PX4's BSD-3-Clause licence, and the two photos are CC0 (see the data card).

**Author:** Adan Khalid · [LinkedIn](https://www.linkedin.com/in/adan-khalid)
