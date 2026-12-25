# Quadrotor Trajectory Tracking in Wind

**Cascaded PID, LQR and an MPC that respects motor thrust limits fly the same figure of eight through the same gust on a simulated PX4 x500 quadrotor, compared over 30 turbulence seeds with paired confidence intervals. Simulation only.**

![MATLAB](https://img.shields.io/badge/MATLAB-R2026b-orange)
![License](https://img.shields.io/badge/license-MIT-green)
![CI](https://github.com/Adan-Khalid/quadrotor-wind-tracking/actions/workflows/ci.yml/badge.svg)
[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=Adan-Khalid/quadrotor-wind-tracking)

<p align="center">
  <img src="assets/flight.gif" alt="Animation of three simulated quadrotors flying a figure of eight through a gust, with bars for the thrust of each motor that turn red at the motor limit" width="760">
</p>
<p align="center"><em>The three controllers on the same fast figure of eight through the same gust (twice real time). Right: each motor's thrust as a share of its limit, red while the command is at a limit.</em></p>

## In plain words

A delivery or inspection drone has to stay on its path when the wind gusts, and its motors can only push so hard. I wrote the drone's equations of motion by hand, added a standard gust and turbulence model, and built three controllers: a chain of PID loops (the structure most flight software uses), an LQR that weighs all errors at once, and a model predictive controller (MPC) that plans 0.2 s ahead and never asks a motor for more than it can give. All three fly the same figure of eight through the same gust and the same turbulence. I measured how far each one is pushed off the path, how often a motor sits at its limit, and how long each takes to compute a command, over 30 random turbulence seeds.

## Results at a glance

Headline case: the figure of eight flown fast enough that the path alone needs the full thrust of the busiest motor, through a 9 m/s gust. Means over turbulence seeds 201 to 230, which were flown for the first time in the final run and played no part in any design or tuning choice.

| Question | Cascaded PID | LQR | MPC | Source |
| --- | --- | --- | --- | --- |
| Worst deviation in the gust | [measured] m | [measured] m | [measured] m | `reports/stress/summary.csv` |
| Of that, added by the gust (same seeds flown without it) | [measured] m | [measured] m | [measured] m | `reports/stress/gust_effect.csv` |
| Path error, RMSE | [measured] m | [measured] m | [measured] m | `reports/stress/summary.csv` |
| Share of time with a motor command at a limit, and cut at the limit | [measured] / [measured] | [measured] / [measured] | [measured] / [measured] | same |
| Compute per control step (median, one thread) | [measured] µs | [measured] µs | [measured] µs | `reports/compute/compute.csv` |
| Normal path in still air, RMSE (where the MPC has nothing to add) | [measured] m | [measured] m | [measured] m | `reports/calm/summary.csv` |

[measured: one sentence on the paired 95 % intervals from `reports/stress/pairs.csv` and `reports/gust_sweep/pairs.csv`, including whether the MPC helps on the normal path at any gust strength.] Compute times are MATLAB on a shared cloud machine; they compare the controllers with each other, not with flight hardware.

## The problem

Wind gusts are the main disturbance for small multirotors, and a gust is worst when the vehicle is already using most of its thrust (heavy payload, fast manoeuvre). Cascaded PID is simple and cheap but does not know the motor limits: when a motor saturates, the torques it asked for are no longer delivered. An MPC can keep every motor command inside its range, at the price of solving an optimisation problem at every step. The candidate research question here: on one vehicle, one path and one gust, when does knowing the limits pay off, and what does it cost per control step?

The closest public code I found, [MohnishM21/quadrotor-control-benchmark](https://github.com/MohnishM21/quadrotor-control-benchmark), compares PID, LQR, a geometric controller and MPC on one simulator over 11 scenarios, one number per controller and scenario. Other repositories study gusts with disturbance-observer controllers ([R-0xy/quadrotor-gust-benchmark](https://github.com/R-0xy/quadrotor-gust-benchmark)) or benchmark adaptive and learned controllers ([Dz298/AdaptiveQuadBench](https://github.com/Dz298/AdaptiveQuadBench)). This repository is narrower: standard gust and turbulence models (MIL-F-8785C), the motor thrust limit as the variable that is swept, and every difference reported per seed with a 95 % interval. The search and its limits are in [docs/RESEARCH_LOG.md](docs/RESEARCH_LOG.md).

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

- Same reference, feedforward, 100 Hz control rate, full state, motor allocation and clipping for all three.
- All three have integral action on the position error, frozen by the same rule while any motor command is at a limit, so none loses to a steady offset in the mean wind.
- Same turbulence seeds for every controller. Differences are taken seed by seed and given with a 95 % bootstrap interval. A flight that leaves the path is counted and left out of the means and pairs.
- The headline uses rule-based designs from one set of specifications. An equal-budget tuning pass (16 candidates per controller, tuning seeds only) is reported beside it.
- The closed-loop poles of the PID and LQR designs on the hover model are in `reports/design/closed_loop_poles.csv`, so their bandwidths can be compared.
- Differences that remain, stated rather than hidden:
  - the MPC sees the feedforward of the next 0.2 s in its bounds;
  - the LQR and MPC use one model linearised at hover, while the PID's attitude loop needs no linearisation, which matters on the fast laps;
  - the PID's inner rate loop runs at 100 Hz, slower than on a real flight controller.

## Results

<p align="center">
  <img src="assets/hero.png" alt="Left: top view of the reference figure of eight and the three flown paths, with the part flown during the gust shaded and an arrow for the gust direction. Right: thrust of the most loaded motor against time for the three controllers, with the motor limit and the gust window." width="760">
</p>
<p align="center"><em>One flight of the headline case on the first scoring seed (201), fixed in the configuration before the final run. [measured: what to notice.]</em></p>

<p align="center">
  <img src="reports/stress/metrics_vs_share.png" alt="Three panels: path error, worst deviation in the gust and share of time at a motor limit against how much of the motor limit the path itself needs, one line per controller with 95 % intervals" width="760">
</p>
<p align="center"><em>Faster laps leave less spare thrust. [measured: where the lines separate.]</em></p>

<p align="center">
  <img src="reports/stress/gust_effect.png" alt="Bars for each controller with and without the gust on the headline fast laps: worst deviation, path error and share of time at a motor limit, with 95 % intervals" width="760">
</p>
<p align="center"><em>The headline fast laps with and without the gust on the same seeds. The light bars are the error the fast path causes by itself. [measured]</em></p>

<p align="center">
  <img src="reports/gust_sweep/paired_differences.png" alt="MPC minus LQR and MPC minus PID worst deviation and path error against gust strength on the normal path, with 95 % intervals and a zero line" width="680">
</p>
<p align="center"><em>On the normal path, paired differences against gust strength. Below zero means the MPC did better on the same seeds.</em></p>

| Experiment | Seeds | PID | LQR | MPC | Config |
| --- | --- | --- | --- | --- | --- |
| Still air, normal path, RMSE | one flight | [measured] | [measured] | [measured] | `config/trajectory.json` |
| 9 m/s gust, normal path, worst deviation | 30 scoring seeds | [measured] | [measured] | [measured] | `config/wind.json` |
| Headline stress case, worst deviation | 30 scoring seeds | [measured] | [measured] | [measured] | `config/trajectory.json` (`stress`) |
| Headline stress case without the gust, worst deviation | same 30 seeds | [measured] | [measured] | [measured] | same |
| 1.0 kg payload, normal path, worst deviation | 30 scoring seeds | [measured] | [measured] | [measured] | `config/experiments.json` |
| Designed for 0.8 x true mass, worst deviation | 30 scoring seeds | [measured] | [measured] | [measured] | same |
| Tuned with the same budget, worst deviation | tuned on 10 tuning seeds, scored on the 30 scoring seeds | [measured] | [measured] | [measured] | same |

**Ablation, allocation:** PID and LQR with prioritised desaturation (keep roll and pitch torque first, then collective thrust, then yaw) instead of plain clipping: [measured] (`reports/desat/summary.csv`, figure `reports/desat/ablation.png`).
**Weak cases:** [measured: still air and mild gusts, where the MPC can only match the LQR at a higher compute cost.]

All tables and figures: [docs/06_results.md](docs/06_results.md). Every run, its settings and seeds: [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md).

## What changed along the way

- **A stress case was added.** The plan was a gust sweep on the normal path. In the first smoke runs no motor reached its limit there, even in the strongest gust, so the MPC had nothing to do: with only rotor drag on the airframe, the gust's force is small next to the spare thrust. I added faster laps, with the lap time set by a rule so the path alone needs a fixed share of the motor limit. At the headline share every seed is also flown without the gust, so the gust's own effect stays visible ([D15](docs/DECISIONS.md)).
- **The scoring seeds were replaced.** One smoke run flew seed 101 from the first scoring block, and I looked at that flight when choosing the headline share. That block (101 to 130) was retired before the final run; the scores use seeds 201 to 230 ([D12](docs/DECISIONS.md)).
- **A review before publishing changed the code.** The PID added the gyroscopic torque twice, once in the shared feedforward and once in its own law; it now uses the shared feedforward only. The same review added the clipped-time score, a count of solver failures, a rule for flights that leave the path, turbulence spectrum tests, the pole table and a final run check ([D18](docs/DECISIONS.md)).

## Quickstart

Tested on MATLAB R2026b (MATLAB Online). Needs the Optimization Toolbox (for `quadprog`); everything else is base MATLAB.

```matlab
% in MATLAB, from the repository folder
run_all('quick')   % design tables, all tests, every experiment on tuning seeds, figures
run_all('full')    % the same on the 30 scoring seeds: [measured] minutes (reports/logs/progress_full.csv)
```

Both end with `RUN CHECK: PASS` or `RUN CHECK: FAIL` and write `run_check.txt` next to the results: every step finished, every test passed, every table, figure and README picture exists, and in still air the MPC flew exactly like the LQR. `run_all` is resumable: each finished step leaves a marker, and the long experiments resume flight by flight. Progress goes to `reports/logs/`. The tests alone:

```matlab
addpath('src'); results = runtests('tests')
```

In MATLAB Online, use the button at the top, or upload the folder (or a zip of it) to MATLAB Drive, unzip it into `tempdir`, change to it and run the same commands.

## Data

No recorded data: everything is simulated. The vehicle parameters come from PX4's x500 simulation model ([PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models), BSD-3-Clause, pinned to one commit) and the wind model forms from MIL-F-8785C. Sources, versions and licences are in [docs/DATA_CARD.md](docs/DATA_CARD.md) and [data/README.md](data/README.md).

## Limitations and next steps

- Simulation only. No hardware, no PX4 software-in-the-loop, no flight test.
- Every controller gets the true full state with no sensor noise or estimation delay; a real vehicle would see both.
- One vehicle, one path and one gust shape. The gust always starts at the same time and from the same direction relative to the path.
- Only rotor drag acts on the airframe (no body drag), so the gust's force is modest. The gust-free control shows how much of the error the gust adds.
- The LQR and MPC use one model linearised at hover. On the fast laps the vehicle tilts to [measured] degrees (`reports/stress/periods.csv`), so part of any gap to the PID comes from model error, not from the motor limits.
- The turbulence is frozen and carried at the mean wind speed (3 m/s), so its slow components change over about the length of one flight and act mostly as an offset that differs from seed to seed.
- Compute times are MATLAB on a shared cloud machine and include MATLAB's call overhead; they rank the controllers but say nothing about a flight controller's microprocessor.
- **Next:** a body-drag sensitivity study; LQR and MPC relinearised along the reference; a noisy state estimate in the loop; an own fixed-iteration QP solver, then C code timed on embedded hardware; a random gust start time and direction.

## Tool experience summary

- MATLAB (base): six-degree-of-freedom dynamics, RK4 integrator, Dryden filters, Riccati solvers, PID and LQR, experiments and every figure ([`src/+quadwind`](src/+quadwind), [`run_all.m`](run_all.m))
- Optimization Toolbox: bounded quadratic program of the MPC with `quadprog` and warm start ([`mpc_step.m`](src/+quadwind/+ctrl/mpc_step.m))
- matlab.unittest: known-truth tests per block, including a textbook LQR case and the turbulence spectra ([`tests/`](tests))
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
tests/        matlab.unittest classes, one per block
reports/      generated tables and figures
assets/       README pictures
run_all.m     the whole pipeline, 'quick' or 'full'
```

## Citation

If this helps your work, please cite the repository (see [`CITATION.cff`](CITATION.cff)) and the PX4 model and MIL-F-8785C sources listed in the data card.

## Licence

Code: MIT. The x500 parameters keep PX4's BSD-3-Clause licence (see the data card).

**Author:** Adan Khalid · [LinkedIn](https://www.linkedin.com/in/adan-khalid)
