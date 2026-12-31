# Project plan: Quadrotor Trajectory Tracking in Wind

## 1. Goal

Fly one simulated quadrotor (PX4's x500 model) along one figure of eight through one gust with three controllers: cascaded PID, LQR, and MPC that respects the motor thrust limits. Score them on tracking RMSE, worst deviation in the gust, time at motor saturation and compute per control step, and find where, as the gust grows and spare thrust shrinks, the MPC's advantage (if any) begins.

Finished when:
- the computed gains match a known textbook case (the closed-form LQR gains of a double integrator, `docs/DECISIONS.md` D13);
- all three controllers fly the same figure of eight through the same gust, scored over the same turbulence seeds;
- every number in the README comes from a file in `reports/` written by `run_all.m`.

Simulation only, and the README says so on its first screen.

## 2. Scope

In: hand-derived 6-degree-of-freedom rigid-body dynamics, first-order motor lag with thrust limits, rotor drag, mean wind plus Dryden turbulence plus a 1-cosine gust, a smooth figure of eight with analytic derivatives, the three controllers, my own Riccati solver and integrator, Monte Carlo over turbulence seeds, a 3D flight animation drawn by MATLAB.

Out: hardware, PX4 software-in-the-loop, state estimation and sensor noise, body drag and ground effect, obstacle avoidance, path planning beyond the fixed figure of eight.

## 3. Block diagram

```mermaid
flowchart LR
    T[Figure of eight<br/>position and derivatives] --> FF[Feedforward<br/>thrust and attitude]
    T --> C
    FF --> C{Controller<br/>PID, LQR or MPC}
    C --> A[Motor allocation<br/>and limits]
    A --> M[Motor lag<br/>rotor speed to thrust]
    M --> B[Rigid body<br/>6 degrees of freedom]
    W[Wind: mean + Dryden<br/>+ 1-cosine gust] --> D[Rotor drag]
    D --> B
    B -->|full state| C
    B --> E[Metrics: RMSE, worst gust deviation,<br/>saturation time, compute per step]
```

## 4. Code layout (one subpackage per block)

| Block | Package | Main contents |
| --- | --- | --- |
| Vehicle | `src/+quadwind/+vehicle` | parameters from `config/vehicle.json`, rigid-body derivative, motor model, allocation matrix, rotor drag, hover linearisation |
| Wind | `src/+quadwind/+wind` | Dryden shaping filters (discretised), 1-cosine gust, wind at time t |
| Trajectory | `src/+quadwind/+traj` | figure of eight with derivatives, smooth start, flatness feedforward |
| Control | `src/+quadwind/+ctrl` | cascaded PID, LQR, MPC, own continuous and discrete Riccati solvers, ZOH discretisation |
| Simulation | `src/+quadwind/+sim` | fixed-step RK4, closed-loop runner (100 Hz control, 1 kHz plant), timing |
| Metrics | `src/+quadwind/+metrics` | RMSE, gust-window deviation, saturation share, compute statistics, paired bootstrap intervals |
| Report | `src/+quadwind/+report` | one figure style, figures, animation frames, tables |

Around them: `design/design_calculations.m` (numbers from the problem statement), `experiments/` (one script per experiment), `tests/` (`matlab.unittest`), `run_all.m` (`'quick'` and `'full'`, resumable, progress log, results zip), `reports/` (generated tables and figures), `assets/` (README visuals).

## 5. Order of work

1. Theory (`docs/01_theory.md`): equations of motion, motor model, drag, Dryden and 1-cosine forms, linearisation, LQR and MPC formulations.
2. Design calculations (`design/design_calculations.m`): masses, thrust margin, hover point, trajectory peaks, gust forces, Dryden parameters, PID gains by pole placement, Bryson weights, closed-form double-integrator gains, MPC problem size, run budget.
3. Block diagram (`docs/03_block_diagram.md`), the diagram above with each signal's units and rate.
4. Implementation, block by block, each with its tests.
5. Verification, known truth first:
   - torque-free spinning body keeps energy and angular momentum (integrator check, also against `ode45`);
   - hover is an equilibrium; the hand linearisation equals a numerical Jacobian;
   - own Riccati solution equals the closed-form double-integrator gains (textbook check) and the continuous solution as the step shrinks;
   - PID closed-loop poles sit where they were placed;
   - MPC with no bound active returns the LQR input;
   - Dryden filter variance and spectrum match the formulas, exactly and over a long seeded run; 1-cosine shape exact;
   - calm-air figure of eight: no motor reaches a limit and the MPC flies exactly like the LQR (checked by the run check at the end of every run).
6. Results: experiments below, then figures and README.

## 6. Experiments (filled in `docs/EXPERIMENTS.md` as they run)

| ID | What | Seeds | Output |
| --- | --- | --- | --- |
| E1 | Calm air, rule-based designs: all three on the figure of eight | none | `reports/calm/` |
| E2 | Gust amplitude sweep (0, 3, 6, 9, 12 m/s) on the normal path with light turbulence | scoring 201 to 230 | `reports/gust_sweep/` |
| E3 | Headline: faster laps chosen by rule D15 (the path alone needs 85, 90, 95 or 100 % of a motor), headline gust; at 100 % also without the gust | scoring | `reports/stress/` |
| E4 | Thrust margin: payload 0, 0.5, 1.0 kg at the headline gust | scoring | `reports/payload/` |
| E5 | Desaturation ablation: PID and LQR with prioritised desaturation | scoring | `reports/desat/` |
| E6 | Model error: all three designed for the wrong mass (plus and minus 20 %) | scoring | `reports/model_error/` |
| E7 | Equal-budget tuning pass on tuning seeds, then scored on scoring seeds | tuning 1 to 10, scoring | `reports/tuning/` |
| E8 | Compute: per-step time, one thread; memory of the MPC's stored matrices; time of the limiting step with clipping and with desaturation | first scoring seed | `reports/compute/` |
| E9 | Many seeds: how often a rule-based design passes 1 m of error or leaves the path | 1001 to 1300 | `reports/many_seeds/` |
| E10 | Wrong design mass again, PID and LQR with prioritised desaturation | scoring | `reports/mass_desat/` |
| E11 | Gust timing: the headline case with the gust's start spread over one lap and from four sides | scoring | `reports/gust_timing/` |

Weak cases shown next to the wins: E1 and E2 (on the normal path no motor reaches its limit, so the MPC equals the LQR at a higher compute cost) and E6.

## 7. Run time

`run_all('full')` flies every experiment on the scoring seeds in one MATLAB process on one computation thread. It writes its progress after every flight and resumes from its checkpoints if MATLAB is closed, so a long run can be continued. Flights are reused only when the same flight code and settings made them (D19). The measured time of each step is in `reports/logs/progress_full.csv`.

## 8. Risks

| Risk | Effect | Plan |
| --- | --- | --- |
| x500 motor-model interpretation wrong (rotor speed scaling) | thrust margin off by a large factor | read the Gazebo motor-model source before coding the motor; the design table shows thrust-to-weight so an error is visible |
| Dryden formulas garbled in the fetched page | wrong turbulence level | check the page by eye; test variance against the formula |
| Linear drag gives small wind forces, so nothing saturates | metric "time at saturation" all zero | payload study (D3) lowers the thrust margin; the design table shows the gust force against the spare thrust before any run |
| `quadprog` overhead dominates compute time | MPC timing unfair | report median and 99th percentile and the steps with and without `quadprog` apart; an own fixed-iteration solver is a next step |
| MATLAB Online session drops | lost run | checkpoints per flight, resumable `run_all` |
