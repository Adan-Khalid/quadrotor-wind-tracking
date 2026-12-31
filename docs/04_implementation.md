# 4. Implementation

Each block of the [block diagram](03_block_diagram.md) is one subpackage of `src/+quadwind`. Everything is base MATLAB except `quadprog` (Optimization Toolbox) in the MPC.

| Block | Files | Notes |
| --- | --- | --- |
| Vehicle | `+vehicle/params.m`, `deriv.m`, `hover_model.m`, quaternion and Euler helpers | parameters from `config/vehicle.json`; `deriv` is the 17-state right-hand side |
| Wind | `+wind/gust.m`, `dryden_params.m`, `dryden_filter.m`, `discretise.m`, `make.m`, `at.m` | `make` draws one wind field per seed for a whole flight; `at` reads it at any time |
| Trajectory | `+traj/figure8.m`, `reference.m`, `peak_share.m`, `period_for_share.m` | analytic derivatives up to the fourth; feedforward thrusts per motor |
| Controllers | `+ctrl/design_pid.m`, `design_lqr.m`, `design_mpc.m`, `dare.m`, `care.m`, `c2d_zoh.m`, `*_step.m`, `make.m`, `desaturate.m` | `make` gives all three controllers one interface: design once, then one call per step |
| Simulation | `+sim/plant_step.m`, `fly.m` | RK4 at 1 kHz under a 100 Hz zero-order-hold controller; logs every control step |
| Metrics | `+metrics/score.m`, `paired_ci.m`, `share_ci.m` | scores of one flight; paired bootstrap intervals; the interval of a share |
| Report | `+report/style.m` and the plotting functions | one style for every figure, 150 dpi PNGs, the GIF; PX4's x500 model files read for the animation and the preview (`sdf_model.m`, `read_collada.m`), outside files fetched with a size and hash check (`visual_resources.m`) |

## Choices in the code

- **Time steps.** The controller runs at 100 Hz. The plant is integrated with ten RK4 steps per control step, the motor command held constant in between, and the quaternion renormalised after each step.
- **One interface for three controllers.** `quadwind.ctrl.make(name, V, cfg)` returns a struct with the design, an initial internal state and a step function. `fly` calls the step function and times only that call (`tic`/`toc`), so compute times exclude the simulation. The clipping or desaturation that follows is timed on its own (`limiting`).
- **Shared rules.** `fly` applies the same feedforward, the same clipping to `[0, f_max]` and the same rule for freezing the position integral for all three controllers. The prioritised desaturation is an option of `fly`, used only where an experiment names it (E5, E9, E10, E11 and the limiter timing in E8).
- **MPC.** `design_mpc` builds and stores the condensed matrices once (`H`, `F` and the unconstrained gain `-H^-1 F`). `mpc_step` uses the unconstrained plan when it fits the bounds and calls `quadprog` (active set, warm start) only when it does not; if `quadprog` returns no solution, the unconstrained plan is clipped to the bounds, and `fly` logs the step (`qpFail`), which the scores count.
- **Experiments.** One function per experiment in `experiments/`. Each writes a row per flight to its `flights.csv` as soon as the flight ends, so an interrupted run resumes where it stopped (only from flights of the same flight code and settings, `quadwind.util.keep_flights`), then writes `summary.csv` (means over the flights that stayed on the path, with the number that did not) and `pairs.csv`.
- **Pipeline.** `run_all` runs the steps in order (design, tests, the experiments, figures, packing). Each finished step writes a marker with a hash of all code and settings; a later run skips steps whose marker matches. It runs MATLAB on one computation thread, so compute times do not depend on how many cores are free. A failed design or test step stops the run; the packing step writes `run_check.txt`, and the log ends with `RUN CHECK: PASS` or `RUN CHECK: FAIL`.
- **Figures.** The score figures are drawn from the tables only (`make_figures.m`). The example flights, the hero picture, the animation and the social preview show one flight per controller, flown again when they are drawn (`make_readme_assets.m`). Intervals in the figures are 95 % percentile bootstrap intervals of the mean over seeds.
