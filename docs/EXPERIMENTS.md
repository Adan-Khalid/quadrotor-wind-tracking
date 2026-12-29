# Experiments

One entry per experiment: settings, seeds, outputs. The plan is in [PROJECT_PLAN.md](PROJECT_PLAN.md), section 6; the reasons for each setting are in [DECISIONS.md](DECISIONS.md). Seeds 1 to 10 are tuning seeds (smoke runs and the tuning search); seeds 201 to 230 are scoring seeds, flown only in the full run. (The first scoring block, 101 to 130, was retired before the full run because the first two smoke runs had flown seeds 101 and 102; DECISIONS D12.) Metrics are filled from the full run's files.

| # | Experiment | Settings | Seeds | Output | Metrics |
| --- | --- | --- | --- | --- | --- |
| E1 | Still air, rule-based designs (baseline for all) | normal path, 0.5 kg | none | `reports/calm/` | RMSE 0.017 / 0.0085 / 0.0085 m (PID / LQR / MPC); no motor at a limit |
| E2 | Gust strength sweep | normal path, gust 0, 3, 6, 9, 12 m/s | 201 to 230 | `reports/gust_sweep/` | worst deviation at 9 m/s 0.209 / 0.144 / 0.144 m; MPC equals LQR at every strength |
| E3 | Faster laps (stress case) | lap period set so the still-air peak motor thrust is 0.85, 0.90, 0.95, 1.00 of the limit (main case 1.00), 9 m/s gust; at 1.00 every seed is also flown with no gust | 201 to 230 | `reports/stress/` | at 1.00: worst deviation 0.329 / 0.233 / 0.135 m; added by the gust 0.234 / 0.169 / 0.087 m |
| E4 | Payload | 0, 0.5, 1.0 kg, normal path, 9 m/s gust, each controller designed for its payload | 201 to 230 | `reports/payload/` | no motor at a limit up to 1.0 kg; MPC equals LQR |
| E5 | Desaturation ablation | PID and LQR, clipping against prioritised desaturation, fast-lap case (share 1.00) | 201 to 230 | `reports/desat/` | worst deviation with desaturation 0.237 m (PID), 0.133 m (LQR) |
| E6 | Wrong mass in the design | designed for 0.8, 1.0, 1.2 x true mass, fast-lap case (share 1.00) | 201 to 230 | `reports/model_error/` | at 0.8 x mass: 0.581 / 0.310 / 0.138 m |
| E7 | Equal-budget tuning | 16 candidates per controller (rule-based first), two knobs, cost on seeds 1 to 10, best scored on 201 to 230, fast-lap case (share 1.00) | 1 to 10, then 201 to 230 | `reports/tuning/` | tuned worst deviation 0.128 / 0.082 / 0.082 m |
| E8 | Compute per step | each controller once on the normal path and once on the fast-lap case, 9 m/s gust | 201 | `reports/compute/` | median 12 / 10 / 15 µs on the fast-lap case; MPC 99th percentile 2.1 ms, 1.2 ms per `quadprog` call |

Every comparison between controllers over several seeds is paired by seed (`pairs.csv` in each folder: mean difference and 95 % bootstrap interval, 10,000 resamples, stream seed 1).

## Full run

First run, 2026-12-25, from a `git archive` of commit 66b0506, in MATLAB Online (MATLAB R2026b, one computation thread): every step finished in about 58 minutes (`reports/logs/progress_full.csv`), 30 of 30 tests passed and the run check passed. No flight left the path, and `quadprog` returned a solution on every step.

Final run, 2026-12-29, for commit b0ab291. The commits between the two changed only drawing code (the 3D scenes, the animation, the social preview, figure titles, labels and axis limits, including the title string of the example figure in `experiments/e3_stress.m`) and added one test for it. The run started from the first run's files: every step ran again, but each experiment read its flights back from its `flights.csv` instead of flying them again, so every score is the first run's (in the summary and pairs files, `git diff` against commit fa64034 shows changes only in the last one or two of 15 significant digits, from reading the stored values back). Still air and the compute timing were flown again. The compute times are new measurements: the medians are within 2 µs of the first run's, the MPC's 99th percentile on the fast-lap case is 2.1 ms (2.7 ms before, `reports/logs/run_full.txt`) and its median `quadprog` call 1.2 ms (1.5 ms in `reports/compute/compute.csv` at commit fa64034). The log `reports/logs/run_full.txt` gives code and config hash bf91a32d146423fb; 31 of 31 tests passed and the run check passed (`reports/run_check.txt`). Two reruns earlier that day were replaced: one of commit 870760a, not imported because the figure text changed after it, and one of commit 0bb0e43 (its results are in commit b1ded13), because a check of every figure at full size then found labels cut at the frame edge or crossed by the data. The two imported reruns have exactly the same scores; only the drawings and the compute times differ. Later commits change only documents and the imported results, which the hash does not cover.

## Smoke runs (numbers not reported)

| Date | Run | What it checked | What changed afterwards |
| --- | --- | --- | --- |
| 2026-12-25 | quick 1 | tests, still air, gust sweep at two strengths, seeds 101 and 102 | no motor reached its limit on the normal path, even with 1 kg and a sharper gust: added the stress case (D15) |
| 2026-12-25 | quick 2 | stress case at 0.95 and 1.00 of the limit, seed 101 | at 0.95 the motors peaked just below the limit and never saturated: main case set to 1.00, quick runs moved to tuning seeds only (D15, D12) |
| 2026-12-25 | quick 3 | every step, E1 to E8, tuning seeds 1 and 2 | all steps ran; no setting changed |
| 2026-12-25 | quick 4 | every step with the figures and README pictures, tuning seeds 1 and 2 | the figures step stopped at one plot (a table column named after a MATLAB keyword); fixed, with layout fixes to several figures |
| 2026-12-25 | check before the full run | code and documents read against each other, no run | scoring seeds moved to 201 to 230; gust-free control added to E3; clipped share, solver failures and a rule for flights that leave the path added to the scores; PID's second gyroscopic term removed; spectrum tests, pole table and run check added (DECISIONS D18) |
