# 6. Results

All numbers below come from the full run (`run_all('full')`) on the 30 scoring seeds (201 to 230), with the files named in each section. Intervals are 95 % paired bootstrap intervals over seeds. Means are over the flights that stayed on the path; the tables give the number that did not. The run's own check is in `reports/run_check.txt`.

## 6.1 Design and wind

![Thrust margin per payload](../reports/design/thrust_margin.png)

*Hover share and the still-air peak along the normal path for each payload; the headline payload is the heaviest below the 0.9 rule.* Table: `reports/design/design_table.csv`.

![Wind over one flight](../reports/wind/gust_and_turbulence.png)

*The headline gust on the mean wind, with three turbulence seeds.*

![Closed-loop poles](../reports/design/closed_loop_poles.png)

*Closed-loop poles of the PID and LQR designs on the hover model.* Table: `reports/design/closed_loop_poles.csv`. [measured: slowest and fastest modes of each design.]

## 6.2 Still air

`reports/calm/summary.csv`: [measured]

## 6.3 Gust strength, normal path

![Scores against gust strength](../reports/gust_sweep/metrics_vs_gust.png)

![Paired differences against gust strength](../reports/gust_sweep/paired_differences.png)

`reports/gust_sweep/summary.csv`, `pairs.csv`: [measured]

## 6.4 Faster laps (stress case)

![Scores against the motor demand of the path](../reports/stress/metrics_vs_share.png)

![Paired differences against the motor demand of the path](../reports/stress/paired_differences.png)

`reports/stress/summary.csv`, `periods.csv` (lap period and peak tilt per share), `pairs.csv`: [measured]

![With and without the gust](../reports/stress/gust_effect.png)

*The headline stress case flown with and without the gust on the same seeds.* `reports/stress/gust_effect.csv` (the error the gust adds, per controller) and `gust_added_pairs.csv` (that added error compared between controllers): [measured]

## 6.5 Payload

![Scores against payload](../reports/payload/metrics_vs_payload.png)

`reports/payload/summary.csv`, `pairs.csv`: [measured]

## 6.6 Desaturation ablation

![Clipping against prioritised desaturation](../reports/desat/ablation.png)

`reports/desat/summary.csv`, `pairs.csv`: [measured]

## 6.7 Wrong mass in the design

![Scores against the design mass](../reports/model_error/mass_error.png)

`reports/model_error/summary.csv`, `pairs.csv`: [measured]

## 6.8 Equal-budget tuning

![Rule-based against tuned designs](../reports/tuning/tuned_vs_rule.png)

`reports/tuning/evals.csv`, `best.csv`, `summary.csv`, `pairs.csv`: [measured]

## 6.9 Compute

![Compute per control step](../reports/compute/timing.png)

`reports/compute/compute.csv`: [measured]

## 6.10 What this does not show

[measured: weak cases and limits, written from the numbers above.]
