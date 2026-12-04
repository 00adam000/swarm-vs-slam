# Results

All runs used the frozen code (`swarm_code_frozen_2026-12-02.tar.gz`), 900 sim seconds, headless Gazebo.
A run counts only if its average real-time factor (`rtf_mean`) is 0.4 or more; every run here passes.

| Folder | What | Runs |
|---|---|---|
| `main/seed0` ... `main/seed4` | the main experiment: setups 1-4, maze_1/2/3, 3 robots (1 for setup 1), one folder per seed | 60 |
| `n5/` | setup 2 with 5 robots, maze_1/2/3, seeds 0-4 | 15 |
| `robustness/` | maze_1, heading drift 0.01 rad per m (`_drift`) and robot_1 switched off at 300 s (`_fail`): setups 1 and 3 with seeds 0-3, setups 2 and 4 with seeds 0 and 3 | 24 |
| `scent_off/` | control: setup 2 with the ants ignoring scent (`ant_scent_gain 0`, deposits still on), maze_1/2/3, seeds 0-4 (`_noscent`) | 15 |
| `slam_metrics/` | repeat drift runs (setups 1 and 3, maze_1, seeds 0 and 3) logging the SLAM drift correction `max_corr_xy_m`; see its README | 4 |
| `slam_tuning/` | SLAM and Nav2 tuning logs and map pictures from 2 December (tarball, as uploaded) | - |

`scent_off/` also has `paired_vs_setup2.txt` (scent on vs off, paired by seed with `main/`, seeds 0-4) and `tuning_numbers.txt`
(how the ant controller defaults were chosen).

Every number in the paper can be recomputed from these folders with `analysis/paper_stats.py` (see [analysis/README.md](../analysis/README.md)).

## Files in each folder

- `summary.csv`: one row per run.
- `<run_id>/result.json`: the same numbers for one run.
- `<run_id>/timeseries.csv`: one row per sim second: `t_sim_s, coverage_pct, searched_twice_pct, target_found`.

Run ids are `<setup>_<world>_n<robots>_s<seed>`, plus `_drift`, `_fail` or `_noscent`.

## Columns of summary.csv

| Column | Meaning |
|---|---|
| `found`, `time_to_target_s`, `finder_robot` | whether a robot's own target sensor saw the target, when (sim s) and which robot |
| `coverage_pct_end`, `coverage_pct_300s` | percent of the free maze floor searched at the end and at 300 s |
| `time_to_50pct_s` | sim seconds until 50 percent coverage (empty if never) |
| `searched_twice_pct_end` | percent of the searched floor that was searched again |
| `cpu_pct_per_robot` | mean CPU per robot, percent of one core (for the cost model) |
| `rtf_mean`, `startup_s` | average real-time factor, and wall seconds until the mission started |
| `noise_v`, `noise_w`, `heading_drift_per_m`, `failure` | odometry noise, extra drift, and which robot was switched off when |

"Searched" means within 1.5 m of a robot and in its lidar line of sight.
