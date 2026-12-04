# Analysis

Everything here runs on the files in `results/` with plain Python (no ROS needed):

```bash
pip install pandas scipy matplotlib
```

## Every number in the paper

```bash
python3 analysis/paper_stats.py --results results --costs analysis/costs.csv
```

Prints Table II (coverage, targets found, median time to target, floor searched twice, CPU), Table III (by maze),
Table IV (robustness), the paired Wilcoxon tests over the 15 maze-seed pairs with Holm correction, coverage per
GBP 1000 and break-even prices, the 3 vs 5 ant comparison, the scent-off control and the SLAM drift correction
(`max_corr_xy_m`).

## Figures and tables

`analyze.py` reads one flat folder with a `summary.csv`, so first copy the 60 main runs into one folder:

```bash
mkdir -p /tmp/main_runs && cp -r results/main/seed*/*_s? /tmp/main_runs/
(head -1 results/main/seed0/summary.csv; tail -qn +2 results/main/seed*/summary.csv) > /tmp/main_runs/summary.csv
python3 analysis/analyze.py --runs /tmp/main_runs --out figures --cap 900 --costs analysis/costs.csv
```

Writes `fig_coverage_over_time`, `fig_cost_vs_performance`, the results tables (CSV and LaTeX) and
`breakeven.csv` to `figures/`. Its `tests.csv` holds unpaired tests (Welch, Mann-Whitney); the paper reports the
paired Wilcoxon tests from `paper_stats.py`.

## Cost model

`costs.csv`: cost per robot and per setup from UK retail prices (Dec. 2026). Trail setups add a GBP 168.00
Raspberry Pi 5 as the grid server. Break-even unit price: p* = ((Ps / Pe) Ce - Cserver) / N.
