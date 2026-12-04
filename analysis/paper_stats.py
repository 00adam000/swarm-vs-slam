#!/usr/bin/env python3
"""Recomputes every number reported in the paper from the results/ folder.

    python3 analysis/paper_stats.py --results results --costs analysis/costs.csv

Reads every result.json under results/ (main/seed*, robustness, n5, scent_off, slam_metrics)
and prints: Table II (overall), Table III (by maze), Table IV (robustness), the paired Wilcoxon
tests with Holm correction, coverage per pound and break-even prices, swarm size (3 vs 5 ants),
the scent-off control and the SLAM drift correction (max_corr_xy_m).
"""
import argparse
import glob
import json
import os

import numpy as np
import pandas as pd
from scipy import stats

SETUPS = ['expensive', 'trail_swarm', 'slam_swarm', 'slam_trail_swarm']
MAZES = ['maze_1', 'maze_2', 'maze_3']


def load(results):
    rows = []
    for f in glob.glob(os.path.join(results, '**', 'result.json'), recursive=True):
        j = json.load(open(f))
        j['folder'] = os.path.relpath(os.path.dirname(f), results).split(os.sep)[0]
        rows.append(j)
    d = pd.DataFrame(rows)
    for c in ['coverage_pct_end', 'coverage_pct_300s', 'searched_twice_pct_end', 'cpu_pct_per_robot',
              'time_to_target_s', 'heading_drift_per_m', 'num_robots', 'seed']:
        d[c] = pd.to_numeric(d[c], errors='coerce')
    d['found'] = d['found'].astype(str).str.lower() == 'true'
    return d


def ci95(x):
    x = np.asarray(x, float)
    return stats.t.ppf(0.975, len(x) - 1) * x.std(ddof=1) / np.sqrt(len(x))


def holm(p):
    p = np.asarray(p, float)
    order = np.argsort(p)
    out = np.empty_like(p)
    running = 0.0
    for k, i in enumerate(order):
        running = max(running, min(1.0, (len(p) - k) * p[i]))
        out[i] = running
    return out


def paired(a, b, key=('world', 'seed')):
    m = a.merge(b, on=list(key), suffixes=('_a', '_b'))
    x, y = m['coverage_pct_end_a'].values, m['coverage_pct_end_b'].values
    return len(m), (x - y).mean(), int((x > y).sum()), stats.wilcoxon(x, y).pvalue


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--results', default='results')
    ap.add_argument('--costs', default='analysis/costs.csv')
    a = ap.parse_args()
    d = load(a.results)
    costs = pd.read_csv(a.costs).set_index('setup')

    main_ = d[d.folder == 'main']
    print(f'Main experiment: {len(main_)} runs\n')
    print('Table II  (coverage %, mean of 15 +- 95% CI; time = median over found trials)')
    for s in SETUPS:
        x = main_[main_.setup == s]
        t = x[x.found]['time_to_target_s']
        print(f'  {s:17s} 300s {x.coverage_pct_300s.mean():5.1f}  900s {x.coverage_pct_end.mean():5.1f} +- '
              f'{ci95(x.coverage_pct_end):4.1f}  found {x.found.sum()}/{len(x)}  time {t.median():5.0f} s '
              f'(n={len(t)})  twice {x.searched_twice_pct_end.mean():5.1f}  CPU {x.cpu_pct_per_robot.mean():4.0f}')

    print('\nTable III (coverage at 900 s by maze, n=5)')
    for m in MAZES:
        cells = []
        for s in SETUPS:
            x = main_[(main_.setup == s) & (main_.world == m)].coverage_pct_end
            cells.append(f'{x.mean():5.1f}+-{ci95(x):4.1f}')
        print(f'  {m}: ' + '  '.join(cells))

    print('\nPaired Wilcoxon over 15 maze-seed pairs, each swarm vs expensive (Holm over 3)')
    ref = main_[main_.setup == 'expensive'][['world', 'seed', 'coverage_pct_end']]
    res = []
    for s in SETUPS[1:]:
        x = main_[main_.setup == s][['world', 'seed', 'coverage_pct_end']]
        res.append((s,) + paired(x, ref))
    for (s, n, diff, better, p), ph in zip(res, holm([r[4] for r in res])):
        print(f'  {s:17s} n={n} diff {diff:+5.1f}  better {better}/{n}  p={p:.3f}  Holm p={ph:.3f}')

    s3 = main_[main_.setup == 'slam_swarm'][['world', 'seed', 'coverage_pct_end']]
    s4 = main_[main_.setup == 'slam_trail_swarm'][['world', 'seed', 'coverage_pct_end']]
    n, diff, better, p = paired(s4, s3)
    print(f'\nQ2, setup 4 vs 3: diff {diff:+.1f}  better {better}/{n}  p={p:.2f}')

    print('\nCost: coverage per GBP 1000 and break-even unit price p* = ((Ps/Pe) Ce - Cserver) / N')
    pe = main_[main_.setup == 'expensive'].coverage_pct_end.mean()
    ce = costs.loc['expensive', 'total_cost_gbp']
    for s in SETUPS:
        x = main_[main_.setup == s].coverage_pct_end
        c = costs.loc[s]
        line = f'  {s:17s} cost {c.total_cost_gbp:7.2f}  per GBP 1000: {x.mean() / c.total_cost_gbp * 1000:5.1f}'
        if s != 'expensive':
            be = lambda P: (P / pe * ce - c.server_cost_gbp) / c.num_robots
            h = ci95(x)
            line += f'  break-even {be(x.mean()):6.2f} (CI {be(x.mean() - h):6.2f} to {be(x.mean() + h):6.2f})'
        print(line)

    n5 = d[d.folder == 'n5']
    if len(n5):
        trail = main_[main_.setup == 'trail_swarm'][['world', 'seed', 'coverage_pct_end']]
        n, diff, better, p = paired(n5[['world', 'seed', 'coverage_pct_end']], trail)
        c5 = 5 * costs.loc['trail_swarm', 'unit_cost_gbp'] + costs.loc['trail_swarm', 'server_cost_gbp']
        m5 = n5.coverage_pct_end.mean()
        print(f'\nSwarm size: 5 ants {m5:.1f} +- {ci95(n5.coverage_pct_end):.1f} (n={len(n5)}), vs 3 ants '
              f'{diff:+.1f}, better {better}/{n}, p={p:.3f}; cost {c5:.2f}, per GBP 1000 {m5 / c5 * 1000:.1f}, '
              f'break-even {(m5 / pe * ce - costs.loc["trail_swarm", "server_cost_gbp"]) / 5:.2f}')

    so = d[d.folder == 'scent_off']
    if len(so):
        trail = main_[main_.setup == 'trail_swarm'][['world', 'seed', 'coverage_pct_end']]
        n, diff, better, p = paired(trail, so[['world', 'seed', 'coverage_pct_end']])
        print(f'\nScent off: with scent {trail.coverage_pct_end.mean():.1f}, without {so.coverage_pct_end.mean():.1f}, '
              f'scent better {better}/{n}, p={p:.2f}')
        for m in MAZES:
            n, diff, better, _ = paired(trail[trail.world == m], so[so.world == m][['world', 'seed', 'coverage_pct_end']])
            print(f'  {m}: scent {diff:+.1f}, better {better}/{n}')

    rob = d[d.folder == 'robustness']
    if len(rob):
        print('\nTable IV (maze_1, coverage at 900 s; baseline = same seeds from the main experiment)')
        for s in SETUPS:
            x = rob[rob.setup == s]
            seeds = sorted(x.seed.unique())
            base = main_[(main_.setup == s) & (main_.world == 'maze_1') & main_.seed.isin(seeds)].coverage_pct_end
            dr = x[x.heading_drift_per_m > 0].coverage_pct_end
            fa = x[x.failure.astype(str) != 'none'].coverage_pct_end
            print(f'  {s:17s} n={len(seeds)}  baseline {base.mean():5.1f}  drift {dr.mean():5.1f}  robot 1 lost {fa.mean():5.1f}')

    sm = glob.glob(os.path.join(a.results, 'slam_metrics', '*', 'slam_metrics.csv'))
    if sm:
        print('\nSLAM drift correction (max_corr_xy_m per robot, repeat drift runs)')
        for f in sorted(sm):
            m = pd.read_csv(f)
            col = 'max_corr_xy_m' if 'max_corr_xy_m' in m.columns else m.columns[-1]
            per = m.groupby('robot')[col].max() if 'robot' in m.columns else m[col].max()
            print(f'  {os.path.basename(os.path.dirname(f))}: {np.round(np.atleast_1d(per.values if hasattr(per, "values") else per), 1)}')


if __name__ == '__main__':
    main()
