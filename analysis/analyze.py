#!/usr/bin/env python3
"""Group 3 experiment analysis: one expensive SLAM robot vs cheap swarms.

Reads the logger's output and writes every figure and table for the paper.

Input (made by the logger and the batch script):
    <runs>/summary.csv                  one row per run
    <runs>/<run_id>/timeseries.csv      one row per sim second:
                                        t_sim_s, coverage_pct, searched_twice_pct, target_found
    <runs>/slam_summary.csv             optional, Muhammad's SLAM-only metrics, one row per robot per run
    costs.csv                           optional, total cost per setup (defaults below = the cost-model Sheet)

Output (<out>/):
    fig_coverage_over_time.png/.pdf     mean coverage with 95% CI, one panel per maze
    fig_target_found.png/.pdf           share of runs that have found the target by time t
    fig_cost_vs_performance.png/.pdf    final coverage against setup cost
    fig_robustness.png/.pdf             baseline vs drift stress vs robot failure (maze_1)
    results_by_maze.csv / .tex          the results table, one row per setup and maze
    results_overall.csv / .tex          the same, pooled over the mazes
    tests.csv                           each swarm vs the expensive robot (Welch t + Mann-Whitney, Holm)
    breakeven.csv                       break-even unit cost per swarm (same formula as the Sheet)
    slam_metrics.csv                    Muhammad's SLAM metrics per setup (if slam_summary.csv exists)
    report.md                           headline numbers in words

Usage:
    python3 analyze.py --runs ~/swarm_ws/runs --out results [--cap 900] [--costs costs.csv]
"""

import argparse
import math
import os
import sys

import numpy as np
import pandas as pd
from scipy import stats

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

# ---------------------------------------------------------------- constants

SETUPS = ['expensive', 'trail_swarm', 'slam_swarm', 'slam_trail_swarm']
SETUP_LABEL = {
    'expensive': 'Expensive robot',
    'trail_swarm': 'Trail swarm',
    'slam_swarm': 'SLAM swarm',
    'slam_trail_swarm': 'SLAM + trails swarm',
}
WORLDS = ['maze_1', 'maze_2', 'maze_3']
MAZE_TITLE = {'maze_1': 'Maze 1: serpentine', 'maze_2': 'Maze 2: rooms', 'maze_3': 'Maze 3: pillars'}
CONDITIONS = ['baseline', 'drift_stress', 'failure']
CONDITION_LABEL = {'baseline': 'Baseline', 'drift_stress': 'Drift stress', 'failure': 'Robot failure'}

# Categorical palette (fixed order, never cycled) + a marker / dash per setup,
# so the lines stay apart in greyscale print and for colour-blind readers.
SERIES_COLOR = {
    'expensive': '#257de0',         # blue
    'trail_swarm': '#f47230',       # orange
    'slam_swarm': '#00b894',        # aqua
    'slam_trail_swarm': '#f2a600',  # yellow
}
SERIES_STYLE = {
    'expensive': dict(marker='o', linestyle='-'),
    'trail_swarm': dict(marker='s', linestyle='--'),
    'slam_swarm': dict(marker='^', linestyle='-.'),
    'slam_trail_swarm': dict(marker='D', linestyle=':'),
}
CONDITION_COLOR = {'baseline': '#257de0', 'drift_stress': '#f47230', 'failure': '#00b894'}
CONDITION_HATCH = {'baseline': '', 'drift_stress': '///', 'failure': '\\\\\\'}
TEXT = '#191919'
TEXT_2 = '#666666'
GRID = '#e6e6e6'

# Default costs = the cost-model Sheet (3-robot swarms), GBP inc VAT.
DEFAULT_COSTS = pd.DataFrame([
    ('expensive', 1, 409.13, 409.13, 0.0),
    ('trail_swarm', 3, 524.94, 118.98, 168.0),
    ('slam_swarm', 3, 817.74, 272.58, 0.0),
    ('slam_trail_swarm', 3, 985.74, 272.58, 168.0),
], columns=['setup', 'num_robots', 'total_cost_gbp', 'unit_cost_gbp', 'server_cost_gbp'])


# ---------------------------------------------------------------- helpers

def mean_ci(values):
    """Mean and 95% CI half-width (t distribution). NaN half-width for n < 2."""
    v = np.asarray([x for x in values if pd.notna(x)], dtype=float)
    n = len(v)
    if n == 0:
        return math.nan, math.nan, 0
    m = float(v.mean())
    if n < 2:
        return m, math.nan, n
    half = float(stats.t.ppf(0.975, n - 1) * v.std(ddof=1) / math.sqrt(n))
    return m, half, n


def fmt(m, h, digits=1):
    if pd.isna(m):
        return '–'
    if pd.isna(h):
        return f'{m:.{digits}f}'
    return f'{m:.{digits}f} ± {h:.{digits}f}'


def condition_of(row):
    if str(row['failure']).strip().lower() not in ('none', '', 'nan'):
        return 'failure'
    if float(row['heading_drift_per_m']) > 0:
        return 'drift_stress'
    return 'baseline'


def as_bool(x):
    return str(x).strip().lower() in ('true', '1', 'yes')


def style_axes(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(TEXT_2)
    ax.tick_params(colors=TEXT_2, labelsize=8)
    ax.xaxis.label.set_color(TEXT)
    ax.yaxis.label.set_color(TEXT)
    ax.title.set_color(TEXT)


def save(fig, out, name):
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(out, f'{name}.{ext}'), dpi=200, bbox_inches='tight')
    plt.close(fig)


# ---------------------------------------------------------------- loading

def load(runs_dir, cap):
    summary_path = os.path.join(runs_dir, 'summary.csv')
    if not os.path.exists(summary_path):
        sys.exit(f'no {summary_path}')
    s = pd.read_csv(summary_path)
    need = ['run_id', 'setup', 'world', 'num_robots', 'seed', 'heading_drift_per_m', 'failure',
            'found', 'time_to_target_s', 'coverage_pct_end', 'coverage_pct_300s',
            'searched_twice_pct_end', 'cpu_pct_per_robot', 'rtf_mean']
    missing = [c for c in need if c not in s.columns]
    if missing:
        sys.exit(f'summary.csv is missing columns: {missing}')
    unknown = sorted(set(s['setup']) - set(SETUPS))
    if unknown:
        print(f'warning: ignoring runs with unknown setup {unknown}')
        s = s[s['setup'].isin(SETUPS)]
    s['found'] = s['found'].map(as_bool)
    s['condition'] = s.apply(condition_of, axis=1)
    dup = s[s.duplicated('run_id', keep='last')]
    if len(dup):
        print(f'warning: {len(dup)} duplicate run_id rows, keeping the last of each')
        s = s.drop_duplicates('run_id', keep='last')

    # time series, put on one 1 s grid from 0 to cap; a run that ended early holds its last value
    grid = np.arange(0, cap + 1)
    series = {}
    for run_id in s['run_id']:
        p = os.path.join(runs_dir, run_id, 'timeseries.csv')
        if not os.path.exists(p):
            print(f'warning: no timeseries for {run_id}')
            continue
        ts = pd.read_csv(p).sort_values('t_sim_s')
        ts = ts[ts['t_sim_s'] <= cap]
        if ts.empty:
            continue
        cov = np.interp(grid, ts['t_sim_s'], ts['coverage_pct'], left=0.0)
        twice = np.interp(grid, ts['t_sim_s'], ts['searched_twice_pct'], left=0.0)
        series[run_id] = (cov, twice)
    return s, series, grid


def load_costs(path):
    if path and os.path.exists(path):
        c = pd.read_csv(path)
        print(f'costs from {path}')
        return c
    return DEFAULT_COSTS.copy()


# ---------------------------------------------------------------- tables

def summarise(df, keys, cap):
    rows = []
    for key, g in df.groupby(keys, sort=False):
        key = key if isinstance(key, tuple) else (key,)
        r = dict(zip(keys, key))
        r['n'] = len(g)
        for col, name, d in [('coverage_pct_300s', 'cov300', 1), ('coverage_pct_end', 'cov_end', 1),
                             ('searched_twice_pct_end', 'twice', 1), ('cpu_pct_per_robot', 'cpu', 1),
                             ('rtf_mean', 'rtf', 2)]:
            m, h, _ = mean_ci(g[col])
            r[f'{name}_mean'], r[f'{name}_ci95'] = m, h
        found = g[g['found']]
        r['found'] = len(found)
        r['found_rate'] = len(found) / len(g) if len(g) else math.nan
        m, h, _ = mean_ci(found['time_to_target_s'])
        r['ttt_found_mean'], r['ttt_found_ci95'] = m, h
        # not found counted as the cap: a conservative mean over every run
        ttt_cap = np.where(g['found'], g['time_to_target_s'], cap)
        m, h, _ = mean_ci(ttt_cap)
        r['ttt_capped_mean'], r['ttt_capped_ci95'] = m, h
        rows.append(r)
    out = pd.DataFrame(rows)
    order = {k: i for i, k in enumerate(SETUPS)}
    out = out.sort_values(keys, key=lambda c: c.map(order) if c.name == 'setup' else c)
    return out


def to_latex(table, keys, path, caption, label):
    head = {'setup': 'Setup', 'world': 'Maze'}
    cols = [head[k] for k in keys] + ['$n$', 'Cov.\\ 300\\,s (\\%)', 'Cov.\\ end (\\%)',
                                      'Found', 'Time to target (s)', 'Twice (\\%)']
    lines = ['\\begin{table}[t]', '\\centering', f'\\caption{{{caption}}}', f'\\label{{{label}}}',
             '\\footnotesize', '\\setlength{\\tabcolsep}{3pt}',
             '\\begin{tabular}{' + 'l' * len(keys) + 'rrrrrr}', '\\toprule', ' & '.join(cols) + ' \\\\', '\\midrule']
    for _, r in table.iterrows():
        cells = []
        for k in keys:
            cells.append(SETUP_LABEL.get(r[k], r[k]) if k == 'setup' else r[k].replace('_', '\\_'))
        cells += [str(int(r['n'])),
                  fmt(r['cov300_mean'], r['cov300_ci95']).replace('±', '$\\pm$'),
                  fmt(r['cov_end_mean'], r['cov_end_ci95']).replace('±', '$\\pm$'),
                  f"{int(r['found'])}/{int(r['n'])}",
                  fmt(r['ttt_found_mean'], r['ttt_found_ci95'], 0).replace('±', '$\\pm$'),
                  fmt(r['twice_mean'], r['twice_ci95']).replace('±', '$\\pm$')]
        lines.append(' & '.join(cells) + ' \\\\')
    lines += ['\\bottomrule', '\\end{tabular}', '\\end{table}']
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def holm(pvals):
    p = np.asarray(pvals, dtype=float)
    order = np.argsort(p)
    adj = np.empty_like(p)
    running = 0.0
    m = len(p)
    for rank, i in enumerate(order):
        running = max(running, min(1.0, (m - rank) * p[i]))
        adj[i] = running
    return adj


def tests(base):
    rows = []
    for world in WORLDS + ['all']:
        d = base if world == 'all' else base[base['world'] == world]
        ref = d[d['setup'] == 'expensive']['coverage_pct_end'].dropna()
        for setup in SETUPS[1:]:
            x = d[d['setup'] == setup]['coverage_pct_end'].dropna()
            if len(x) < 2 or len(ref) < 2:
                continue
            t = stats.ttest_ind(x, ref, equal_var=False)
            u = stats.mannwhitneyu(x, ref, alternative='two-sided')
            rows.append(dict(world=world, setup=setup, metric='coverage_pct_end',
                             mean_diff=x.mean() - ref.mean(), n=len(x), n_ref=len(ref),
                             welch_p=t.pvalue, mannwhitney_p=u.pvalue))
    out = pd.DataFrame(rows)
    if len(out):
        out['welch_p_holm'] = holm(out['welch_p'])
        out['mannwhitney_p_holm'] = holm(out['mannwhitney_p'])
    return out


def breakeven(overall, costs):
    """Same formula as the Sheet: unit cost at which a swarm matches the expensive robot's coverage per pound."""
    perf = overall.set_index('setup')['cov_end_mean']
    c = costs.set_index('setup')
    if 'expensive' not in perf or 'expensive' not in c.index:
        return pd.DataFrame()
    p_e, c_e = perf['expensive'], c.loc['expensive', 'total_cost_gbp']
    rows = []
    for setup in SETUPS:
        if setup not in perf or setup not in c.index:
            continue
        r = c.loc[setup]
        row = dict(setup=setup, num_robots=int(r['num_robots']), performance=perf[setup],
                   total_cost_gbp=r['total_cost_gbp'],
                   performance_per_1000gbp=perf[setup] / r['total_cost_gbp'] * 1000,
                   unit_cost_gbp=r['unit_cost_gbp'])
        if setup != 'expensive':
            be = (perf[setup] / p_e * c_e - r['server_cost_gbp']) / r['num_robots']
            row['breakeven_unit_cost_gbp'] = be
            row['swarm_better_buy'] = bool(r['unit_cost_gbp'] <= be)
        rows.append(row)
    return pd.DataFrame(rows)


# ---------------------------------------------------------------- figures

def fig_coverage(base, series, grid, out):
    fig, axes = plt.subplots(1, 3, figsize=(10, 2.55), sharey=True)
    legend_handles = {}
    for ax, world in zip(axes, WORLDS):
        for setup in SETUPS:
            ids = base[(base['world'] == world) & (base['setup'] == setup)]['run_id']
            curves = np.array([series[i][0] for i in ids if i in series])
            if len(curves) == 0:
                continue
            m = curves.mean(axis=0)
            n = len(curves)
            if n > 1:
                h = stats.t.ppf(0.975, n - 1) * curves.std(axis=0, ddof=1) / math.sqrt(n)
                ax.fill_between(grid / 60, m - h, m + h, color=SERIES_COLOR[setup], alpha=0.15, linewidth=0)
            st = SERIES_STYLE[setup]
            line, = ax.plot(grid / 60, m, color=SERIES_COLOR[setup], linewidth=2, linestyle=st['linestyle'],
                            marker=st['marker'], markevery=max(1, len(grid) // 6), markersize=5,
                            markeredgecolor='white', markeredgewidth=1)
            legend_handles.setdefault(setup, line)
        ax.set_title(MAZE_TITLE.get(world, world), fontsize=10)
        ax.set_xlabel('Sim time (min)', fontsize=9)
        ax.set_ylim(0, 100)
        ax.set_xlim(0, grid[-1] / 60)
        style_axes(ax)
    axes[0].set_ylabel('Floor covered (%)', fontsize=9)
    order = [s for s in SETUPS if s in legend_handles]
    fig.legend([legend_handles[s] for s in order], [SETUP_LABEL[s] for s in order], loc='lower center',
               ncol=4, frameon=False, fontsize=8, bbox_to_anchor=(0.5, -0.06))
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    save(fig, out, 'fig_coverage_over_time')


def fig_found(base, grid, out, cap):
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.3), sharey=True)
    for ax, world in zip(axes, WORLDS):
        for setup in SETUPS:
            g = base[(base['world'] == world) & (base['setup'] == setup)]
            if g.empty:
                continue
            t = np.where(g['found'], g['time_to_target_s'], np.inf)
            share = [(t <= x).mean() * 100 for x in grid]
            st = SERIES_STYLE[setup]
            ax.step(grid / 60, share, where='post', color=SERIES_COLOR[setup], linewidth=2,
                    linestyle=st['linestyle'], label=SETUP_LABEL[setup])
            ax.plot([grid[-1] / 60], [share[-1]], marker=st['marker'], color=SERIES_COLOR[setup],
                    markersize=6, markeredgecolor='white', markeredgewidth=1)
        ax.set_title(MAZE_TITLE.get(world, world), fontsize=10)
        ax.set_xlabel('Sim time (min)', fontsize=9)
        ax.set_ylim(0, 105)
        ax.set_xlim(0, cap / 60)
        style_axes(ax)
    axes[0].set_ylabel('Runs that found the target (%)', fontsize=9)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=4, frameon=False, fontsize=8,
               bbox_to_anchor=(0.5, -0.06))
    fig.suptitle(f'Time to find the casualty marker (runs end at {cap / 60:.0f} min)', fontsize=10, color=TEXT, y=1.0)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    save(fig, out, 'fig_target_found')


def fig_cost(overall, costs, out):
    d = overall.merge(costs, on='setup')
    if d.empty:
        return
    fig, ax = plt.subplots(figsize=(5, 3.4))
    for _, r in d.iterrows():
        s = r['setup']
        ax.errorbar(r['total_cost_gbp'], r['cov_end_mean'],
                    yerr=None if pd.isna(r['cov_end_ci95']) else r['cov_end_ci95'],
                    fmt=SERIES_STYLE[s]['marker'], color=SERIES_COLOR[s], markersize=8, capsize=4,
                    elinewidth=1.5, markeredgecolor='white', markeredgewidth=1, label=SETUP_LABEL[s])
        ax.annotate(SETUP_LABEL[s], (r['total_cost_gbp'], r['cov_end_mean']), textcoords='offset points',
                    xytext=(8, -3), fontsize=8, color=TEXT)
    ax.set_xlabel('Setup cost (£, 3-robot swarms)', fontsize=9)
    ax.set_ylabel('Floor covered at the end (%)', fontsize=9)
    ax.set_xlim(0, d['total_cost_gbp'].max() * 1.35)
    ax.set_ylim(0, 100)
    ax.set_title('Exploration against cost (mean ± 95% CI, all mazes)', fontsize=10)
    style_axes(ax)
    fig.tight_layout()
    save(fig, out, 'fig_cost_vs_performance')


def fig_robustness(runs, out):
    d = runs[runs['world'] == 'maze_1']
    present = [c for c in CONDITIONS if c in set(d['condition'])]
    if len(present) < 2:
        return
    fig, ax = plt.subplots(figsize=(6, 3.4))
    width = 0.8 / len(present)
    x = np.arange(len(SETUPS))
    for k, cond in enumerate(present):
        ms, hs = [], []
        for setup in SETUPS:
            m, h, _ = mean_ci(d[(d['setup'] == setup) & (d['condition'] == cond)]['coverage_pct_end'])
            ms.append(m)
            hs.append(0 if pd.isna(h) else h)
        ax.bar(x + (k - (len(present) - 1) / 2) * width, ms, width * 0.92, yerr=hs, capsize=3,
               color=CONDITION_COLOR[cond], hatch=CONDITION_HATCH[cond], edgecolor='white', linewidth=0,
               error_kw=dict(elinewidth=1, ecolor=TEXT_2), label=CONDITION_LABEL[cond])
    ax.set_xticks(x)
    ax.set_xticklabels([SETUP_LABEL[s].replace(' swarm', '\nswarm') for s in SETUPS], fontsize=8)
    ax.set_ylabel('Floor covered at the end (%)', fontsize=9)
    ax.set_ylim(0, 100)
    ax.set_title('Robustness on maze 1 (mean ± 95% CI)', fontsize=10)
    style_axes(ax)
    ax.legend(frameon=False, fontsize=8, ncol=len(present), loc='upper center', bbox_to_anchor=(0.5, -0.18))
    fig.tight_layout()
    save(fig, out, 'fig_robustness')


# ---------------------------------------------------------------- report

def report(out, overall, by_maze, tst, be, runs, cap):
    L = ['# Results summary (auto-generated by analyze.py)', '',
         f'Runs: {len(runs)} in total, {int((runs["condition"] == "baseline").sum())} baseline. '
         f'Each run is capped at {cap / 60:.0f} min sim time; time to target counts the first target_detected.', '',
         '## Pooled over the mazes (baseline runs)', '',
         '| Setup | n | Coverage at 300 s (%) | Coverage at end (%) | Found | Time to target, found runs (s) | Searched twice (%) | CPU per robot (% core) | RTF |',
         '|---|---|---|---|---|---|---|---|---|']
    for _, r in overall.iterrows():
        L.append(f"| {SETUP_LABEL[r['setup']]} | {int(r['n'])} | {fmt(r['cov300_mean'], r['cov300_ci95'])} | "
                 f"{fmt(r['cov_end_mean'], r['cov_end_ci95'])} | {int(r['found'])}/{int(r['n'])} | "
                 f"{fmt(r['ttt_found_mean'], r['ttt_found_ci95'], 0)} | {fmt(r['twice_mean'], r['twice_ci95'])} | "
                 f"{fmt(r['cpu_mean'], r['cpu_ci95'])} | {fmt(r['rtf_mean'], r['rtf_ci95'], 2)} |")
    if len(tst):
        L += ['', '## Each swarm vs the expensive robot (final coverage, Holm-corrected)', '',
              '| Maze | Setup | Mean difference (pp) | Welch p (Holm) | Mann-Whitney p (Holm) |', '|---|---|---|---|---|']
        for _, r in tst.iterrows():
            L.append(f"| {r['world']} | {SETUP_LABEL[r['setup']]} | {r['mean_diff']:+.1f} | "
                     f"{r['welch_p_holm']:.3g} | {r['mannwhitney_p_holm']:.3g} |")
    if len(be):
        L += ['', '## Break-even (final coverage per £, vs the expensive robot)', '',
              '| Setup | Performance per £1000 | Unit cost (£) | Break-even unit cost (£) | Better buy? |', '|---|---|---|---|---|']
        for _, r in be.iterrows():
            b = r.get('breakeven_unit_cost_gbp', math.nan)
            better = r.get('swarm_better_buy', None)
            L.append(f"| {SETUP_LABEL[r['setup']]} | {r['performance_per_1000gbp']:.1f} | {r['unit_cost_gbp']:.2f} | "
                     f"{'–' if pd.isna(b) else f'{b:.2f}'} | {'–' if better is None or pd.isna(better) else ('yes' if better else 'no')} |")
    with open(os.path.join(out, 'report.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', default=os.path.expanduser('~/swarm_ws/runs'))
    ap.add_argument('--out', default='results')
    ap.add_argument('--cap', type=float, default=900, help='trial length in sim seconds (default 900)')
    ap.add_argument('--costs', default=None, help='costs.csv (default: the cost-model Sheet values)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    runs, series, grid = load(a.runs, int(a.cap))
    costs = load_costs(a.costs)
    base = runs[(runs['condition'] == 'baseline') & (runs['num_robots'].isin([1, 3]))]
    print(f'{len(runs)} runs, {len(base)} baseline, {len(series)} time series')
    print(base.groupby(['setup', 'world']).size().unstack(fill_value=0).reindex(SETUPS).to_string())

    by_maze = summarise(base, ['setup', 'world'], a.cap)
    overall = summarise(base, ['setup'], a.cap)
    by_maze.to_csv(os.path.join(a.out, 'results_by_maze.csv'), index=False)
    overall.to_csv(os.path.join(a.out, 'results_overall.csv'), index=False)
    to_latex(by_maze, ['setup', 'world'], os.path.join(a.out, 'results_by_maze.tex'),
             'Results per maze (mean $\\pm$ 95\\% CI)', 'tab:results_by_maze')
    to_latex(overall, ['setup'], os.path.join(a.out, 'results_overall.tex'),
             'Results pooled over the three mazes (mean $\\pm$ 95\\% CI)', 'tab:results')

    tst = tests(base)
    tst.to_csv(os.path.join(a.out, 'tests.csv'), index=False)
    be = breakeven(overall, costs)
    be.to_csv(os.path.join(a.out, 'breakeven.csv'), index=False)

    slam_path = os.path.join(a.runs, 'slam_summary.csv')
    if os.path.exists(slam_path):
        sl = pd.read_csv(slam_path).merge(runs[['run_id', 'setup', 'world', 'condition']], on='run_id',
                                          how='left', suffixes=('_slam', ''))
        cols = [c for c in ['map_coverage_pct', 'max_corr_xy_m', 'goals_succeeded', 'slam_cpu_pct', 'nav2_cpu_pct']
                if c in sl.columns]
        sl[sl['condition'] == 'baseline'].groupby(['setup', 'world'])[cols].agg(['mean', 'std', 'count']) \
            .to_csv(os.path.join(a.out, 'slam_metrics.csv'))

    fig_coverage(base, series, grid, a.out)
    fig_found(base, grid, a.out, a.cap)
    fig_cost(overall, costs, a.out)
    fig_robustness(runs[runs['num_robots'].isin([1, 3])], a.out)
    report(a.out, overall, by_maze, tst, be, runs, a.cap)
    print(f'done: {a.out}/')


if __name__ == '__main__':
    main()
