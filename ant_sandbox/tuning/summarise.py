#turns the per-trial coverage CSVs from run_tuning.sh into one markdown table, mean and spread over the seeds for each setting and robot count
#usage: python3 summarise.py OUT_DIR, plain python with no ROS or numpy so it runs on the host
import csv
import glob
import os
import re
import statistics
import sys


#reads one trial: coverage at 120 s, 300 s and the end, first second it reached 25%, and searched twice at the end
def read_trial(path):
    with open(path) as f:
        rows = [(int(r['t']), float(r['coverage_pct']), float(r['twice_pct'])) for r in csv.DictReader(f)]
    if not rows:
        return None

    def at(sec):
        return next((c for t, c, _ in rows if t >= sec), rows[-1][1])

    reach25 = next((t for t, c, _ in rows if c >= 25.0), None)
    return {'c120': at(120), 'c300': at(300), 'end': rows[-1][1], 't25': reach25,
            'twice': rows[-1][2], 'length': rows[-1][0]}


#mean plus or minus the sample standard deviation, the spread is 0 with a single seed
def fmt(values, unit=''):
    if not values:
        return '—'
    spread = statistics.stdev(values) if len(values) > 1 else 0.0
    return f'{statistics.mean(values):.1f} ± {spread:.1f}{unit}'


def main():
    out = sys.argv[1]
    groups = {}
    for path in sorted(glob.glob(os.path.join(out, '*_r*_s*.csv'))):
        match = re.match(r'(.+)_r(\d+)_s(\d+)\.csv$', os.path.basename(path))
        trial = read_trial(path)
        if match and trial:
            groups.setdefault((int(match.group(2)), match.group(1)), []).append(trial)

    print('| robots | setting | seeds | coverage 120 s % | coverage 300 s % | coverage 400 s (end) % | time to 25 % (s) | searched twice % |')
    print('|---|---|---|---|---|---|---|---|')
    for (robots, name), trials in sorted(groups.items()):
        t25 = [t['t25'] for t in trials if t['t25'] is not None]
        #a seed that never reached 25% is left out of the mean and counted in brackets instead
        missed = len(trials) - len(t25)
        t25_text = fmt(t25) + (f' ({missed} never)' if missed else '')
        print(f'| {robots} | {name} | {len(trials)} | {fmt([t["c120"] for t in trials])} | '
              f'{fmt([t["c300"] for t in trials])} | {fmt([t["end"] for t in trials])} | '
              f'{t25_text} | {fmt([t["twice"] for t in trials])} |')


if __name__ == '__main__':
    main()
