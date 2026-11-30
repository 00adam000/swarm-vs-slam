#turns the per-trial coverage CSVs from run_tuning.sh into one markdown table, mean and spread over the seeds for each setting and robot count
#usage: python3 summarise.py OUT_DIR, plain python with no ROS or numpy so it runs on the host
#optional: python3 summarise.py OUT_DIR CUT_SECONDS, every trial is cut at the same sim time (180 s by default) so short and long runs compare fairly
import csv
import glob
import os
import re
import statistics
import sys


#reads one trial: coverage at 120 s, 300 s and the end, first second it reached 25%, and searched twice at the end
def read_trial(path, cut):
    with open(path) as f:
        rows = [(int(r['t']), float(r['coverage_pct']), float(r['twice_pct'])) for r in csv.DictReader(f)]
    #rows after the cut are dropped, so the end values below are the values at the cut
    rows = [row for row in rows if row[0] <= cut]
    if not rows:
        return None

    def at(sec):
        return next((c for t, c, _ in rows if t >= sec), rows[-1][1])

    #15% because most 3 robot runs are only near 20% at 180 s, so 25% would be never for almost all of them
    reach15 = next((t for t, c, _ in rows if c >= 15.0), None)
    return {'c60': at(60), 'c120': at(120), 'end': rows[-1][1], 't15': reach15,
            'twice': rows[-1][2], 'length': rows[-1][0]}


#mean plus or minus the sample standard deviation, the spread is 0 with a single seed
def fmt(values, unit=''):
    if not values:
        return '—'
    spread = statistics.stdev(values) if len(values) > 1 else 0.0
    return f'{statistics.mean(values):.1f} ± {spread:.1f}{unit}'


def main():
    out = sys.argv[1]
    cut = int(sys.argv[2]) if len(sys.argv) > 2 else 180
    groups = {}
    for path in sorted(glob.glob(os.path.join(out, '*_r*_s*.csv'))):
        match = re.match(r'(.+)_r(\d+)_s(\d+)\.csv$', os.path.basename(path))
        trial = read_trial(path, cut)
        #only trials whose real-time factor passed the check count
        try:
            ok = open(path[:-4] + '.rtf').read().startswith('valid')
        except OSError:
            ok = False
        if match and trial and ok:
            groups.setdefault((int(match.group(2)), match.group(1)), []).append(trial)

    print(f'| robots | setting | seeds | coverage 60 s % | coverage 120 s % | coverage {cut} s % | time to 15 % (s) | searched twice at {cut} s % |')
    print('|---|---|---|---|---|---|---|---|')
    for (robots, name), trials in sorted(groups.items()):
        t15 = [t['t15'] for t in trials if t['t15'] is not None]
        #a seed that never reached 25% is left out of the mean and counted in brackets instead
        missed = len(trials) - len(t15)
        t15_text = fmt(t15) + (f' ({missed} never)' if missed else '')
        print(f'| {robots} | {name} | {len(trials)} | {fmt([t["c60"] for t in trials])} | '
              f'{fmt([t["c120"] for t in trials])} | {fmt([t["end"] for t in trials])} | '
              f'{t15_text} | {fmt([t["twice"] for t in trials])} |')


if __name__ == '__main__':
    main()
