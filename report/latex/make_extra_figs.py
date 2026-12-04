"""Extra report figures: system architecture (Fig. arch) and explorer fix before/after (Fig. fix)."""
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

plt.rcParams.update({'font.family': 'Inter', 'font.size': 7, 'pdf.fonttype': 42})
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'
ANT, SLAM, SHARED, SIM = '#f47230', '#00b894', '#f2a600', '#257de0'


def box(ax, x, y, w, h, title, sub=None, color=TEXT2, fill='white'):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.02,rounding_size=0.08',
                                linewidth=1.0, edgecolor=color, facecolor=fill))
    if sub:
        ax.text(x + w / 2, y + h * 0.63, title, ha='center', va='center', color=TEXT, fontweight='semibold')
        ax.text(x + w / 2, y + h * 0.3, sub, ha='center', va='center', color=TEXT2, fontsize=5.6, linespacing=1.2)
    else:
        ax.text(x + w / 2, y + h / 2, title, ha='center', va='center', color=TEXT, fontweight='semibold')


def arrow(ax, p, q, label=None, color=TEXT2, ls='-', lpos=0.5, loff=(0.08, 0), ha='left'):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle='-|>', mutation_scale=7, linewidth=0.9, color=color,
                                 linestyle=ls, shrinkA=1, shrinkB=1))
    if label:
        x = p[0] + (q[0] - p[0]) * lpos + loff[0]
        y = p[1] + (q[1] - p[1]) * lpos + loff[1]
        ax.text(x, y, label, ha=ha, va='center', color=TEXT2, fontsize=5.8)


def architecture(path):
    fig, ax = plt.subplots(figsize=(7.1, 2.25))
    ax.set_xlim(0, 21); ax.set_ylim(-0.05, 6.9); ax.axis('off')

    def elbow(p, q, col, first='h', ls='-', lw=0.9):
        mid = (q[0], p[1]) if first == 'h' else (p[0], q[1])
        ax.plot([p[0], mid[0]], [p[1], mid[1]], color=col, linewidth=lw, linestyle=ls)
        ax.add_patch(FancyArrowPatch(mid, q, arrowstyle='-|>', mutation_scale=7, linewidth=lw, color=col,
                                     linestyle=ls, shrinkA=0, shrinkB=1))

    def lab(x, y, t, ha='left'):
        ax.text(x, y, t, ha=ha, va='center', color=TEXT2, fontsize=5.8)

    # simulator
    ax.add_patch(FancyBboxPatch((0.05, 0.2), 2.6, 6.2, boxstyle='round,pad=0.02,rounding_size=0.08',
                                linewidth=1.0, edgecolor=SIM, facecolor='white'))
    ax.text(1.35, 5.2, 'Gazebo', ha='center', va='center', color=TEXT, fontweight='semibold')
    ax.text(1.35, 3.4, 'maze world\nlidar /scan\n(3.5 m or 12 m)\nwheel /odom', ha='center', va='center',
            color=TEXT2, fontsize=6, linespacing=1.45)
    # robot frames, titles outside the frames
    for x0, y0, w, h, col, name in [(3.7, 3.65, 10.6, 2.75, ANT, 'Ant robot, setup 2 (\u00d7 N)'),
                                   (3.7, 0.05, 13.9, 2.75, SLAM, 'SLAM robot, setups 1, 3, 4 (\u00d7 N)')]:
        ax.add_patch(FancyBboxPatch((x0, y0), w, h, boxstyle='round,pad=0.02,rounding_size=0.1',
                                    linewidth=0.9, edgecolor=col, facecolor='none', linestyle=(0, (3, 2))))
        ax.text(x0 + 0.1, y0 + h + 0.28, name, ha='left', va='center', color=col, fontweight='semibold',
                fontsize=6.5)
    # ant row
    box(ax, 4.4, 3.95, 3.2, 1.35, 'odom_drift', 'seeded noise', ANT)
    box(ax, 8.9, 3.95, 4.9, 1.75, 'ant_controller', '10 Hz, no map: avoid walls,\nwander, steer to less scent', ANT)
    ax.add_patch(FancyArrowPatch((7.6, 4.6), (8.9, 4.6), arrowstyle='-|>', mutation_scale=7, linewidth=0.9,
                                 color=TEXT2, shrinkA=0, shrinkB=1))
    lab(7.75, 4.85, 'pose')
    # slam row
    box(ax, 4.4, 0.35, 3.3, 1.35, 'odom_drift_tf', 'drift into TF tree', SLAM)
    box(ax, 8.5, 0.35, 3.1, 1.35, 'slam_toolbox', 'private map', SLAM)
    box(ax, 12.4, 0.35, 3.3, 1.35, 'frontier explorer', 'score S, goal +1 m', SLAM)
    box(ax, 16.2, 0.35, 1.1, 1.35, 'Nav2', None, SLAM)
    for a, b in [(7.7, 8.5), (11.6, 12.4), (15.7, 16.2)]:
        ax.add_patch(FancyArrowPatch((a, 1.02), (b, 1.02), arrowstyle='-|>', mutation_scale=7, linewidth=0.9,
                                     color=TEXT2, shrinkA=0, shrinkB=1))
    # simulator -> robots
    ax.add_patch(FancyArrowPatch((2.65, 4.6), (4.4, 4.6), arrowstyle='-|>', mutation_scale=7, linewidth=0.9,
                                 color=TEXT2, shrinkA=0, shrinkB=1))
    lab(2.85, 4.85, '/odom')
    elbow((2.65, 6.0), (11.35, 5.7), TEXT2)
    lab(4.0, 6.18, '/scan')
    ax.add_patch(FancyArrowPatch((2.65, 1.02), (4.4, 1.02), arrowstyle='-|>', mutation_scale=7, linewidth=0.9,
                                 color=TEXT2, shrinkA=0, shrinkB=1))
    lab(2.85, 1.27, '/odom')
    elbow((2.65, 2.3), (10.05, 1.7), TEXT2)
    lab(4.0, 2.48, '/scan')
    # shared grid server
    box(ax, 15.3, 3.15, 5.6, 1.45, 'Pheromone grid server', 'shared, nest frame, 88 \u00d7 88 cells',
        SHARED, fill='#fff8e6')
    elbow((13.8, 5.25), (17.0, 4.6), ANT)
    lab(14.45, 5.45, 'deposit (x, y)')
    elbow((15.3, 3.85), (12.9, 3.95), ANT)
    lab(13.3, 3.55, 'scent')
    ax.add_patch(FancyArrowPatch((14.6, 1.7), (16.4, 3.15), arrowstyle='-|>', mutation_scale=7, linewidth=0.9,
                                 color=SLAM, linestyle=(0, (2, 1.5)), shrinkA=0, shrinkB=1))
    lab(11.9, 2.35, 'deposit (x, y), setup 4')
    ax.add_patch(FancyArrowPatch((19.2, 3.15), (15.6, 1.7), arrowstyle='-|>', mutation_scale=7, linewidth=0.9,
                                 color=SLAM, linestyle=(0, (2, 1.5)), shrinkA=0, shrinkB=1))
    lab(17.9, 2.15, 'scent P, setup 4')
    fig.savefig(path, bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)


def fix_figure(path, patched_csv):
    # unpatched run (slam_swarm, maze 1, seed 0), coverage logged on the VM every 100 s
    before = [(0, 1.83), (100, 10.17), (200, 15.86), (300, 18.52), (400, 20.49), (500, 20.50), (600, 20.50),
              (700, 20.50), (800, 20.50), (900, 20.50)]
    after = [(float(r['t_sim_s']), float(r['coverage_pct'])) for r in csv.DictReader(open(patched_csv))]
    fig, ax = plt.subplots(figsize=(3.3, 1.2))
    ax.plot([t / 60 for t, _ in before], [c for _, c in before], color=TEXT2, linewidth=2, linestyle=(0, (4, 2)),
            label='goal at frontier (original)')
    ax.plot([t / 60 for t, _ in after], [c for _, c in after], color=SLAM, linewidth=2, label='goal 1 m past frontier')
    ax.annotate('"no reachable frontiers"', xy=(8.0, 20.5), xytext=(8.6, 36), fontsize=6, color=TEXT2,
                arrowprops=dict(arrowstyle='-', color=TEXT2, linewidth=0.7))
    ax.text(15.1, 80.8, '80.8%', va='center', fontsize=6.5, color=TEXT)
    ax.text(15.1, 20.5, '20.5%', va='center', fontsize=6.5, color=TEXT)
    ax.set_xlim(0, 15); ax.set_ylim(0, 100)
    ax.set_xlabel('Sim time (min)', fontsize=7); ax.set_ylabel('Floor covered (%)', fontsize=7)
    ax.grid(True, color=GRID, linewidth=0.7)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(TEXT2)
    ax.tick_params(colors=TEXT2, labelsize=6.5)
    ax.legend(loc='upper left', fontsize=6, frameon=False)
    fig.savefig(path, bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)


if __name__ == '__main__':
    import sys
    architecture('fig_architecture.pdf')
    fix_figure('fig_explorer_fix.pdf', sys.argv[1])


def cost_figure(path, overall_csv, costs_csv, n5=(762.9, 76.1, 10.2)):
    """Coverage against cost, with the expensive robot's coverage-per-pound line (points above it beat it)."""
    ov = {r['setup']: r for r in csv.DictReader(open(overall_csv))}
    co = {r['setup']: r for r in csv.DictReader(open(costs_csv))}
    col = {'expensive': '#257de0', 'trail_swarm': '#f47230', 'slam_swarm': '#00b894', 'slam_trail_swarm': '#f2a600'}
    mk = {'expensive': 'o', 'trail_swarm': 's', 'slam_swarm': '^', 'slam_trail_swarm': 'D'}
    lab = {'expensive': ('Expensive robot', (-6, 0), 'right'), 'trail_swarm': ('Trail swarm (3)', (-6, 0), 'right'),
           'slam_swarm': ('SLAM swarm', (9, -9), 'left'), 'slam_trail_swarm': ('SLAM + trails', (7, 0), 'left')}
    fig, ax = plt.subplots(figsize=(3.4, 2.05))
    e = ov['expensive']; slope = float(e['cov_end_mean']) / float(co['expensive']['total_cost_gbp'])
    ax.plot([0, 1200], [0, 1200 * slope], color=TEXT2, linewidth=0.8, linestyle=(0, (3, 2)))
    ax.text(640, 96, 'same coverage per £\nas the expensive robot', fontsize=5.6, color=TEXT2,
            ha='right', va='top')
    for s in ['expensive', 'trail_swarm', 'slam_swarm', 'slam_trail_swarm']:
        x = float(co[s]['total_cost_gbp']); y = float(ov[s]['cov_end_mean']); ci = float(ov[s]['cov_end_ci95'])
        ax.errorbar(x, y, yerr=ci, fmt=mk[s], color=col[s], markersize=5, capsize=2.5, elinewidth=1.1,
                    markeredgecolor='white', markeredgewidth=0.6)
        t, off, ha = lab[s]
        ax.annotate(t, (x, y), textcoords='offset points', xytext=off, fontsize=6, color=TEXT, ha=ha, va='center')
    x, y, ci = n5
    ax.errorbar(x, y, yerr=ci, fmt='s', color=col['trail_swarm'], markerfacecolor='white', markersize=5,
                capsize=2.5, elinewidth=1.1)
    ax.annotate('Trail swarm (5)', (x, y), textcoords='offset points', xytext=(7, 0), fontsize=6, color=TEXT,
                ha='left', va='center')
    ax.set_xlim(0, 1200); ax.set_ylim(0, 100)
    ax.set_xlabel('Setup cost (£)', fontsize=7); ax.set_ylabel('Floor covered at 900 s (%)', fontsize=7)
    ax.grid(True, color=GRID, linewidth=0.6)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    for sp in ('left', 'bottom'):
        ax.spines[sp].set_color(TEXT2)
    ax.tick_params(colors=TEXT2, labelsize=6.5)
    fig.savefig(path, bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)


def maze_figure(path, make_mazes_dir):
    """Top views of the three mazes: walls, nest pad with the five start poses, target."""
    import sys, math
    from matplotlib.patches import Rectangle
    from matplotlib.transforms import Affine2D
    sys.path.insert(0, make_mazes_dir)
    import make_mazes as mm
    titles = {'maze_1': '1 Serpentine', 'maze_2': '2 Rooms', 'maze_3': '3 Pillars'}
    fig, axes = plt.subplots(1, 3, figsize=(3.45, 1.32))
    for ax, (name, spec) in zip(axes, mm.MAZES.items()):
        ax.add_patch(Rectangle((-9.3, -9.8), 1.6, 3.2, color='#9fd8a0'))
        for cx, cy, L, T, yaw in mm.wall_boxes(spec['walls']):
            r = Rectangle((-L / 2, -T / 2), L, T, color='#444444')
            r.set_transform(Affine2D().rotate(yaw).translate(cx, cy) + ax.transData)
            ax.add_patch(r)
        for y in (-9.2, -8.7, -8.2, -7.7, -7.2):  # 5 start poses on the pad
            ax.plot(-8.5, y, 'o', color=SIM, ms=1.6)
        tx, ty = spec['default_target']
        ax.plot(tx, ty, '*', color='#d03030', ms=6)
        ax.set_title(titles[name], fontsize=6.5, pad=2)
        ax.set_xlim(-10.4, 10.4); ax.set_ylim(-10.4, 10.4); ax.set_aspect('equal')
        ax.set_xticks([]); ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_visible(False)
    fig.subplots_adjust(wspace=0.08, left=0.01, right=0.99, top=0.88, bottom=0.01)
    fig.savefig(path, bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)
