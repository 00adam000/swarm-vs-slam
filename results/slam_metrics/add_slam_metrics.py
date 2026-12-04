"""Adds an optional slam_metrics logger (Muhammad's node, read-only) to experiment.launch.py.
Default off, so the frozen behaviour is unchanged unless slam_metrics:=true is passed."""
import os, sys
p = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/swarm_ws/src/swarm_experiments/launch/experiment.launch.py')
s = open(p).read()
if 'slam_metrics' in s:
    sys.exit('already patched')
a = """        actions.append(logger)
"""
b = """        actions.append(logger)
        if uses_slam and as_bool(arg('slam_metrics')):
            # read-only SLAM correction / map logger (swarm_slam, Muhammad); does not change robot behaviour
            actions.append(Node(
                package='swarm_slam', executable='slam_metrics', output='screen',
                parameters=[{'use_sim_time': True, 'run_id': run_id, 'num_robots': num, 'maze': world,
                             'output': os.path.join(os.path.expanduser(arg('runs_dir')), run_id,
                                                    'slam_metrics.csv')}]))
"""
assert s.count(a) == 1, 'anchor 1 not found'
s = s.replace(a, b)
a2 = """        DeclareLaunchArgument('run_id', default_value='',"""
b2 = """        DeclareLaunchArgument('slam_metrics', default_value='false',
                              description='also run swarm_slam slam_metrics (max_corr_xy_m etc.) for SLAM setups'),
        DeclareLaunchArgument('run_id', default_value='',"""
assert s.count(a2) == 1, 'anchor 2 not found'
s = s.replace(a2, b2)
open(p, 'w').write(s)
print('PATCHED', p)
