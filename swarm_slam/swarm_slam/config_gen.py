"""Per-robot parameter files for swarm_slam.

The shared base files in config/ hold the settings that are THE SAME for every
robot. This module makes one copy per robot by filling in the placeholders:

    <ns>               robot namespace, e.g. robot_1
    <odom_frame>       odometry frame name inside the robot, e.g. odom or odom_drift
                       (the files use it as <ns>/<odom_frame>, e.g. robot_1/odom)
    <odom_topic>       odometry topic inside the namespace, e.g. odom or odom_drift
    <lidar_range>      lidar max range in m (launch argument lidar_range)
    <obstacle_range>   costmap marking range = lidar_range - OBSTACLE_MARGIN
    <max_linear_vel>   top forward speed in m/s (launch argument max_linear_vel)
    <max_angular_vel>  top turning speed in rad/s (launch argument max_angular_vel)

and then putting /<ns>/ in front of every node name, so that (for example)
robot_1's controller_server only reads the block for /robot_1/controller_server.

No ROS imports here, so this file can be read and tested without ROS.
"""

import os
import re

import yaml

# Lidar hits closer than this to the max range are not marked as obstacles in
# the costmaps: a reading right at max range usually means "the beam hit nothing".
OBSTACLE_MARGIN = 0.1  # m

# Any "<word>" left in a file after filling in = a placeholder we forgot to give.
_PLACEHOLDER = re.compile(r'<[a-z_]+>')


def robot_names(n):
    """Team simulator names: robot_1 .. robot_n (numbering starts at 1, not 0)."""
    return [f'robot_{i}' for i in range(1, n + 1)]


def _fill(config_dir, filename, values):
    """Read a base YAML file as text, replace each <key> by its value, parse it."""
    with open(os.path.join(config_dir, filename), 'r') as f:
        text = f.read()
    for key, val in values.items():
        text = text.replace(f'<{key}>', str(val))
    left = _PLACEHOLDER.findall(text)
    if left:
        raise ValueError(f'{filename}: no value given for {sorted(set(left))}')
    return yaml.safe_load(text)


def _set_use_sim_time(data, use_sim_time):
    """Add use_sim_time to every node block, including the nested costmap blocks."""
    for val in data.values():
        blocks = [val] if 'ros__parameters' in val else list(val.values())
        for block in blocks:
            block['ros__parameters']['use_sim_time'] = use_sim_time


def _qualify(ns, data):
    """Turn {'controller_server': {...}, 'local_costmap': {'local_costmap': {...}}}
    into {'/ns/controller_server': {...}, '/ns/local_costmap/local_costmap': {...}}.

    Full node names make each block apply to exactly one node of one robot.
    """
    out = {}
    for key, val in data.items():
        if 'ros__parameters' in val:
            out[f'/{ns}/{key}'] = val
        else:
            for sub, subval in val.items():
                out[f'/{ns}/{key}/{sub}'] = subval
    return out


def slam_params(config_dir, ns, lidar_range, odom_frame='odom', use_sim_time=True):
    """slam_toolbox parameters for one robot."""
    data = _fill(config_dir, 'slam_toolbox_base.yaml', {
        'ns': ns,
        'odom_frame': odom_frame,
        'lidar_range': float(lidar_range),
    })
    _set_use_sim_time(data, use_sim_time)
    return _qualify(ns, data)


def nav2_params(config_dir, ns, lidar_range, max_linear_vel, max_angular_vel,
                odom_frame='odom', odom_topic='odom', use_sim_time=True):
    """Nav2 parameters (all servers + costmaps + lifecycle manager) for one robot."""
    data = _fill(config_dir, 'nav2_base.yaml', {
        'ns': ns,
        'odom_frame': odom_frame,
        'odom_topic': odom_topic,
        'lidar_range': float(lidar_range),
        'obstacle_range': round(float(lidar_range) - OBSTACLE_MARGIN, 3),
        'max_linear_vel': float(max_linear_vel),
        'max_angular_vel': float(max_angular_vel),
    })
    _set_use_sim_time(data, use_sim_time)
    return _qualify(ns, data)


def write_yaml(path, data):
    """Write a parameter dict to a YAML file and return the path."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return path
