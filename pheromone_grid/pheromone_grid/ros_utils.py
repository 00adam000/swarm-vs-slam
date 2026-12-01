"""Small ROS helpers shared by this package's nodes."""

from rclpy.node import Node
from rclpy.parameter import Parameter


def apply_default_use_sim_time(node: Node, default: bool = True) -> None:
    """Make ``use_sim_time`` default to ``default`` unless it was given.

    rclpy declares ``use_sim_time`` itself, with a default of False. Passing
    a constructor override would beat YAML and command-line values, so
    instead this checks whether the user supplied the parameter (in a params
    file, with ``-p``, or from a launch file) and sets it only if they did
    not. Setting it through ``set_parameters`` makes rclpy's TimeSource
    switch the node clock to /clock as normal.

    Note: this reads rclpy's ``_parameter_overrides`` attribute (present in
    Jazzy). If it is ever missing, the default is simply applied.
    """
    overrides = getattr(node, '_parameter_overrides', {})
    if 'use_sim_time' in overrides:
        return  # the user chose; respect it (true or false)
    node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL,
                                   default)])
