import os
import sys

from moveit_configs_utils import MoveItConfigsBuilder

# Use this package's launch helpers (adds use_rviz_sim / use_isaac_sim) instead of
# requiring the stock moveit_configs_utils/launches.py to be overwritten.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from jaka_kargo_launches import generate_spawn_controllers_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("jaka_kargo", package_name="jaka_kargo_moveit_config").to_moveit_configs()
    return generate_spawn_controllers_launch(moveit_config)
