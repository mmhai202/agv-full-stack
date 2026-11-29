"""Check installed launch assets and mode selection without running Gazebo."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest
import xacro


@pytest.fixture(autouse=True)
def launch_logs(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))


def load_launch_module():
    path = Path(get_package_share_directory('agv_main')) / 'launch/system.launch.py'
    spec = importlib.util.spec_from_file_location('agv_system_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize(('mode', 'expected', 'absent'), [
    ('mapping', 'sync_slam_toolbox_node', 'localization_slam_toolbox_node'),
    ('localization', 'localization_slam_toolbox_node', 'sync_slam_toolbox_node'),
])
def test_launch_selects_slam_mode(mode, expected, absent):
    module = load_launch_module()
    description = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update(mode=mode, use_planning='true', use_mpc='true', use_rviz='false')
    active = []
    for action in description.entities:
        if isinstance(action, Node) and (action.condition is None or action.condition.evaluate(context)):
            active.append(perform_substitutions(
                context, normalize_to_list_of_substitutions(action.node_executable),
            ))
    assert expected in active and absent not in active
    assert ('map_server' in active) is (mode == 'localization')
    assert {'astar_planner', 'local_path_planner', 'mpc_path_follower'} <= set(active)
    assert 'rviz2' not in active


def test_localization_starts_at_requested_spawn_pose(monkeypatch):
    module = load_launch_module()
    original_node = module.Node
    parameters = []

    def capture_node(**kwargs):
        if kwargs.get('executable') == 'localization_slam_toolbox_node':
            parameters.extend(kwargs['parameters'])
        return original_node(**kwargs)

    monkeypatch.setattr(module, 'Node', capture_node)
    module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update(x_pose='2.5', y_pose='-1.2', yaw='0.7')
    start_pose = next(item['map_start_pose'] for item in parameters if isinstance(item, dict))
    assert start_pose.evaluate(context) == pytest.approx([2.5, -1.2, 0.7])


def test_installed_robot_description_has_drive_and_scan_plugins():
    path = Path(get_package_share_directory('agv_description')) / 'urdf/robot.urdf.xacro'
    document = xacro.process_file(str(path), mappings={'use_gazebo': 'true'})
    plugins = {plugin.getAttribute('filename') for plugin in document.getElementsByTagName('plugin')}
    assert 'libgazebo_ros_diff_drive.so' in plugins
    assert 'libgazebo_ros_ray_sensor.so' in plugins
    links = {link.getAttribute('name') for link in document.getElementsByTagName('link')}
    assert {'base_footprint', 'base_link'} <= links
