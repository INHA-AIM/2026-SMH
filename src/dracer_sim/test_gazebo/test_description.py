"""Exercise the PC's installed Gazebo launch settings without spawning ROS processes."""
from pathlib import Path
import runpy
from unittest.mock import Mock, patch
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import pytest


@pytest.mark.parametrize('robot', ['limo', 'dracer'])
def test_robot_description_has_one_owner_and_the_same_spawn_source(robot):
    share = Path(get_package_share_directory('dracer_sim'))
    launch = runpy.run_path(str(share/'launch/sim_bringup.launch.py'))
    context = LaunchContext()
    context.launch_configurations.update(robot=robot, view='none', headless='true')
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)

    setup = launch['launch_setup']
    write_urdf = Mock(return_value='spawn.urdf')
    with patch.dict(setup.__globals__, Node=dict, write_gazebo_urdf=write_urdf):
        nodes = [item for item in setup(context) if isinstance(item, dict)]
    owners = [(node['executable'], param['robot_description'])
              for node in nodes for param in node.get('parameters', [])
              if isinstance(param, dict) and 'robot_description' in param]
    assert [name for name, _ in owners] == ['robot_state_publisher']
    xml = owners[0][1]
    assert ElementTree.fromstring(xml).tag == 'robot'
    write_urdf.assert_called_once_with(xml, robot)
    spawn = next(node for node in nodes if node['executable'] == 'spawn_entity.py')
    args = spawn['arguments']
    assert args[args.index('-file')+1] == 'spawn.urdf'


@pytest.mark.parametrize('headless,gui', [('true', 'false'), ('false', 'true')])
def test_gazebo_server_exit_stops_both_launch_modes(headless, gui):
    share = Path(get_package_share_directory('dracer_sim'))
    launch = runpy.run_path(str(share/'launch/sim_bringup.launch.py'))
    context = LaunchContext()
    context.launch_configurations['headless'] = headless
    server, = [action for action in launch['generate_launch_description']().entities
               if isinstance(action, IncludeLaunchDescription) and action.condition.evaluate(context)]
    settings = dict(server.launch_arguments)
    assert settings['gui'] == gui
    assert settings['server_required'] == 'true'
    assert settings['gui_required'] == 'false'
