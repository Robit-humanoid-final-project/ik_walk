from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('ik_walk'), 'config', 'path.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=config),
        DeclareLaunchArgument('solver_mode', default_value='pinocchio',
                              choices=['pinocchio', 'analytical']),
        DeclareLaunchArgument('enable_motor_output', default_value='false'),
        DeclareLaunchArgument('profile_velocity', default_value='0.0',
                              description='Dynamixel profile velocity in rad/s, required for hardware'),
        DeclareLaunchArgument('work_path', default_value='',
                              description='Absolute robot tuning file path; overrides config_file'),
        OpaqueFunction(function=_start),
    ])


def _start(context):
    work = LaunchConfiguration('work_path').perform(context)
    if work:
        path = Path(work).expanduser()
        if not path.is_absolute() or not path.is_file():
            raise RuntimeError(f'Expected an absolute tuning file path: {path}')
        source = {'work_path': ParameterValue(str(path), value_type=str)}
    else:
        source = LaunchConfiguration('config_file').perform(context)
        if not Path(source).is_file():
            raise RuntimeError('Specify work_path:=/absolute/file or config_file:=/absolute/robot.yaml')
    return [
        Node(package='ik_walk', executable='ik_walk', output='screen', emulate_tty=True,
             parameters=[source, {
                 'solver_mode': LaunchConfiguration('solver_mode'),
                 'enable_motor_output': ParameterValue(
                     LaunchConfiguration('enable_motor_output'), value_type=bool),
                 'profile_velocity': ParameterValue(
                     LaunchConfiguration('profile_velocity'), value_type=float),
             }])
    ]
