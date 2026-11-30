"""
ros2_control mode: controller_manager + the robot_core_hardware plugin.

    ros2 launch robot_core_bringup control.launch.py robot:=hexapod
    ros2 launch robot_core_bringup control.launch.py robot:=diffbot device:=/dev/ttyAMA0
    ros2 launch robot_core_bringup control.launch.py robot:=hexapod record:=true   # also record an MCAP bag

Requires 2 files in config/ (generated with `rc_ctl describe`):
    <robot>_ros2_control.xacro, <robot>_controllers.yaml
Optional: <robot>_calibration.yaml (joint direction/offset, `rc_ctl calib save`), applied on connect.
"""
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
import os


def _setup(context, *args, **kwargs):
    robot = LaunchConfiguration('robot').perform(context)
    config_dir = LaunchConfiguration('config_dir').perform(context)
    if not config_dir:
        config_dir = os.path.join(FindPackageShare('robot_core_bringup').perform(context), 'config')
    ros2_control_file = os.path.join(config_dir, f'{robot}_ros2_control.xacro')
    controllers_file = os.path.join(config_dir, f'{robot}_controllers.yaml')
    for f in (ros2_control_file, controllers_file):
        if not os.path.exists(f):
            raise RuntimeError(f'{f} not found. Generate it with: rc_ctl describe --xacro ... --yaml ...')

    # Joint calibration: explicit argument, else <config_dir>/<robot>_calibration.yaml if it exists
    calibration_file = LaunchConfiguration('calibration_file').perform(context)
    if not calibration_file:
        candidate = os.path.join(config_dir, f'{robot}_calibration.yaml')
        calibration_file = candidate if os.path.exists(candidate) else ''
    elif calibration_file == 'none':
        calibration_file = ''

    description_file = LaunchConfiguration('description_file').perform(context)
    if not description_file:
        description_file = os.path.join(FindPackageShare('robot_core_bringup').perform(context),
                                        'urdf', 'robot_core_minimal.urdf.xacro')
    xacro_cmd = [
        FindExecutable(name='xacro'), ' ', description_file,
        ' robot:=', robot,
        ' ros2_control_file:=', ros2_control_file,
        ' device:=', LaunchConfiguration('device'),
        ' baud:=', LaunchConfiguration('baud'),
        ' prefix:=', LaunchConfiguration('prefix'),
    ]
    if calibration_file:
        xacro_cmd += [' calibration_file:=', calibration_file]
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    # Controllers to spawn = every controller declared in the YAML file except joint_state_broadcaster
    with open(controllers_file) as f:
        cm = yaml.safe_load(f)['controller_manager']['ros__parameters']
    controllers = [k for k, v in cm.items() if isinstance(v, dict) and 'type' in v]
    extra = [c for c in controllers if c != 'joint_state_broadcaster']
    selected = LaunchConfiguration('controllers').perform(context).split()
    if selected:
        extra = selected

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers_file], output='both'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--param-file', controllers_file]),
    ]
    if extra:
        nodes.append(Node(package='controller_manager', executable='spawner',
                          arguments=extra + ['--param-file', controllers_file]))
    if LaunchConfiguration('record').perform(context).lower() in ('true', '1'):
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                FindPackageShare('robot_core_bringup').perform(context), 'launch', 'record.launch.py')),
            launch_arguments={'record_dir': LaunchConfiguration('record_dir'), 'name': robot}.items()))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='hexapod',
                              description='Robot name = file prefix in config/'),
        DeclareLaunchArgument('device', default_value='/dev/robot_mcu'),
        DeclareLaunchArgument('baud', default_value='921600'),
        DeclareLaunchArgument('prefix', default_value=''),
        DeclareLaunchArgument('config_dir', default_value='',
                              description='Directory containing the config files (default: the package config/)'),
        DeclareLaunchArgument('description_file', default_value='',
                              description='Robot URDF/xacro (default: the minimal URDF)'),
        DeclareLaunchArgument('controllers', default_value='',
                              description='Space-separated list of controllers to spawn'),
        DeclareLaunchArgument('record', default_value='false',
                              description='Record robot data to an MCAP bag (see record.launch.py)'),
        DeclareLaunchArgument('record_dir', default_value='~/robot_logs'),
        DeclareLaunchArgument('calibration_file', default_value='',
                              description='Joint calibration YAML (default: <config_dir>/<robot>_calibration.yaml '
                                          'if present; "none" = firmware values)'),
        OpaqueFunction(function=_setup),
    ])
