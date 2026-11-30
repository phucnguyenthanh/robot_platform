"""
Bridge mode: the robot_core_bridge node, no ros2_control needed.

    ros2 launch robot_core_bringup bridge.launch.py
    ros2 launch robot_core_bringup bridge.launch.py device:=/dev/ttyAMA0 auto_enable:=true
    ros2 launch robot_core_bringup bridge.launch.py description_file:=/path/robot.urdf.xacro
    ros2 launch robot_core_bringup bridge.launch.py record:=true    # also record an MCAP bag
    ros2 launch robot_core_bringup bridge.launch.py calibration_file:=$HOME/hexapod_calibration.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('robot_core_bridge'), 'config', 'bridge.yaml'])
    description_file = LaunchConfiguration('description_file')
    has_description = PythonExpression(["'", description_file, "' != ''"])
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='/dev/robot_mcu'),
        DeclareLaunchArgument('baud', default_value='921600'),
        DeclareLaunchArgument('auto_enable', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=params),
        DeclareLaunchArgument('description_file', default_value='',
                              description='URDF/xacro to publish TF via robot_state_publisher (optional)'),
        DeclareLaunchArgument('calibration_file', default_value='',
                              description='Joint direction/offset YAML (rc_ctl calib save); empty = firmware values'),
        Node(package='robot_core_bridge', executable='robot_core_bridge', name='robot_core_bridge',
             output='screen',
             parameters=[LaunchConfiguration('params_file'), {
                 'device': LaunchConfiguration('device'),
                 'baud': ParameterValue(LaunchConfiguration('baud'), value_type=int),
                 'auto_enable': ParameterValue(LaunchConfiguration('auto_enable'), value_type=bool),
                 'calibration_file': ParameterValue(LaunchConfiguration('calibration_file'), value_type=str),
             }]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             condition=IfCondition(has_description),
             parameters=[{'robot_description': ParameterValue(
                 Command([FindExecutable(name='xacro'), ' ', description_file]), value_type=str)}]),
        DeclareLaunchArgument('record', default_value='false',
                              description='Record robot data to an MCAP bag (see record.launch.py)'),
        DeclareLaunchArgument('record_dir', default_value='~/robot_logs'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('robot_core_bringup'), 'launch', 'record.launch.py'])),
            condition=IfCondition(LaunchConfiguration('record')),
            launch_arguments={'record_dir': LaunchConfiguration('record_dir'), 'name': 'bridge'}.items()),
    ])
