"""
Record robot data to an MCAP bag (rosbag2), for later replay and analysis.

Works with both bridge and control mode: the topic filter below matches the robot_core topics
of either mode plus any ros2_control controller topics. Run it on its own next to a running
system, or start it together with the robot via `record:=true` on bridge/control.launch.py.

    ros2 launch robot_core_bringup record.launch.py
    ros2 launch robot_core_bringup record.launch.py record_dir:=/media/ssd/robot_logs
    ros2 launch robot_core_bringup bridge.launch.py record:=true

Output: <record_dir>/<name>_<YYYYmmdd_HHMMSS>/  (MCAP, zstd-compressed, split every
`split_minutes`). Open with Foxglove Studio or PlotJuggler, replay with `ros2 bag play <dir>`,
read from Python with the `mcap` / `rosbags` packages.
"""
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

# Topics worth keeping for robot_core, in both modes. Anything high-bandwidth you add later
# (cameras, point clouds) should be recorded deliberately, not caught by this filter.
TOPIC_REGEX = (
    r'^/('
    r'joint_states|dynamic_joint_states|diagnostics|tf|tf_static|robot_description'
    r'|cmd_vel|joint_commands|foot_targets'
    r'|robot_core_bridge/.*'      # bridge mode: ~/status, ~/sensors
    r'|[^/]*_controller/.*'       # control mode: controller commands, odometry, state
    r')$'
)


def _setup(context, *args, **kwargs):
    record_dir = os.path.expanduser(LaunchConfiguration('record_dir').perform(context))
    name = LaunchConfiguration('name').perform(context)
    split_s = int(float(LaunchConfiguration('split_minutes').perform(context)) * 60)
    os.makedirs(record_dir, exist_ok=True)
    out = os.path.join(record_dir, f'{name}_{time.strftime("%Y%m%d_%H%M%S")}')

    cmd = ['ros2', 'bag', 'record',
           '--storage', 'mcap',
           '--storage-preset-profile', 'zstd_fast',  # compressed chunks, light on a Pi 4 CPU
           '--regex', TOPIC_REGEX,
           '--output', out]
    if split_s > 0:
        cmd += ['--max-bag-duration', str(split_s)]  # bounded files: a crash or full disk loses little
    return [
        LogInfo(msg=f'Recording robot data to {out}'),
        ExecuteProcess(cmd=cmd, output='screen', sigterm_timeout='10'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('record_dir', default_value='~/robot_logs',
                              description='Directory that receives one sub-directory per recording'),
        DeclareLaunchArgument('name', default_value='robot',
                              description='Prefix of the recording directory name'),
        DeclareLaunchArgument('split_minutes', default_value='5',
                              description='Start a new MCAP file every N minutes (0 = never split)'),
        OpaqueFunction(function=_setup),
    ])
