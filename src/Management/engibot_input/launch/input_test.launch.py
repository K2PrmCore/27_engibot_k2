"""输入端独立测试 launch：gamepad_input 节点 + joydev UDP 采集器。

不启动 Manager/控制器，只验证 采集 -> gamepad_input -> /input/gamepad/raw 链路。
  ros2 launch engibot_input input_test.launch.py

另开终端监视输出：
  python3 <share>/engibot_input/gamepad_tools/gamepad_monitor.py
  （或）ros2 topic echo /input/gamepad/raw
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    tools_dir = PathJoinSubstitution([FindPackageShare("engibot_input"), "gamepad_tools"])
    capture_script = PathJoinSubstitution([tools_dir, "gamepad_capture_linux.py"])
    monitor_script = PathJoinSubstitution([tools_dir, "gamepad_monitor.py"])

    return LaunchDescription([
        LogInfo(msg=[
            "输入端独立测试：手柄采集 -> gamepad_input -> /input/gamepad/raw",
        ]),
        Node(
            package="engibot_input",
            executable="gamepad_input",
            name="gamepad_input",
            output="screen",
            parameters=[{
                "topic": "/input/gamepad/raw",
                "bind_address": "127.0.0.1",
                "port": 9876,
            }],
        ),
        # joydev 采集器（非 ROS 进程）：读 /dev/input/js0，按 EGPB v2 100Hz
        # 单播到本机 loopback（协议校验拒绝公网/组播目标，127.0.0.1 恒可用）。
        ExecuteProcess(
            cmd=["python3", capture_script, "--target", "127.0.0.1", "--port", "9876"],
            output="screen",
        ),
        LogInfo(msg=["监视输出：python3 ", monitor_script]),
    ])
