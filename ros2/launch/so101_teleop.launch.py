"""标准 ROS 2 launch 文件：启动 SO-ARM101 MuJoCo 主/从仿真节点与原生 C++ ControlNode。"""

from pathlib import Path
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


ROOT = Path(__file__).resolve().parents[2]
SCENE_JSON = ROOT / "examples/so101_teleoperation/scene.json"
DEFAULT_NODE_BIN = ROOT / "build-ros2/ros2/corobot_ros2_node"


def generate_launch_description():
    build_bin = LaunchConfiguration("control_bin")
    python_exe = "/usr/bin/python3" if Path("/usr/bin/python3").is_file() else "python3"
    py_env = {
        "PYTHONPATH": os.pathsep.join(
            filter(None, [str(ROOT / "python"), os.environ.get("PYTHONPATH", "")])
        ),
        "PYTHONIOENCODING": "utf-8",
    }

    leader = ExecuteProcess(
        cmd=[
            python_exe, "-m", "simulation.mujoco.ros2_server",
            str(SCENE_JSON), "--role", "leader", "--viewer",
            "--state-topic", "/so101/leader/joint_states",
        ],
        additional_env=py_env,
        output="screen",
    )

    follower = ExecuteProcess(
        cmd=[
            python_exe, "-m", "simulation.mujoco.ros2_server",
            str(SCENE_JSON), "--role", "follower", "--viewer",
            "--state-topic", "/so101/follower/joint_states",
            "--command-topic", "/so101/follower/joint_commands",
        ],
        additional_env=py_env,
        output="screen",
    )

    control = ExecuteProcess(
        cmd=[
            build_bin, "control", "--ros-args",
            "-r", "leader/joint_states:=/so101/leader/joint_states",
            "-r", "follower/joint_states:=/so101/follower/joint_states",
            "-r", "follower/joint_commands:=/so101/follower/joint_commands",
            "-p", "channels:=[shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper]",
            "-p", "rate_hz:=50.0",
            "-p", "max_delta:=0.05",
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("control_bin", default_value=str(DEFAULT_NODE_BIN)),
        leader,
        follower,
        control,
    ])
