"""启动 SO-ARM101 双臂 MuJoCo ROS 2 仿真与原生 C++ ControlNode，退出时回收全部子进程。"""

import argparse
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
from threading import Event, Thread


ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = Path(__file__).resolve().parent


def _service(role: str, domain: int, headless: bool, automatic: bool) -> None:
    """运行单个 SO101 主手或从手 ROS 2 仿真节点；stdin 关闭时有序退出。"""
    from simulation.mujoco.ros2_server import serve_ros2
    from simulation.mujoco.world import Binding

    config = json.loads((EXAMPLE / "scene.json").read_text(encoding="utf-8"))
    bindings = [Binding(**binding) for binding in config["channels"]]
    stop_event = Event()

    def wait_for_stop():
        sys.stdin.readline()
        stop_event.set()

    Thread(target=wait_for_stop, daemon=True).start()
    serve_ros2(
        config[role]["robot_id"],
        EXAMPLE / config[role]["model"],
        bindings,
        f"/so101/{role}/joint_states",
        domain=domain,
        role=role,
        command_topic="/so101/follower/joint_commands" if role == "follower" else None,
        viewer=not headless,
        automatic=automatic,
        stop_event=stop_event,
    )


def _prepare_env(output: Path, domain: int) -> dict[str, str]:
    env = os.environ.copy()
    ros_py = "/opt/ros/humble/lib/python3.10/site-packages:/opt/ros/humble/local/lib/python3.10/dist-packages"
    env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(ROOT / "python"), ros_py, env.get("PYTHONPATH", "")]))
    env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, ["/opt/ros/humble/lib", env.get("LD_LIBRARY_PATH", "")]))
    env["PYTHONIOENCODING"] = "utf-8"
    env["ROS_DOMAIN_ID"] = str(domain)
    if "FASTRTPS_DEFAULT_PROFILES_FILE" not in env:
        # 避开 WSL2/VPN 多网卡及无组播 lo 导致的跨进程 RMW 发现超时。
        output.mkdir(parents=True, exist_ok=True)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                sock.connect(("8.8.8.8", 80))
                iface_ip = sock.getsockname()[0]
            except OSError:
                iface_ip = "127.0.0.1"
        profile = output / "rmw_udp.xml"
        profile.write_text(
            '<?xml version="1.0" encoding="UTF-8"?>\n'
            '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">\n'
            '  <transport_descriptors><transport_descriptor>'
            '<transport_id>udp</transport_id><type>UDPv4</type>'
            f'<interfaceWhiteList><address>{iface_ip}</address></interfaceWhiteList>'
            '</transport_descriptor></transport_descriptors>\n'
            '  <participant profile_name="default_profile" is_default_profile="true">'
            '<rtps><userTransports><transport_id>udp</transport_id></userTransports>'
            '<useBuiltinTransports>false</useBuiltinTransports></rtps></participant>\n'
            '</profiles>\n',
            encoding="utf-8",
        )
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    return env


def run(build: Path, output: Path, domain: int, headless: bool, automatic: bool, cycles: int) -> None:
    """启动两台 SO101 ROS 2 仿真节点与原生 C++ ControlNode。"""
    if headless and not automatic:
        raise ValueError("--headless requires --auto")

    python_exe = "/usr/bin/python3" if Path("/usr/bin/python3").is_file() else sys.executable
    suffix = ".exe" if os.name == "nt" else ""
    node_bin = build / "ros2" / ("corobot_ros2_node" + suffix)
    if not node_bin.is_file():
        raise FileNotFoundError(f"Build with -DCOROBOT_BUILD_ROS2=ON first: {node_bin}")

    output.mkdir(parents=True, exist_ok=True)
    env = _prepare_env(output, domain)
    channels = [ch["name"] for ch in json.loads((EXAMPLE / "scene.json").read_text(encoding="utf-8"))["channels"]]
    control_cmd = [
        str(node_bin), "control", "--ros-args",
        "-r", "leader/joint_states:=/so101/leader/joint_states",
        "-r", "follower/joint_states:=/so101/follower/joint_states",
        "-r", "follower/joint_commands:=/so101/follower/joint_commands",
        "-p", f"channels:=[{','.join(channels)}]",
        "-p", "rate_hz:=50.0",
        "-p", "max_delta:=0.05",
        "-p", f"max_cycles:={cycles}",
        "-p", "print_telemetry:=true",
    ]

    processes = []
    logs = []
    controller = None
    try:
        for role in ("leader", "follower"):
            log_path = output / f"{role}.log"
            log = log_path.open("w", encoding="utf-8")
            logs.append(log)
            cmd = [python_exe, "-u", str(Path(__file__).resolve()), "--service", role, "--domain", str(domain)]
            if headless:
                cmd.append("--headless")
            if automatic:
                cmd.append("--auto")
            proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, env=env)
            processes.append(proc)
            deadline = time.monotonic() + 30.0
            while f"READY so101_{role}" not in log_path.read_text(encoding="utf-8", errors="replace"):
                if proc.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f"{role} failed to start:\n{log_path.read_text(encoding='utf-8', errors='replace')}")
                time.sleep(0.05)

        print("SO101 ROS 2 automatic run started." if automatic else
              f"SO101 ROS 2 ready (domain={domain}). Adjust LEADER Control sliders; close either window to stop.",
              flush=True)

        with (output / "telemetry.log").open("w", encoding="utf-8") as out_log, \
                (output / "controller.log").open("w", encoding="utf-8") as err_log:
            controller = subprocess.Popen(control_cmd, stdout=out_log, stderr=err_log, env=env)
            deadline = time.monotonic() + 90.0
            while controller.poll() is None:
                for role, proc in zip(("leader", "follower"), processes):
                    if proc.poll() is not None:
                        controller.terminate()
                        controller.wait(timeout=8)
                        if automatic or proc.returncode not in (0, None):
                            raise RuntimeError(
                                f"{role} exited ({proc.returncode}):\n"
                                f"{(output / f'{role}.log').read_text(encoding='utf-8', errors='replace')}"
                            )
                        break
                if any(proc.poll() is not None for proc in processes):
                    break
                if automatic and time.monotonic() >= deadline:
                    raise TimeoutError("SO101 ROS 2 verification exceeded 90 seconds")
                time.sleep(0.05)
            if controller.returncode != 0 and all(proc.poll() is None for proc in processes):
                raise RuntimeError((output / "controller.log").read_text(encoding="utf-8", errors="replace"))
        if automatic:
            print("PASS SO101 ROS 2", flush=True)
    finally:
        if controller is not None and controller.poll() is None:
            controller.terminate()
            controller.wait(timeout=5)
        for proc in processes:
            if proc.poll() is None:
                try:
                    proc.stdin.write(b"\n")
                    proc.stdin.flush()
                except BrokenPipeError:
                    pass
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
            proc.stdin.close()
        for log in logs:
            log.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=ROOT / "build-ros2")
    parser.add_argument("--output", type=Path, default=ROOT / ".tools/so101-results")
    parser.add_argument("--domain", type=int, default=85)
    parser.add_argument("--auto", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--cycles", type=int, default=0)
    parser.add_argument("--service", choices=["leader", "follower"], help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if args.service:
            _service(args.service, args.domain, args.headless, args.auto)
        else:
            run(args.build.resolve(), args.output.resolve(), args.domain, args.headless, args.auto, args.cycles)
    except KeyboardInterrupt:
        pass
