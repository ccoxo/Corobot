"""启动 SO101 主从窗口与 C++ 控制进程，关闭窗口或 Ctrl+C 后回收本次子进程。"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from threading import Event, Thread


ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = Path(__file__).resolve().parent


def service(role: str, headless: bool, automatic: bool) -> None:
    """运行单个主手或从手服务；标准输入关闭时正常退出，不访问串口。"""
    from simulation.mujoco.server import serve
    from simulation.mujoco.world import Binding

    config = json.loads((EXAMPLE / "scene.json").read_text(encoding="utf-8"))
    stop_event = Event()

    def wait_for_stop():
        """接收父进程的退出通知；EOF 同样结束服务。"""
        sys.stdin.readline()
        stop_event.set()

    Thread(target=wait_for_stop, daemon=True).start()
    serve(config[role]["robot_id"], EXAMPLE / config[role]["model"],
          [Binding(**binding) for binding in config["channels"]],
          config[role]["domain"], stop_event,
          viewer=not headless, interactive=role == "leader" and not automatic)


def run(prefix: Path, build: Path, output: Path, headless: bool, automatic: bool) -> None:
    """启动两台仿真及控制器；自动验收最多 90 秒，失败输出对应日志并回收进程。

    prefix 为 DDS 安装前缀，build 为启用仿真的构建目录，output 保存日志及 CSV。
    headless 要求 automatic；例如 run(prefix, build, output, True, True) 执行重放验收。
    """
    if headless and not automatic:
        raise ValueError("--headless requires --auto")
    env = os.environ.copy()
    env["PATH"] = str(prefix / "bin") + os.pathsep + env["PATH"]
    env["PYTHONPATH"] = os.pathsep.join([str(ROOT / "python"), str(prefix / "lib/site-packages")])
    env["PYTHONIOENCODING"] = "utf-8"
    env["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
    suffix = ".exe" if os.name == "nt" else ""
    executable = build / "examples/so101_teleoperation" / ("corobot_so101_demo" + suffix)
    if not executable.is_file():
        raise FileNotFoundError(f"Build the simulation targets first: {executable}")
    output.mkdir(parents=True, exist_ok=True)
    processes = []
    logs = []
    client = None
    try:
        for role in ("leader", "follower"):
            log_path = output / f"{role}.log"
            log = log_path.open("w", encoding="utf-8")
            logs.append(log)
            command = [sys.executable, "-u", str(Path(__file__).resolve()), "--service", role]
            if headless:
                command.append("--headless")
            if automatic:
                command.append("--auto")
            process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=log,
                                       stderr=subprocess.STDOUT, env=env)
            processes.append(process)
            deadline = time.monotonic() + 30
            while f"READY so101_{role}" not in log_path.read_text(encoding="utf-8", errors="replace"):
                if process.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f"{role} failed to start:\n{log_path.read_text(encoding='utf-8', errors='replace')}")
                time.sleep(0.05)
        print("SO101 automatic replay started." if automatic else
              "SO101 ready. Adjust the LEADER window's Control sliders; close either window to stop.",
              flush=True)
        with (output / "teleoperation.csv").open("w", encoding="utf-8") as csv, \
                (output / "controller.log").open("w", encoding="utf-8") as errors:
            client = subprocess.Popen([str(executable), *(["--auto"] if automatic else [])],
                                      stdout=csv, stderr=errors, env=env)
            deadline = time.monotonic() + 90
            while client.poll() is None:
                if any(process.poll() is not None for process in processes):
                    # 服务关闭后让客户端经请求期限检测断链，并执行自身的连接清理。
                    client.wait(timeout=8)
                    if automatic:
                        raise RuntimeError("A simulation service exited during verification")
                    break
                if automatic and time.monotonic() >= deadline:
                    raise TimeoutError("SO101 verification exceeded 90 seconds")
                time.sleep(0.05)
            if client.returncode != 0 and all(process.poll() is None for process in processes):
                raise RuntimeError((output / "controller.log").read_text(encoding="utf-8"))
        if automatic:
            print("PASS SO101: six joints, two reset replays, steady-state tracking <= 0.003 rad", flush=True)
    finally:
        if client is not None and client.poll() is None:
            client.terminate()
            client.wait(timeout=5)
        for process in processes:
            if process.poll() is None:
                try:
                    process.stdin.write(b"\n")
                    process.stdin.flush()
                except BrokenPipeError:
                    pass
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
            process.stdin.close()
        for log in logs:
            log.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path, default=ROOT / ".tools/simulation-install")
    parser.add_argument("--build", type=Path, default=ROOT / "build-simulation-verify")
    parser.add_argument("--output", type=Path, default=ROOT / ".tools/so101-results")
    parser.add_argument("--auto", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--service", choices=["leader", "follower"], help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if args.service:
            service(args.service, args.headless, args.auto)
        else:
            run(args.prefix.resolve(), args.build.resolve(), args.output.resolve(),
                args.headless, args.auto)
    except KeyboardInterrupt:
        pass
