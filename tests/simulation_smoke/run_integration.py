"""执行本机真实 DDS 与 MuJoCo 双进程验收，所有子进程均有固定期限。"""

import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from threading import Event, Thread


def run_server_fixture(mode: str, scene: Path) -> None:
    """运行独立 Python 服务夹具，在协议边界注入指定故障而不修改生产执行路径。"""
    import Simulation as wire
    from simulation.mujoco.server import SimulationSession, serve
    from simulation.mujoco.world import Binding

    original = SimulationSession.handle

    def handle(self, request):
        """注入重复、迟到、丢失或非法结果；正常路径仍调用生产会话处理。"""
        if mode.startswith("input"):
            self.input_source = lambda: (0.8, 0.1)
        if mode == "not-ready":
            self.world = None
        reply = original(self, request)
        operation = request.operation()
        if operation == wire.Operation_READ_INPUT and reply.success():
            if mode == "input-short":
                reply.targets([0.8])
            elif mode == "input-nan":
                reply.targets([float("nan"), 0.1])
            elif mode == "input-range":
                reply.targets([0.8, 9.0])
        if mode == "duplicate" and operation == wire.Operation_STEP and reply.success():
            repeated = original(self, request)
            if repeated.sim_time() != reply.sim_time() or repeated.state_seq() != reply.state_seq():
                raise RuntimeError("Duplicate STEP changed physical state")
            reply = repeated
        if operation == wire.Operation_READ_STATE:
            if mode == "wrong-session":
                reply.session_id("stale-session")
            elif mode == "wrong-client":
                reply.client_instance_id("another-client")
            elif mode == "wrong-device":
                reply.robot_id("another-device")
            elif mode == "wrong-version":
                reply.protocol_version(999)
            elif mode == "late-request":
                reply.request_id(request.request_id() - 1)
            elif mode == "missing-state":
                reply.positions([])
            elif mode == "nan-state":
                reply.velocities([float("nan"), 0.0])
            elif mode == "exit":
                os._exit(23)
        if mode == "lost-target" and operation == wire.Operation_SET_TARGET:
            reply.request_id(request.request_id() - 1)
        if mode == "lost-step" and operation == wire.Operation_STEP:
            reply.request_id(request.request_id() - 1)
        if mode == "lost-stop" and operation == wire.Operation_STOP:
            reply.request_id(request.request_id() - 1)
        if mode == "invalid-config" and operation == wire.Operation_CONFIGURE:
            reply.targets([])
        if mode == "delayed-state" and operation == wire.Operation_READ_STATE:
            time.sleep(2.2)
        return reply

    SimulationSession.handle = handle
    stop_event = Event()

    def stop_on_input():
        """收到宿主退出信号或管道关闭后，请求工作线程正常退出。"""
        sys.stdin.readline()
        stop_event.set()

    Thread(target=stop_on_input, daemon=True).start()
    serve("demo", scene, [Binding("arm", "hinge", "hinge_drive"),
                         Binding("carriage", "slide", "slide_drive")], 77, stop_event)


def run_case(mode: str, executable: Path, arguments: list[str], scene: Path, output: Path) -> None:
    """启动一个隔离服务并运行 C++ 客户端；超时或非零退出抛出异常并清理进程。"""
    with tempfile.TemporaryDirectory() as directory:
        server_log = Path(directory) / "server.log"
        with server_log.open("w", encoding="utf-8") as log:
            server = subprocess.Popen(
                [sys.executable, "-u", __file__, "--fixture", mode, "--scene", str(scene)],
                stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
            )
            try:
                deadline = time.monotonic() + 10
                while "READY demo" not in server_log.read_text(encoding="utf-8", errors="replace"):
                    if server.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError(server_log.read_text(encoding="utf-8", errors="replace"))
                    time.sleep(0.02)
                with output.open("w", encoding="utf-8") as result:
                    if mode == "restart":
                        client = subprocess.Popen(
                            [str(executable), "restart"], stdin=subprocess.PIPE,
                            stdout=result, stderr=subprocess.STDOUT)
                        try:
                            deadline = time.monotonic() + 10
                            while "CONNECTED" not in output.read_text(encoding="utf-8", errors="replace"):
                                if client.poll() is not None or time.monotonic() >= deadline:
                                    raise RuntimeError("Restart client did not establish its initial session")
                                time.sleep(0.02)
                            server.stdin.write(b"\n")
                            server.stdin.flush()
                            server.wait(timeout=5)
                            server.stdin.close()
                            log.seek(0)
                            log.truncate()
                            log.flush()
                            server = subprocess.Popen(
                                [sys.executable, "-u", __file__, "--fixture", "normal", "--scene", str(scene)],
                                stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT)
                            deadline = time.monotonic() + 10
                            while "READY demo" not in server_log.read_text(encoding="utf-8", errors="replace"):
                                if server.poll() is not None or time.monotonic() >= deadline:
                                    raise RuntimeError("Replacement server did not become ready")
                                time.sleep(0.02)
                            client.stdin.write(b"\n")
                            client.stdin.flush()
                            if client.wait(timeout=10) != 0:
                                raise RuntimeError("Restart isolation or recovery failed")
                        finally:
                            if client.poll() is None:
                                client.kill()
                                client.wait(timeout=5)
                            client.stdin.close()
                    else:
                        subprocess.run([str(executable), *arguments], stdout=result,
                                       stderr=subprocess.STDOUT, check=True, timeout=60)
            except Exception:
                print(server_log.read_text(encoding="utf-8", errors="replace"), file=sys.stderr)
                if output.exists():
                    print(output.read_text(encoding="utf-8", errors="replace")[-3000:], file=sys.stderr)
                raise
            finally:
                if server.poll() is None:
                    try:
                        server.stdin.write(b"\n")
                        server.stdin.flush()
                    except BrokenPipeError:
                        pass
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    if os.name == "nt":
                        subprocess.run(["taskkill", "/PID", str(server.pid), "/T", "/F"],
                                       check=True, capture_output=True, timeout=5)
                    else:
                        server.kill()
                    server.wait(timeout=5)
                finally:
                    server.stdin.close()
    print(f"PASS fixture={mode}", flush=True)


def run(prefix: Path, build: Path, scene: Path, output: Path) -> None:
    """运行离线、正常、故障及重放验收，保存可核对的 CSV 与日志。"""
    root = Path(__file__).resolve().parents[2]
    os.environ["PATH"] = str(prefix / "bin") + os.pathsep + os.environ["PATH"]
    os.environ["PYTHONPATH"] = os.pathsep.join(
        [str(root / "python"), str(prefix / "lib/site-packages")])
    os.environ["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
    os.environ["PYTHONIOENCODING"] = "utf-8"
    output.mkdir(parents=True, exist_ok=True)
    suffix = ".exe" if os.name == "nt" else ""
    tests = build / "hal/mujoco" / ("corobot_mujoco_tests" + suffix)
    demo = build / "examples/mujoco_teleoperation" / ("corobot_mujoco_demo" + suffix)
    subprocess.run([str(tests), "offline"], check=True, timeout=5)
    run_case("normal", tests, ["normal"], scene, output / "adapter.log")
    run_case("input", tests, ["input"], scene, output / "input.log")
    for mode in ("input-short", "input-nan", "input-range"):
        run_case(mode, tests, ["input-fault"], scene, output / f"{mode}.log")
    run_case("normal", tests, ["input-fault"], scene, output / "input-unavailable.log")
    for mode, operation in [
        ("not-ready", "connect"), ("invalid-config", "connect"), ("lost-stop", "stop"),
        ("wrong-client", "read"), ("wrong-device", "read"), ("wrong-version", "read"),
        ("wrong-session", "read"), ("late-request", "read"), ("missing-state", "read"),
        ("nan-state", "read"), ("lost-target", "target"), ("lost-step", "step"),
        ("delayed-state", "read"), ("exit", "read"),
    ]:
        run_case(mode, tests, [operation], scene, output / f"{mode}.log")
    run_case("duplicate", demo, [], scene, output / "replay.csv")
    # 新进程重新握手后的正常运行与前一轮异常无关，验证显式重启恢复入口。
    run_case("restart", tests, [], scene, output / "restart.log")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture")
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--prefix", type=Path)
    parser.add_argument("--build", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.fixture:
        run_server_fixture(args.fixture, args.scene)
    else:
        run(args.prefix.resolve(), args.build.resolve(), args.scene.resolve(), args.output.resolve())
