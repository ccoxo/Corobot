"""复用 MujocoWorld 与 MujocoViewer 的轻量原生 ROS 2 (rclpy) 仿真节点。"""

import argparse
import json
import math
from pathlib import Path
import signal
import time
from threading import Event

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from .world import Binding, MujocoWorld


_AUTO_GOAL = (0.15, -0.15, 0.2, 0.15, 0.2, 0.5)


def serve_ros2(
    robot_id: str,
    model: Path,
    bindings: list[Binding],
    state_topic: str,
    *,
    domain: int | None = None,
    role: str = "follower",
    command_topic: str | None = None,
    rate_hz: float = 50.0,
    viewer: bool = False,
    automatic: bool = False,
    stop_event: Event | None = None,
) -> None:
    """运行单线程 MuJoCo + ROS 2 关节仿真；复用 MujocoWorld 物理步进与 MujocoViewer 渲染。"""
    world = MujocoWorld(model.resolve(), bindings)
    period = 1.0 / rate_hz
    steps_per_tick = round(period / world.model.opt.timestep)
    if steps_per_tick < 1 or not math.isclose(steps_per_tick * world.model.opt.timestep, period, rel_tol=1e-6):
        raise ValueError("Control period must be an integer multiple of model timestep")

    names = [ch.name for ch in world.channels]
    bounds = [(ch.lower, ch.upper) for ch in world.channels]
    latest_targets = list(world.snapshot().positions)
    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=8,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )

    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = None
    executor = None
    display = None
    try:
        if viewer:
            from .viewer import MujocoViewer
            display = MujocoViewer(world, bindings, interactive=(role == "leader" and not automatic))

        node = Node(f"{robot_id}_sim", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        state_pub = node.create_publisher(JointState, state_topic, qos)

        def on_command(msg: JointState) -> None:
            nonlocal latest_targets
            if len(msg.name) != len(msg.position):
                return
            by_name = dict(zip(msg.name, msg.position))
            if any(name not in by_name for name in names):
                return
            values = [float(by_name[name]) for name in names]
            if all(math.isfinite(v) for v in values):
                latest_targets = [max(lo, min(hi, v)) for v, (lo, hi) in zip(values, bounds)]

        if command_topic:
            node.create_subscription(JointState, command_topic, on_command, qos)

        def publish_state() -> None:
            snap = world.snapshot()
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = list(names)
            msg.position = list(snap.positions)
            msg.velocity = list(snap.velocities)
            state_pub.publish(msg)

        publish_state()
        print(f"READY {robot_id}", flush=True)

        tick = 0
        next_tick = time.monotonic()
        next_frame = 0.0
        while stop_event is None or not stop_event.is_set():
            if display is not None:
                if not display.handle.is_running():
                    break
                if time.monotonic() >= next_frame:
                    display.sync()
                    next_frame = time.monotonic() + 1.0 / 60.0

            executor.spin_once(timeout_sec=0.0)
            now = time.monotonic()
            if now >= next_tick:
                if role == "leader" and automatic:
                    frac = min(tick, 149) / 149.0
                    blend = frac * frac * (3.0 - 2.0 * frac)
                    targets = [g * blend for g in _AUTO_GOAL[: len(names)]]
                elif role == "leader" and display is not None:
                    targets = list(display.inputs())
                else:
                    targets = list(latest_targets)

                targets = [max(lo, min(hi, v)) for v, (lo, hi) in zip(targets, bounds)]
                tick += 1
                world.set_targets(targets, tick)
                world.step(steps_per_tick, tick)
                publish_state()
                next_tick = max(next_tick + period, time.monotonic())
            else:
                time.sleep(min(0.002, next_tick - now))
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if display is not None:
                display.close()
        finally:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            if context.ok():
                rclpy.shutdown(context=context)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene_config", type=Path)
    parser.add_argument("--role", choices=["leader", "follower"], required=True)
    parser.add_argument("--state-topic", required=True)
    parser.add_argument("--command-topic", default=None)
    parser.add_argument("--domain", type=int, default=None)
    parser.add_argument("--hz", type=float, default=50.0)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--auto", action="store_true")
    args, _ = parser.parse_known_args()

    stop_event = Event()
    signal.signal(signal.SIGTERM, lambda *_: stop_event.set())
    signal.signal(signal.SIGINT, lambda *_: stop_event.set())

    cfg = json.loads(args.scene_config.read_text(encoding="utf-8"))
    bindings = [Binding(**b) for b in cfg["channels"]]
    serve_ros2(
        cfg[args.role]["robot_id"],
        args.scene_config.parent / cfg[args.role]["model"],
        bindings,
        args.state_topic,
        domain=args.domain,
        role=args.role,
        command_topic=args.command_topic,
        rate_hz=args.hz,
        viewer=args.viewer,
        automatic=args.auto,
        stop_event=stop_event,
    )
