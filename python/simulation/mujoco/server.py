"""在单个工作线程上串行处理 DDS 请求和 MuJoCo 状态。"""

import argparse
import json
import math
from pathlib import Path
import time
import uuid
from threading import Event
from typing import Callable

import fastdds
import Simulation as wire

from .world import Binding, MujocoWorld


class SimulationSession:
    """维护一个活动控制会话、最后结果及最近终止结果；调用方负责串行访问。"""

    def __init__(self, robot_id: str, world: MujocoWorld | None,
                 input_source: Callable[[], tuple[float, ...]] | None = None):
        """保存设备、场景及可选输入源；无场景拒绝 OPEN，无输入源拒绝 READ_INPUT。"""
        if not robot_id or len(robot_id.encode("utf-8")) > 64:
            raise ValueError("Invalid robot identity")
        self.robot_id = robot_id
        self.world = world
        self.input_source = input_source
        self._active = False
        self._configured = False
        self._client = ""
        self._session = ""
        self._last_id = 0
        self._last_key = None
        self._last_reply = None
        self._open_key = None
        self._open_reply = None
        self._terminal_key = None
        self._terminal_reply = None

    @staticmethod
    def _key(request):
        """提取完整请求身份及载荷用于去重；相同请求产生相同不可变元组。"""
        return (
            request.protocol_version(), request.robot_id_str(), request.client_instance_id_str(),
            request.session_id_str(), request.request_id(), request.operation(),
            tuple(request.targets()), request.step_count(), request.after_action(),
        )

    @staticmethod
    def _reply(request):
        """建立与请求关联的默认失败结果，后续仅在执行成功后设置成功标志。"""
        reply = wire.Reply()
        reply.protocol_version(wire.WIRE_VERSION)
        reply.robot_id(request.robot_id_str())
        reply.client_instance_id(request.client_instance_id_str())
        reply.session_id(request.session_id_str())
        reply.request_id(request.request_id())
        reply.operation(request.operation())
        reply.success(False)
        return reply

    def _state(self, reply):
        """把当前场景的独立快照填入结果；故障由场景显式抛出。"""
        state = self.world.snapshot()
        reply.positions(state.positions)
        reply.velocities(state.velocities)
        reply.sim_time(state.sim_time)
        reply.state_seq(state.state_seq)
        reply.last_action(state.last_action)

    def handle(self, request):
        """校验并执行一条请求，返回关联结果；重复 STEP 不重复推进。

        request 必须为共享 IDL 生成的 Request。协议及场景错误返回失败结果，
        场景运行故障终止会话。例如相同 STEP 连续调用两次返回相同状态序号。
        """
        reply = self._reply(request)
        key = self._key(request)
        try:
            self._validate(request)
            if key == self._terminal_key:
                return wire.Reply(self._terminal_reply)
            if request.operation() == wire.Operation_OPEN:
                return self._open(request, key, reply)
            if request.client_instance_id_str() != self._client or request.session_id_str() != self._session:
                raise ValueError("Unknown client or session")
            if request.operation() == wire.Operation_STOP:
                if request.request_id() <= self._last_id:
                    raise ValueError("STOP cannot reuse an earlier request identity")
                self._active = False
                reply.success(True)
                self._terminal_key, self._terminal_reply = key, wire.Reply(reply)
                return reply
            if not self._active:
                raise ValueError("Session is terminated")
            if request.request_id() == self._last_id:
                if key != self._last_key:
                    raise ValueError("Request identity reused with different payload")
                return wire.Reply(self._last_reply)
            if request.request_id() != self._last_id + 1:
                raise ValueError("Stale or out-of-order request")
            try:
                self._execute(request, reply)
                reply.success(True)
            except (ValueError, RuntimeError) as error:
                reply.error_message(str(error)[:256])
                if isinstance(error, RuntimeError):
                    self._active = False
            self._last_id = request.request_id()
            self._last_key, self._last_reply = key, wire.Reply(reply)
            if request.operation() == wire.Operation_RESET and reply.success():
                self._terminal_key, self._terminal_reply = key, wire.Reply(reply)
            return reply
        except (ValueError, RuntimeError) as error:
            reply.error_message(str(error)[:256])
            if isinstance(error, RuntimeError):
                self._active = False
            return reply

    def _validate(self, request):
        """在消息边界拒绝版本、身份及操作载荷错误，避免触及场景。"""
        if request.protocol_version() != wire.WIRE_VERSION:
            raise ValueError("Protocol version mismatch")
        if request.robot_id_str() != self.robot_id or not request.client_instance_id_str():
            raise ValueError("Device or client identity mismatch")
        if request.request_id() == 0:
            raise ValueError("Request identity must be positive")
        operation = request.operation()
        if operation not in (wire.Operation_OPEN, wire.Operation_CONFIGURE, wire.Operation_SET_TARGET, wire.Operation_READ_STATE,
                             wire.Operation_STEP, wire.Operation_RESET, wire.Operation_STOP,
                             wire.Operation_READ_INPUT):
            raise ValueError("Unknown operation")
        if operation == wire.Operation_OPEN:
            if request.session_id_str():
                raise ValueError("OPEN must not supply a session")
        elif not request.session_id_str():
            raise ValueError("Session identity is required")
        targets = tuple(request.targets())
        if operation != wire.Operation_SET_TARGET and targets:
            raise ValueError("Unexpected targets")
        if len(targets) > wire.MAX_CHANNELS or not all(math.isfinite(value) for value in targets):
            raise ValueError("Invalid targets")
        if operation != wire.Operation_STEP and (request.step_count() or request.after_action()):
            raise ValueError("Unexpected step payload")

    def _open(self, request, key, reply):
        """仅在模型就绪且无人占用时建立会话；重复活动 OPEN 返回原结果。"""
        if self._active:
            if key == self._open_key:
                return wire.Reply(self._open_reply)
            raise ValueError("A controller already owns the active session")
        if key == self._open_key:
            raise ValueError("Cannot reopen a terminated handshake")
        if self.world is None:
            raise ValueError("Model is not ready")
        self.world.snapshot()
        channels = []
        for channel in self.world.channels:
            item = wire.Channel()
            item.name(channel.name)
            item.unit(channel.unit)
            item.lower(channel.lower)
            item.upper(channel.upper)
            channels.append(item)
        self._client = request.client_instance_id_str()
        self._session = str(uuid.uuid4())
        self._active = True
        self._configured = False
        self._last_id = request.request_id()
        reply.session_id(self._session)
        reply.channels(channels)
        reply.timestep(self.world.model.opt.timestep)
        reply.success(True)
        self._open_key, self._open_reply = key, wire.Reply(reply)
        self._last_key, self._last_reply = key, wire.Reply(reply)
        return reply

    def _execute(self, request, reply):
        """执行已关联且顺序正确的请求；仅 STEP 可以推进物理时间。"""
        operation = request.operation()
        if operation == wire.Operation_CONFIGURE:
            reply.targets(self.world.configure())
            self._configured = True
        elif operation == wire.Operation_RESET:
            self.world.reset()
            self._active = False
        else:
            if not self._configured:
                raise ValueError("Session has not been configured")
            if operation == wire.Operation_SET_TARGET:
                reply.targets(self.world.set_targets(request.targets(), request.request_id()))
            elif operation == wire.Operation_STEP:
                self.world.step(request.step_count(), request.after_action())
            elif operation == wire.Operation_READ_INPUT:
                if self.input_source is None:
                    raise ValueError("No operator input source")
                targets = tuple(self.input_source())
                if len(targets) != len(self.world.channels) or any(
                    not math.isfinite(value) or not channel.lower <= value <= channel.upper
                    for value, channel in zip(targets, self.world.channels)
                ):
                    raise ValueError("Invalid complete operator input")
                reply.targets(targets)
        self._state(reply)


def serve(robot_id: str, model: Path, bindings: list[Binding], domain: int,
          stop_event: Event | None = None, *, viewer: bool = False,
          interactive: bool = False) -> None:
    """运行单线程服务，Ctrl+C 或关闭窗口时有序释放资源；加载失败直接退出。

    domain 为 0 至 232 的 DDS 域，其他参数由场景验证。
    stop_event 可由宿主设置以正常退出；None 时由 Ctrl+C 结束。
    viewer 打开显示窗口，interactive 启用独立的操作员输入且要求 viewer 为真。
    例如 serve("demo", Path("scene.xml"), [Binding("arm", "hinge", "drive")], 77)。
    """
    if not 0 <= domain <= 232:
        raise ValueError("DDS domain must be between 0 and 232")
    if interactive and not viewer:
        raise ValueError("Interactive input requires a viewer")
    world = MujocoWorld(model, bindings)
    session = SimulationSession(robot_id, world)
    display = None
    factory = fastdds.DomainParticipantFactory.get_instance()
    participant_qos = fastdds.DomainParticipantQos()
    # 默认公告间隔大于客户端请求预算；保持服务运行后的重连也能及时发现。
    participant_qos.wire_protocol().builtin.discovery_config.leaseDuration_announcementperiod = fastdds.Duration_t(0, 250000000)
    participant = factory.create_participant(domain, participant_qos)
    if participant is None:
        raise RuntimeError("Cannot create DDS participant")
    try:
        if viewer:
            from .viewer import MujocoViewer
            display = MujocoViewer(world, bindings, interactive)
            if interactive:
                session.input_source = display.inputs
        request_type = wire.RequestPubSubType()
        reply_type = wire.ReplyPubSubType()
        supports = [fastdds.TypeSupport(request_type), fastdds.TypeSupport(reply_type)]
        for support in supports:
            if participant.register_type(support) != fastdds.RETCODE_OK:
                raise RuntimeError("Cannot register simulation type")
        requests = participant.create_topic(
            "corobot/simulation/request", request_type.get_name(), fastdds.TopicQos())
        replies = participant.create_topic(
            "corobot/simulation/reply", reply_type.get_name(), fastdds.TopicQos())
        subscriber = participant.create_subscriber(fastdds.SubscriberQos())
        publisher = participant.create_publisher(fastdds.PublisherQos())
        if any(value is None for value in (requests, replies, subscriber, publisher)):
            raise RuntimeError("Cannot create DDS entities")
        reader_qos = fastdds.DataReaderQos()
        writer_qos = fastdds.DataWriterQos()
        for qos in (reader_qos, writer_qos):
            qos.reliability().kind = fastdds.RELIABLE_RELIABILITY_QOS
            qos.reliability().max_blocking_time = fastdds.Duration_t(0, 100000000)
            qos.durability().kind = fastdds.VOLATILE_DURABILITY_QOS
            qos.history().depth = 8
            qos.resource_limits().max_samples = 8
            qos.resource_limits().max_instances = 1
            qos.resource_limits().max_samples_per_instance = 8
            qos.resource_limits().allocated_samples = 8
            qos.data_sharing().off()
        reader = subscriber.create_datareader(requests, reader_qos)
        writer = publisher.create_datawriter(replies, writer_qos)
        if reader is None or writer is None:
            raise RuntimeError("Cannot create DDS endpoints")
        print(f"READY {robot_id}", flush=True)
        next_frame = 0.0
        while stop_event is None or not stop_event.is_set():
            if display is not None:
                if not display.handle.is_running():
                    break
                if time.monotonic() >= next_frame:
                    display.sync()
                    # 显示按约 60 Hz 刷新；物理步长仍仅由 STEP 决定。
                    next_frame = time.monotonic() + 1 / 60
            request = wire.Request()
            info = fastdds.SampleInfo()
            if reader.take_next_sample(request, info) == fastdds.RETCODE_OK and info.valid_data:
                reply = session.handle(request)
                if writer.write(reply) != fastdds.RETCODE_OK:
                    raise RuntimeError("Cannot publish operation result")
            else:
                time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if display is not None:
                display.close()
        finally:
            participant.delete_contained_entities()
            factory.delete_participant(participant)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--interactive", action="store_true")
    args = parser.parse_args()
    config = json.loads(args.config.read_text(encoding="utf-8"))
    serve(config["robot_id"], args.config.parent / config["model"],
          [Binding(**binding) for binding in config["channels"]], config["domain"],
          viewer=args.viewer, interactive=args.interactive)
