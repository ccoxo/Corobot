"""验证共享 IDL 的双进程往返及 MuJoCo 无界面步进。"""

import argparse
import contextlib
import os
from pathlib import Path
import subprocess
import sys
import time


def run(prefix: Path, client: Path) -> None:
    """运行依赖冒烟实验；失败抛出异常，成功输出往返内容及仿真时间。

    prefix 为依赖安装目录，client 为已构建的 C++ 可执行文件。
    示例：run(Path(".tools/simulation-install"), Path("build-smoke/corobot_dds_smoke.exe"))。
    """
    sys.path.insert(0, str(prefix / "lib" / "site-packages"))
    os.environ["PATH"] = str(prefix / "bin") + os.pathsep + os.environ["PATH"]
    # 冒烟实验验证常规序列化通信，不依赖系统目录中的共享内存段。
    os.environ["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
    with contextlib.ExitStack() as stack:
        if os.name == "nt":
            stack.enter_context(os.add_dll_directory(str(prefix / "bin")))
        import fastdds
        import Probe
        import mujoco

        model = mujoco.MjModel.from_xml_string(
            '<mujoco><worldbody><body><joint/><geom size=".1"/>'
            '</body></worldbody></mujoco>'
        )
        data = mujoco.MjData(model)
        mujoco.mj_step(model, data)
        if data.time != model.opt.timestep:
            raise RuntimeError("MuJoCo did not advance exactly one step")
        print(f"MuJoCo {mujoco.__version__}: time={data.time}", flush=True)

        factory = fastdds.DomainParticipantFactory.get_instance()
        participant = factory.create_participant(77, fastdds.DomainParticipantQos())
        if participant is None:
            raise RuntimeError("Cannot create DDS participant")
        stack.callback(factory.delete_participant, participant)
        stack.callback(participant.delete_contained_entities)
        topic_type = Probe.ProbePubSubType()
        support = fastdds.TypeSupport(topic_type)
        if participant.register_type(support) != fastdds.RETCODE_OK:
            raise RuntimeError("Cannot register Probe type")
        request_topic = participant.create_topic(
            "corobot/smoke/request", topic_type.get_name(), fastdds.TopicQos()
        )
        reply_topic = participant.create_topic(
            "corobot/smoke/reply", topic_type.get_name(), fastdds.TopicQos()
        )
        publisher = participant.create_publisher(fastdds.PublisherQos())
        subscriber = participant.create_subscriber(fastdds.SubscriberQos())
        if any(item is None for item in (request_topic, reply_topic, publisher, subscriber)):
            raise RuntimeError("Cannot create DDS entities")
        reader_qos = fastdds.DataReaderQos()
        reader_qos.reliability().kind = fastdds.RELIABLE_RELIABILITY_QOS
        reader_qos.data_sharing().off()
        writer_qos = fastdds.DataWriterQos()
        writer_qos.reliability().kind = fastdds.RELIABLE_RELIABILITY_QOS
        writer_qos.reliability().max_blocking_time = fastdds.Duration_t(0, 200000000)
        writer_qos.data_sharing().off()
        reader = subscriber.create_datareader(request_topic, reader_qos)
        writer = publisher.create_datawriter(reply_topic, writer_qos)
        if reader is None or writer is None:
            raise RuntimeError("Cannot create DDS endpoints")
        process = subprocess.Popen([str(client)])
        try:
            # 与 C++ 的预算一致，进程异常也必须在有限时间内结束测试。
            deadline = time.monotonic() + 15
            request = Probe.Probe()
            info = fastdds.SampleInfo()
            while time.monotonic() < deadline:
                if reader.take_next_sample(request, info) == fastdds.RETCODE_OK and info.valid_data:
                    break
                if process.poll() is not None:
                    raise RuntimeError("C++ client exited before sending a request")
                time.sleep(0.01)
            else:
                raise TimeoutError("C++ request timed out")
            if (request.request_id(), request.value(), request.message_str()) != (41, 1.25, "cpp"):
                raise RuntimeError("C++ request did not preserve expected values")
            request.request_id(42)
            request.value(2.5)
            request.message("python")
            if writer.write(request) != fastdds.RETCODE_OK:
                raise RuntimeError("Python reply write failed")
            if process.wait(timeout=max(0.01, deadline - time.monotonic())) != 0:
                raise RuntimeError("C++ reply validation failed")
        finally:
            if process.poll() is None:
                process.kill()
                process.wait(timeout=5)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path, required=True)
    parser.add_argument("--client", type=Path, required=True)
    arguments = parser.parse_args()
    run(arguments.prefix.resolve(), arguments.client.resolve())
