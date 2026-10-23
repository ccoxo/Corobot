"""使用生成的协议类型验证会话状态机和副作用去重。"""

import unittest
import Simulation as wire

from simulation.mujoco.server import SimulationSession
from simulation.mujoco.world import MujocoWorld
from test_world import BINDINGS, SCENE


class SessionTests(unittest.TestCase):
    """验证严格请求顺序、单客户端和终止会话隔离。"""

    def setUp(self):
        """建立独立场景但暂不建立控制会话。"""
        self.world = MujocoWorld(SCENE, BINDINGS)
        self.server = SimulationSession("demo", self.world)
        self.session = ""

    def request(self, operation, request_id, targets=(), count=0, after=0, client="client"):
        """创建当前会话的请求；例如 request(OPEN, 1) 创建初始握手。"""
        request = wire.Request()
        request.protocol_version(wire.WIRE_VERSION)
        request.robot_id("demo")
        request.client_instance_id(client)
        request.session_id("" if operation == wire.Operation_OPEN else self.session)
        request.operation(operation)
        request.request_id(request_id)
        request.targets(targets)
        request.step_count(count)
        request.after_action(after)
        return request

    def connect(self):
        """执行 OPEN 和 CONFIGURE，返回原始 OPEN 供重复请求验证。"""
        request = self.request(wire.Operation_OPEN, 1)
        reply = self.server.handle(request)
        self.assertTrue(reply.success(), reply.error_message_str())
        self.session = reply.session_id_str()
        self.assertTrue(self.server.handle(self.request(wire.Operation_CONFIGURE, 2)).success())
        return request

    def test_not_ready_and_competing_open(self):
        """验证模型未就绪、重复 OPEN 和竞争客户端。"""
        pending = SimulationSession("demo", None)
        self.assertFalse(pending.handle(self.request(wire.Operation_OPEN, 1)).success())
        original = self.connect()
        duplicate = self.server.handle(original)
        self.assertEqual(duplicate.session_id_str(), self.session)
        self.assertFalse(self.server.handle(self.request(wire.Operation_OPEN, 1, client="other")).success())

    def test_target_step_and_duplicate(self):
        """验证目标确认与实际运动分离、重复步进无副作用及变更载荷被拒绝。"""
        self.connect()
        accepted = self.server.handle(self.request(wire.Operation_SET_TARGET, 3, targets=[0.8, 0.1]))
        self.assertTrue(accepted.success())
        self.assertEqual(tuple(accepted.targets()), (0.8, 0.1))
        self.assertEqual(tuple(accepted.positions()), (0.2, -0.1))
        request = self.request(wire.Operation_STEP, 4, count=10, after=3)
        first = self.server.handle(request)
        duplicate = self.server.handle(request)
        self.assertTrue(first.success(), first.error_message_str())
        self.assertEqual(first.sim_time(), duplicate.sim_time())
        self.assertEqual(first.state_seq(), 1)
        self.assertAlmostEqual(first.sim_time(), 0.01)
        self.assertFalse(self.server.handle(self.request(wire.Operation_STEP, 4, count=11, after=3)).success())
        self.assertFalse(self.server.handle(self.request(wire.Operation_READ_STATE, 3)).success())
        self.assertEqual(self.world.snapshot().sim_time, first.sim_time())

    def test_unapplied_action_and_out_of_order(self):
        """验证错误动作依赖、跳号及错误会话不会推进。"""
        self.connect()
        self.assertFalse(self.server.handle(self.request(wire.Operation_STEP, 3, count=1, after=99)).success())
        self.assertFalse(self.server.handle(self.request(wire.Operation_READ_STATE, 5)).success())
        wrong = self.request(wire.Operation_READ_STATE, 4)
        wrong.session_id("old")
        self.assertFalse(self.server.handle(wrong).success())
        self.assertEqual(self.world.snapshot().sim_time, 0)

    def test_stop_with_gap_and_late_action(self):
        """验证 STOP 可跳过超时请求、重复停止及停止后的迟到动作拒绝。"""
        original = self.connect()
        stop = self.request(wire.Operation_STOP, 100)
        self.assertTrue(self.server.handle(stop).success())
        self.assertTrue(self.server.handle(stop).success())
        self.assertFalse(self.server.handle(self.request(wire.Operation_SET_TARGET, 101, [0.8, 0.1])).success())
        self.assertFalse(self.server.handle(original).success())
        previous = self.session
        reopened = self.server.handle(self.request(wire.Operation_OPEN, 102))
        self.assertTrue(reopened.success())
        self.assertNotEqual(previous, reopened.session_id_str())
        self.assertFalse(self.server.handle(self.request(wire.Operation_READ_STATE, 103)).success())

    def test_reset_and_restart(self):
        """验证重置终止旧会话、重复重置不影响新动作及进程重启隔离。"""
        self.connect()
        self.server.handle(self.request(wire.Operation_SET_TARGET, 3, [0.8, 0.1]))
        self.server.handle(self.request(wire.Operation_STEP, 4, count=10, after=3))
        reset = self.request(wire.Operation_RESET, 5)
        self.assertTrue(self.server.handle(reset).success())
        self.assertEqual(self.world.snapshot().positions, (0.2, -0.1))
        reopened = self.server.handle(self.request(wire.Operation_OPEN, 6))
        self.session = reopened.session_id_str()
        self.server.handle(self.request(wire.Operation_CONFIGURE, 7))
        self.server.handle(self.request(wire.Operation_SET_TARGET, 8, [0.4, 0.2]))
        self.assertTrue(self.server.handle(reset).success())
        self.assertEqual(tuple(self.world.data.ctrl), (0.4, 0.2))
        restarted = SimulationSession("demo", MujocoWorld(SCENE, BINDINGS))
        self.assertFalse(restarted.handle(self.request(wire.Operation_STEP, 9, count=1, after=8)).success())

    def test_operator_input_is_read_only_and_deduplicated(self):
        """输入采样不下发、不推进；重复请求保留首次输入快照。"""
        values = [0.8, 0.1]
        self.server.input_source = lambda: tuple(values)
        self.connect()
        before = self.world.snapshot()
        controls = self.world.data.ctrl.copy()
        request = self.request(wire.Operation_READ_INPUT, 3)
        reply = self.server.handle(request)
        self.assertTrue(reply.success(), reply.error_message_str())
        self.assertEqual(tuple(reply.targets()), (0.8, 0.1))
        values[0] = 0.4
        duplicate = self.server.handle(request)
        self.assertEqual(tuple(duplicate.targets()), (0.8, 0.1))
        updated = self.server.handle(self.request(wire.Operation_READ_INPUT, 4))
        self.assertEqual(tuple(updated.targets()), (0.4, 0.1))
        self.assertEqual(self.world.snapshot(), before)
        self.assertEqual(tuple(self.world.data.ctrl), tuple(controls))

    def test_invalid_operator_input_and_unavailable_source(self):
        """无输入源、局部、非有限及越界输入均不能产生成功结果或物理副作用。"""
        self.connect()
        before = self.world.snapshot()
        self.assertFalse(self.server.handle(self.request(wire.Operation_READ_INPUT, 3)).success())
        for request_id, values in enumerate([(0.4,), (float("nan"), 0.1), (0.4, 3.0)], 4):
            self.server.input_source = lambda: values
            reply = self.server.handle(self.request(wire.Operation_READ_INPUT, request_id))
            self.assertFalse(reply.success())
            self.assertEqual(self.world.snapshot(), before)


if __name__ == "__main__":
    unittest.main()
