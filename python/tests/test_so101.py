"""验证原始 SO101 模型及交互显示副本的物理隔离。"""

from contextlib import nullcontext
import json
from pathlib import Path
from threading import Event
import unittest
from unittest.mock import patch

import numpy as np

from simulation.mujoco.world import Binding, MujocoWorld
from simulation.mujoco.viewer import MujocoViewer


CONFIG = Path(__file__).resolve().parents[2] / "examples/so101_teleoperation/scene.json"


class SO101Tests(unittest.TestCase):
    """使用实际六关节模型验证单位、动力学和输入隔离。"""

    def setUp(self):
        """从示例唯一场景配置创建独立 SO101 世界。"""
        config = json.loads(CONFIG.read_text(encoding="utf-8"))
        self.bindings = [Binding(**binding) for binding in config["channels"]]
        self.world = MujocoWorld(CONFIG.parent / config["leader"]["model"], self.bindings)

    def test_six_joint_model_and_reset(self):
        """六个通道均为 rad；目标不瞬移，固定步进可跟随且重置可复现。"""
        self.assertEqual(len(self.world.channels), 6)
        self.assertTrue(all(channel.unit == "rad" for channel in self.world.channels))
        goal = [0.15, -0.15, 0.2, 0.15, 0.2, 0.5]
        samples = []
        for _ in range(2):
            initial = self.world.reset()
            self.world.set_targets(goal, 1)
            self.assertEqual(self.world.snapshot(), type(initial)(
                initial.positions, initial.velocities, 0, 0, 1))
            result = self.world.step(400, 1)
            self.assertAlmostEqual(result.sim_time, 2.0)
            np.testing.assert_allclose(result.positions, goal, atol=0.003, rtol=0)
            samples.append(result.positions)
        np.testing.assert_allclose(samples[0], samples[1], atol=1e-12, rtol=0)

    def test_viewer_input_cannot_modify_physics(self):
        """窗口端改动 ctrl、姿态或积分参数时，仅操作员目标被读取。"""
        with patch("simulation.mujoco.viewer.mujoco.viewer.launch_passive") as launch, \
                patch("simulation.mujoco.viewer.Thread") as thread:
            thread.return_value.is_alive.return_value = False
            handle = launch.return_value
            handle.lock.side_effect = nullcontext
            display = MujocoViewer(self.world, self.bindings, True)
            before = self.world.snapshot()

            def edit_window():
                """模拟窗口同步期间产生的用户编辑。"""
                display.data.ctrl[:] = 0.25
                display.data.qpos[:] = 0.4
                display.model.opt.timestep = 0.1

            handle.sync.side_effect = edit_window
            display.sync()
            display._render_frame()
            self.assertEqual(display.inputs(), (0.25,) * 6)
            self.assertEqual(self.world.snapshot(), before)
            self.assertEqual(self.world.model.opt.timestep, 0.005)
            np.testing.assert_array_equal(self.world.data.ctrl, np.zeros(6))
            handle.sync.side_effect = None
            display.sync()
            display._render_frame()
            self.assertEqual(display.inputs(), (0.25,) * 6)
            np.testing.assert_array_equal(display.data.qpos, self.world.data.qpos)
            handle.sync.side_effect = lambda: display.data.ctrl.fill(9.0)
            display.sync()
            display._render_frame()
            self.assertEqual(display.inputs(), tuple(channel.upper for channel in self.world.channels))
            display.close()
            handle.close.assert_called_once()

    def test_render_wait_does_not_block_simulation(self):
        """模拟渲染阻塞期间，服务仍能推进并发布新状态；显示线程随后正常退出。"""
        entered, release = Event(), Event()
        with patch("simulation.mujoco.viewer.mujoco.viewer.launch_passive") as launch:
            handle = launch.return_value
            handle.lock.side_effect = nullcontext
            handle.is_running.return_value = True

            def blocked_frame():
                """阻塞显示同步，直到测试显式放行。"""
                entered.set()
                release.wait(3)

            handle.sync.side_effect = blocked_frame
            display = MujocoViewer(self.world, self.bindings, True)
            try:
                self.assertTrue(entered.wait(2))
                self.world.set_targets([0.1] * 6, 1)
                self.assertAlmostEqual(self.world.step(4, 1).sim_time, 0.02)
                display.sync()
                self.assertFalse(release.is_set())
                self.assertEqual(display.inputs(), (0.0,) * 6)
            finally:
                release.set()
                display.close()


if __name__ == "__main__":
    unittest.main()
