"""验证真实 MuJoCo 场景的目标、步进及故障契约。"""

from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import mujoco

from simulation.mujoco.world import Binding, MujocoWorld


SCENE = Path(__file__).resolve().parents[2] / "examples/mujoco_teleoperation/scene.xml"
BINDINGS = [Binding("arm", "hinge", "hinge_drive"), Binding("carriage", "slide", "slide_drive")]


class WorldTests(unittest.TestCase):
    """使用实际物理模型验证步进不会被目标写入或状态读取替代。"""

    def setUp(self):
        """为每个用例创建独立的非零初态场景。"""
        self.world = MujocoWorld(SCENE, BINDINGS)

    def test_initial_target_and_owned_snapshot(self):
        """验证初态对齐、目标写入不瞬移及返回快照的所有权。"""
        initial = self.world.snapshot()
        self.assertEqual(initial.positions, (0.2, -0.1))
        np.testing.assert_array_equal(self.world.data.ctrl, initial.positions)
        self.world.set_targets([0.8, 0.1], 1)
        self.assertEqual(self.world.snapshot().positions, initial.positions)
        self.assertEqual(self.world.snapshot().sim_time, 0)
        first = self.world.step(1, 1)
        self.assertNotEqual(first.positions, initial.positions)
        self.assertLess(first.positions[0], 0.8)
        self.assertEqual(initial.positions, (0.2, -0.1))

    def test_invalid_targets_are_atomic(self):
        """验证任一通道非法时全部目标保持不变。"""
        before = self.world.data.ctrl.copy()
        for values in ([0.3], [0.3, np.nan], [0.3, 2.0]):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.world.set_targets(values, 1)
            np.testing.assert_array_equal(self.world.data.ctrl, before)

    def test_steps_reads_and_replay(self):
        """验证精确步数、读取不推进、重置重放和模型跟随误差。"""
        results = []
        for _ in range(2):
            self.world.reset()
            self.world.set_targets([0.8, 0.1], 1)
            results.append(self.world.step(1000, 1))
            self.assertEqual(self.world.snapshot(), results[-1])
        self.assertAlmostEqual(results[0].sim_time, 1.0, places=12)
        self.assertEqual(results[0].state_seq, 1)
        np.testing.assert_allclose(results[0].positions, results[1].positions, atol=1e-12, rtol=0)
        np.testing.assert_allclose(results[0].positions, [0.8, 0.1], atol=0.001, rtol=0)

    def test_invalid_steps_do_not_advance(self):
        """验证步数和动作依赖边界。"""
        for count, action in [(0, 1), (1001, 1), (1.5, 1), (True, 1), (1, 0), (1, 9)]:
            with self.subTest(count=count, action=action), self.assertRaises(ValueError):
                self.world.step(count, action)
        self.assertEqual(self.world.snapshot().sim_time, 0)

    def test_invalid_state_and_automatic_reset_fail(self):
        """验证非有限状态及被模拟的自动恢复均不能产生成功结果。"""
        self.world.data.qpos[0] = np.nan
        with self.assertRaises(RuntimeError):
            self.world.snapshot()
        self.world.reset()
        self.world.set_targets([0.8, 0.1], 1)
        with patch("mujoco.mj_step", side_effect=lambda model, data: setattr(data, "time", 0)):
            with self.assertRaises(RuntimeError):
                self.world.step(2, 1)
        with self.assertRaises(RuntimeError):
            self.world.snapshot()

    def test_mapping_rejections(self):
        """验证名称缺失、重复绑定以及非单位传动和力矩执行器被拒绝。"""
        for bindings in ([Binding("arm", "missing", "hinge_drive")],
                         [BINDINGS[0], BINDINGS[0]]):
            with self.assertRaises(ValueError):
                MujocoWorld(SCENE, bindings)
        xml = SCENE.read_text(encoding="utf-8")
        variants = [
            xml.replace('joint="hinge" kp=', 'joint="hinge" gear="2" kp='),
            xml.replace('<position name="hinge_drive" joint="hinge" kp="80" kv="4"',
                        '<motor name="hinge_drive" joint="hinge"'),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "invalid.xml"
            for variant in variants:
                path.write_text(variant, encoding="utf-8")
                with self.assertRaises(ValueError):
                    MujocoWorld(path, BINDINGS)

    def test_native_engine_failure_is_reported(self):
        """验证原生引擎异常转换为会话可返回的运行时故障，并锁定场景。"""
        self.world.set_targets([0.8, 0.1], 1)
        with patch("mujoco.mj_step", side_effect=mujoco.FatalError("engine failed")):
            with self.assertRaisesRegex(RuntimeError, "engine failed"):
                self.world.step(1, 1)
        with self.assertRaises(RuntimeError):
            self.world.snapshot()


if __name__ == "__main__":
    unittest.main()
