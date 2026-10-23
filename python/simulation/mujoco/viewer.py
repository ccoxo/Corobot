"""在独立显示副本上接收交互输入，避免窗口直接修改协议拥有的物理状态。"""

import copy
from threading import Event, Lock, Thread

import mujoco
import mujoco.viewer
import numpy as np

from .world import Binding, MujocoWorld


class MujocoViewer:
    """服务线程发布快照，显示线程独占副本；渲染等待不会阻塞 DDS 或物理推进。"""

    def __init__(self, world: MujocoWorld, bindings: list[Binding], interactive: bool):
        """启动独立显示窗口；interactive 为真时保留关节目标滑块的输入。

        模型和初态复制自 world，不共享可变状态；窗口创建错误直接传播。
        例如 MujocoViewer(world, bindings, True) 为主手创建交互窗口。
        """
        self.world = world
        self.interactive = interactive
        self.model = copy.copy(world.model)
        self.data = mujoco.MjData(self.model)
        self._signature = mujoco.mjtState.mjSTATE_INTEGRATION
        self._latest = np.empty(mujoco.mj_stateSize(self.model, self._signature))
        mujoco.mj_getState(world.model, world.data, self._latest, self._signature)
        mujoco.mj_setState(self.model, self.data, self._latest, self._signature)
        mujoco.mj_forward(self.model, self.data)
        self.actuators = [self.model.actuator(binding.actuator).id for binding in bindings]
        self._inputs = self.data.ctrl[self.actuators].copy()
        self._lower = [channel.lower for channel in world.channels]
        self._upper = [channel.upper for channel in world.channels]
        self._lock = Lock()
        self._stop = Event()
        self._error = None
        self.handle = mujoco.viewer.launch_passive(
            self.model, self.data, show_left_ui=False, show_right_ui=interactive)
        self._thread = Thread(target=self._render, daemon=True)
        self._thread.start()

    def sync(self) -> None:
        """发布最新实测快照；仅短暂交换引用，不等待渲染或窗口事件。"""
        state = np.empty_like(self._latest)
        mujoco.mj_getState(self.world.model, self.world.data, state, self._signature)
        with self._lock:
            if self._error is not None:
                raise RuntimeError(f"Viewer failed: {self._error}") from self._error
            self._latest = state

    def _render_frame(self) -> None:
        """仅在显示线程刷新独立副本并采集输入；不访问源世界。"""
        with self._lock:
            state = self._latest
        with self.handle.lock():
            mujoco.mj_setState(self.model, self.data, state, self._signature)
            mujoco.mj_forward(self.model, self.data)
            if self.interactive:
                self.data.ctrl[self.actuators] = self._inputs
        self.handle.sync()
        with self.handle.lock():
            values = self.data.ctrl[self.actuators]
            if not np.isfinite(values).all():
                raise ValueError("Non-finite operator input")
            # 窗口滑块会将端点显示值舍入；在输入边界裁剪回关节与执行器的精确交集。
            inputs = np.clip(values, self._lower, self._upper)
        with self._lock:
            self._inputs = inputs

    def _render(self) -> None:
        """以约 60 Hz 刷新显示；异常传给服务线程，禁止静默丢失显示故障。"""
        try:
            while not self._stop.is_set() and self.handle.is_running():
                self._render_frame()
                self._stop.wait(1 / 60)
        except Exception as error:
            with self._lock:
                self._error = error

    def inputs(self) -> tuple[float, ...]:
        """返回上次刷新得到的独立操作员目标；不读取或修改物理世界。"""
        with self._lock:
            if self._error is not None:
                raise RuntimeError(f"Viewer failed: {self._error}") from self._error
            return tuple(float(value) for value in self._inputs)

    def close(self) -> None:
        """关闭显示窗口并释放渲染资源。"""
        self._stop.set()
        self.handle.close()
        self._thread.join(timeout=5)
        if self._thread.is_alive():
            raise RuntimeError("Viewer thread did not stop within 5 seconds")
