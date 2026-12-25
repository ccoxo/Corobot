"""管理单线程拥有的 MuJoCo 场景，所有物理推进均由显式调用触发。"""

from dataclasses import dataclass
from pathlib import Path
import math

import mujoco
import numpy as np


@dataclass(frozen=True)
class Binding:
    """声明协议通道与模型关节、位置执行器的显式绑定。"""

    name: str
    joint: str
    actuator: str


@dataclass(frozen=True)
class Channel:
    """保存通道名称、SI 位置单位以及模型接受的有限目标范围。"""

    name: str
    unit: str
    lower: float
    upper: float


@dataclass(frozen=True)
class State:
    """保存同一时刻的独立快照，位置及速度采用通道对应的 SI 单位。"""

    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    sim_time: float
    state_seq: int
    last_action: int


class MujocoWorld:
    """独占模型与数据；调用方必须将所有调用串行安排在同一工作线程。"""

    def __init__(self, model_path: Path, bindings: list[Binding]):
        """加载模型并验证单自由度、单位直接传动的位置执行器。

        model_path 为现存 MJCF 文件，bindings 为 1 至 32 个唯一通道。
        不支持的映射或范围抛出 ValueError，模型加载错误由 MuJoCo 报告。
        示例：MujocoWorld(Path("scene.xml"), [Binding("arm", "joint", "drive")])。
        """
        if not 1 <= len(bindings) <= 32:
            raise ValueError("Expected between 1 and 32 channels")
        for field in ("name", "joint", "actuator"):
            values = [getattr(binding, field) for binding in bindings]
            if len(set(values)) != len(values) or any(not value for value in values):
                raise ValueError(f"Empty or duplicate {field}")
        self.model = mujoco.MjModel.from_xml_path(str(Path(model_path).resolve()))
        self.data = mujoco.MjData(self.model)
        if not math.isfinite(self.model.opt.timestep) or self.model.opt.timestep <= 0:
            raise ValueError("Model timestep must be finite and positive")
        self._qpos = []
        self._qvel = []
        self._actuators = []
        channels = []
        for binding in bindings:
            if len(binding.name.encode("utf-8")) > 64:
                raise ValueError("Channel name exceeds protocol capacity")
            joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, binding.joint)
            actuator = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, binding.actuator
            )
            if joint < 0 or actuator < 0:
                raise ValueError("Joint or actuator not found")
            kind = int(self.model.jnt_type[joint])
            if kind not in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
                raise ValueError("Only hinge and slide joints are supported")
            model = self.model
            # 固定增益和仿射偏置必须构成位置伺服，避免将力矩输入误认成位置目标。
            gain = model.actuator_gainprm[actuator]
            bias = model.actuator_biasprm[actuator]
            if (
                int(model.actuator_trntype[actuator]) != int(mujoco.mjtTrn.mjTRN_JOINT)
                or int(model.actuator_trnid[actuator, 0]) != joint
                or not np.array_equal(model.actuator_gear[actuator], [1, 0, 0, 0, 0, 0])
                or int(model.actuator_dyntype[actuator]) != int(mujoco.mjtDyn.mjDYN_NONE)
                or int(model.actuator_gaintype[actuator]) != int(mujoco.mjtGain.mjGAIN_FIXED)
                or int(model.actuator_biastype[actuator]) != int(mujoco.mjtBias.mjBIAS_AFFINE)
                or not np.isfinite(gain).all()
                or not np.isfinite(bias).all()
                or gain[0] <= 0
                or np.any(gain[1:] != 0)
                or bias[0] != 0
                or bias[1] != -gain[0]
                or bias[2] > 0
                or np.any(bias[3:] != 0)
            ):
                raise ValueError("Unsupported position actuator")
            lower, upper = -math.inf, math.inf
            if model.jnt_limited[joint]:
                lower, upper = model.jnt_range[joint]
            if model.actuator_ctrllimited[actuator]:
                limits = model.actuator_ctrlrange[actuator]
                lower, upper = max(lower, limits[0]), min(upper, limits[1])
            if not math.isfinite(lower) or not math.isfinite(upper) or lower > upper:
                raise ValueError("Model must provide a finite feasible target range")
            channels.append(Channel(binding.name, "rad" if kind == int(mujoco.mjtJoint.mjJNT_HINGE)
                                    else "m", float(lower), float(upper)))
            self._qpos.append(int(model.jnt_qposadr[joint]))
            self._qvel.append(int(model.jnt_dofadr[joint]))
            self._actuators.append(actuator)
        self.channels = tuple(channels)
        self.reset()

    def reset(self) -> State:
        """恢复首个关键帧（若存在）或模型默认初态，并返回时间为零的独立快照。"""
        if self.model.nkey:
            mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        else:
            mujoco.mj_resetData(self.model, self.data)
        self.data.time = 0
        self._state_seq = 0
        self._last_action = 0
        self._fault = False
        mujoco.mj_forward(self.model, self.data)
        self.configure()
        return self.snapshot()

    def configure(self) -> tuple[float, ...]:
        """将目标对齐当前位置且不推进时间；不可接受的初态抛出 ValueError。"""
        self._require_valid()
        return self.set_targets(self.data.qpos[self._qpos], 0)

    def set_targets(self, values, request_id: int) -> tuple[float, ...]:
        """完整校验目标后一次写入控制量；不移动关节，不推进时间。

        values 必须按通道顺序提供有限位置值，request_id 为已关联的动作序号。
        长度、有限性或范围不合法抛出 ValueError，故障场景抛出 RuntimeError。
        示例：set_targets([0.3, 0.1], 5) 返回 (0.3, 0.1)。
        """
        self._require_valid()
        targets = np.asarray(values, dtype=np.float64)
        if targets.shape != (len(self.channels),) or not np.isfinite(targets).all():
            raise ValueError("Invalid target dimensions or non-finite values")
        if any(value < channel.lower or value > channel.upper
               for value, channel in zip(targets, self.channels)):
            raise ValueError("Target is outside the negotiated model range")
        self.data.ctrl[self._actuators] = targets
        self._last_action = request_id
        return tuple(float(value) for value in targets)

    def snapshot(self) -> State:
        """读取完整独立状态，不改变时间或状态序号；故障时抛出 RuntimeError。"""
        self._require_valid()
        return State(
            tuple(float(value) for value in self.data.qpos[self._qpos]),
            tuple(float(value) for value in self.data.qvel[self._qvel]),
            float(self.data.time), self._state_seq, self._last_action,
        )

    def step(self, count: int, after_action: int) -> State:
        """推进 1 至 1000 个固定物理步，依赖必须是最近已应用的非零动作序号。

        参数或依赖错误抛出 ValueError；异常数值、警告或自动恢复抛出 RuntimeError，
        并使场景失效。例如 step(10, 5) 在步长为 0.001 秒时推进 0.01 秒。
        """
        self._require_valid()
        if type(count) is not int or not 1 <= count <= 1000:
            raise ValueError("Step count must be an integer between 1 and 1000")
        if after_action == 0 or after_action != self._last_action:
            raise ValueError("Step depends on an unapplied action")
        before = float(self.data.time)
        warnings = self.data.warning.number.copy()
        try:
            for _ in range(count):
                mujoco.mj_step(self.model, self.data)
                self._require_valid()
                if np.any(self.data.warning.number != warnings):
                    raise RuntimeError("MuJoCo emitted a simulation warning")
            expected = before + count * self.model.opt.timestep
            if not math.isclose(self.data.time, expected, rel_tol=1e-12, abs_tol=1e-12):
                raise RuntimeError("MuJoCo unexpectedly changed simulation time")
            self._state_seq += 1
            return self.snapshot()
        except Exception as error:
            self._fault = True
            raise RuntimeError(f"MuJoCo step failed: {error}") from error

    def _require_valid(self) -> None:
        """拒绝已失效场景或非有限状态；例如 qpos 中出现 NaN 时锁定故障并报错。"""
        if self._fault:
            raise RuntimeError("World is faulted; explicit reset is required")
        if not all(np.isfinite(values).all() for values in
                   (self.data.qpos, self.data.qvel, self.data.qacc,
                    self.data.ctrl, self.data.time)):
            self._fault = True
            raise RuntimeError("MuJoCo state is non-finite")
