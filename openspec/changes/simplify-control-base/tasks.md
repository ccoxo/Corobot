# Tasks

## 1. 重写纯动作处理接口

- [x] 1.1 将 `hal/control/include/control.hpp` 重写为仅包含虚析构与非 const `process(const TeleoperatorAction& action_in)` 的抽象 Control，删除 ActionMapper 和旧 map 接口；通过编译期抽象性、虚析构检查及无需设备的最小子类验证公共头文件。
- [x] 1.2 将 ChannelMapping、ChannelMapper 整理到 `channel_mapper.hpp` 与 `channel_mapper.cpp`，使其继承 Control，输入统一为 `action_in`，结果统一为 `action_out`；迁移转换测试并覆盖比例偏置、名称和单位、float32/float64、缺失或重复映射、非法输入与溢出，验证输入不变及返回值独立。
- [x] 1.3 更新 `hal/control/tests.cpp` 和 CMake，只保留处理职责的测试与源文件；增加简单有状态子类通过 Control 引用连续处理的测试，验证 1.0、2.0 输入依次输出累计值 1.0、3.0，首个返回值不变，并运行控制测试目标。
- [x] 1.4 在声明处补齐简体中文功能与异常契约，在 README 中更新 control 模块说明并展示 `action_in -> process -> action_out`；检查文档与实际签名一致且不声称 Control 管理设备或周期。

## 2. 迁移外部会话和现有示例

- [x] 2.1 将 TeleoperationSession、CycleResult、control_steps 移至 `examples/common/teleoperation.hpp` 与 `.cpp`，会话接收 Control 引用并使用 `action_in`、`action_out` 串联处理；将原会话测试迁至 `tests/teleoperation/`，验证周期顺序、各阶段失败后停止、连接失败清理、借用连接及幂等停止，并验证请求、确认、观测可取不同值。
- [x] 2.2 将 TrajectoryTeleoperator 移至 MuJoCo 示例的独立头文件与源文件；迁移轨迹和步数测试，验证重连重放、轨迹耗尽及非法周期拒绝，确保这些代码和接口已从 `hal/control` 移除。
- [x] 2.3 删除被替换的 `hal/control/control.cpp`，更新根目录及相关 CMake，为示例支持代码、测试和两个示例接线；验证默认关闭仿真时控制与编排测试均能构建运行，且 `corobot_control` 不反向依赖示例支持目标。
- [x] 2.4 迁移两个示例的头文件、命名空间和处理调用，统一处理边界的 `action_in` / `action_out` 命名；更新 `docs/simulation-contract.md` 和 `docs/so101-simulation.md`，构建两个示例，并检查活动源码与当前使用说明没有残留 ActionMapper 或旧 map 调用。

## 3. 集成回归

- [x] 3.1 在仓库根目录运行 `cmake --build build-release` 和 `ctest --test-dir build-release --output-on-failure`，必要时使用已有 MSVC 环境包装；记录本次结果，确认全部默认回归通过。
- [ ] 3.2 构建已配置的 `build-simulation-verify` 并运行其完整 CTest，执行已有 MuJoCo 双进程重放和 SO101 `--auto` 验收；确认重放容差、跟随误差阈值及失败退出行为未退化，缺少依赖时明确记录未验证项。
- [x] 3.3 检查最终 diff、活动源码引用和公开接口，确认 Control 仅有输入处理输出职责、命名符合 `action_in` / `action_out`、无兼容包装或新增通用框架；在验证记录中追加本次实际结果，不覆盖历史记录或无关工作区改动。

3.2 验证状态：仿真构建、16/16 CTest、MuJoCo 双进程离线及 22 个服务夹具均通过。
SO101 无窗口自动验收仍触发原有 90 秒期限；改动前对照程序同样超时，双方均完成
573/600 周期，573 行 CSV 数值完全一致。完整 SO101 验收尚未通过，因此保留任务未完成。
详见 `docs/verification.md` 的 2026-10-21 记录；未延长期限或放宽误差阈值。
