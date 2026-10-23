# SO101 模型来源

从 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/cda5236f98383f6fbaa4820c6b18dba892cd087f/robotstudio_so101)
原样引入 `so101.xml`、`scene.xml`、模型引用的 18 个 STL 文件、
`README.md`、`CHANGELOG.md` 和 `LICENSE`。

- 固定提交：`cda5236f98383f6fbaa4820c6b18dba892cd087f`
- 许可证：Apache-2.0，完整文本见 [LICENSE](LICENSE)。
- 上游来源及建模调整见 [README.md](README.md)。
- 本项目未更改原始模型参数；主从两端使用同一 SO101 模型的独立实例。
  仿真主手用于交互输入，不声称复现真实主手不同减速比和拖动力感。
- 构建和运行均不联网下载模型。模型共约 17 MB。

关节顺序为 `shoulder_pan`、`shoulder_lift`、`elbow_flex`、`wrist_flex`、
`wrist_roll`、`gripper`，均为转动关节，位置统一使用 rad。
夹爪通道表示模型的转角，不是百分比或直线开口距离。
