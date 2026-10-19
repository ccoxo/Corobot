# 验证记录

2026-10-19，精简版在 Windows x86_64 上通过 Debug 和 Release 构建，两个配置均通过 5/5 项 CTest，包含 13 个运行期用例及编译期接口检查。
工具链：Clang 20.1.0（LLVM-MinGW 20250305）、CMake 3.31.6、Ninja 1.12.1、nlohmann/json 3.12.0。

| 测试组 | 验证内容 |
| --- | --- |
| types | 离线 Schema、元数据、实例路径隔离、路径组件检查 |
| lifecycle | 连接幂等、可选标定默认实现、无需标定时忽略损坏文件、自动/跳过校准、析构释放和失败清理 |
| observation | 扁平观测、缺失数据报错、图像副本及销毁后的数据寿命 |
| safety | 非法动作不下发、绝对/单步限幅、实际返回值、参考缺失与部分写入失败 |
| calibration | 子类按需加载、默认/显式路径、往返保存、损坏内容不改内存、保存失败保护旧文件 |

标定保存测试使用 Windows 真实文件占用触发替换失败，不再引入专用文件故障注入接口。
编译期检查抽象性、配置类型绑定、虚析构、noexcept、禁复制/移动。运行期检查不依赖会被 Release 关闭的 assert。

## 复现

在仓库根目录的 PowerShell 中运行：

```powershell
$env:PATH = "$pwd\.tools\llvm-mingw-20250305-ucrt-x86_64\bin;$pwd\.tools\ninja;" + $env:PATH
$cmake = '.tools\cmake-3.31.6-windows-x86_64\bin\cmake.exe'
$ctest = '.tools\cmake-3.31.6-windows-x86_64\bin\ctest.exe'
& $cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_PREFIX_PATH="$pwd/.tools/json-install"
& $cmake --build build
& $ctest --test-dir build --output-on-failure
& $cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$pwd/.tools/json-install"
& $cmake --build build-release
& $ctest --test-dir build-release --output-on-failure
```

`.tools/` 为本机工具缓存，不随源码分发。项目配置不自动联网下载依赖。
源码与测试共 9 个 C++ 文件；标定默认实现及其回归均保留在 `src/robot/`。
未连接真实硬件；设备同步、量化、实时性和物理停机仍需具体适配器验证。POSIX 和 MSVC 尚未验证。
