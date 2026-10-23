# 仿真依赖兼容性实验

## 2026-10-20：任务 1.1 已通过

变更：`add-mujoco-fastdds-simulation`。
本记录验证依赖组合，不表示完整仿真控制链路已实现。
同机 C++/Python 双向消息交换及 MuJoCo 无界面步进均已通过。

### 本机环境与固定版本

Windows x86_64，MSVC 19.43.34808，CMake 3.30.5-MSVC23，Ninja。
使用现有 Python 3.12.13 创建仓库内独立虚拟环境，不修改原有 Python 环境。

| 组件 | 固定版本 | 本次实际结果 |
| --- | --- | --- |
| Python | 3.12.13，conda-forge | 独立虚拟环境可运行 |
| MuJoCo | 3.3.7 | 无界面加载最小模型并步进成功 |
| SWIG | 4.1.1 | bindings 与消息类型支持生成成功 |
| Fast CDR | 2.3.6 | MSVC Release 构建并安装成功 |
| foonathan_memory_vendor | 1.4.1 | 应用诊断解析补丁后配置、构建和安装成功 |
| Fast DDS | 3.6.2 | MSVC Release 构建及双进程往返通过 |
| Fast DDS Python | 2.6.2 | 构建、导入及双进程往返通过 |
| Fast DDS-Gen | 4.3.0 | JDK 21、Gradle 9.2.1 构建与生成通过 |
| pywin32 | 311 | Windows 生成模块依赖，导入通过 |

DDS 组件版本来自 [Fast DDS Python v2.6.2 依赖清单](https://github.com/eProsima/Fast-DDS-python/blob/v2.6.2/fastdds_python.repos)。
上述组合已通过本机冒烟验收；不代表跨平台验收。
官方 [Python bindings 安装说明](https://github.com/eProsima/Fast-DDS-python#dependencies)
要求 SWIG 低于 4.2，并推荐 4.1。

### 已执行命令

下列路径属于本机工具缓存；`.tools/with-msvc.cmd` 加载已有 VS 2022 工具链。
命令从仓库根目录执行。

```powershell
& 'C:/Users/chenn/miniforge3/envs/lerobot/python.exe' -m venv .tools/simulation-venv
.tools/simulation-venv/Scripts/python.exe -m pip install swig==4.1.1 mujoco==3.3.7 pywin32==311

git clone --depth 1 --branch v2.6.2 https://github.com/eProsima/Fast-DDS-python.git .tools/fastdds-python-2.6.2
git clone --depth 1 --branch v2.3.6 https://github.com/eProsima/Fast-CDR.git .tools/fastcdr-2.3.6
git clone --depth 1 --branch v3.6.2 https://github.com/eProsima/Fast-DDS.git .tools/fastdds-3.6.2
git clone --depth 1 --branch v1.4.1 https://github.com/eProsima/foonathan_memory_vendor.git .tools/foonathan-memory-vendor-1.4.1
git clone --depth 1 --branch v4.3.0 --recurse-submodules https://github.com/eProsima/Fast-DDS-Gen.git .tools/fastddsgen-4.3.0

.tools/with-msvc.cmd cmake -S .tools/fastcdr-2.3.6 -B .tools/fastcdr-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=F:/code/Corobot/.tools/simulation-install -DBUILD_TESTING=OFF
.tools/with-msvc.cmd cmake --build .tools/fastcdr-build --target install

$env:VSLANG = '1033'
.tools/with-msvc.cmd cmake -S .tools/foonathan-memory-vendor-1.4.1 -B .tools/foonathan-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=F:/code/Corobot/.tools/simulation-install -DBUILD_TESTING=OFF -DBUILD_MEMORY_TOOLS=OFF
.tools/with-msvc.cmd cmake --build .tools/foonathan-build --target install
```

MuJoCo 无界面冒烟命令：

```powershell
@'
import mujoco
model = mujoco.MjModel.from_xml_string('<mujoco><worldbody><body><joint/><geom size=".1"/></body></worldbody></mujoco>')
data = mujoco.MjData(model)
mujoco.mj_step(model, data)
print(mujoco.__version__, data.time)
'@ | .tools/simulation-venv/Scripts/python.exe -
```

实际输出为 `3.3.7 0.002`。这只证明模型加载和一次物理步进可用，不验证
位置执行器、会话协议、跨语言序列化或闭环跟随。

### 已修复的诊断解析阻塞

`foonathan_memory_vendor` 拉取的 `eProsima/memory` 标签为 `vendor-1.4.1`。
其 `cmake/get_container_node_sizes.cmake` 通过解析编译器的预期失败输出
提取类型对齐信息。本机配置失败：

```text
Unable to determine alignment of C++ type char
```

输出包含中文 MSVC 诊断及编码异常，正则未识别 `align_of<char,1>`。
本机编译器目录仅发现 `2052` 语言资源，设置 `VSLANG=1033` 后仍输出中文。
完整失败日志保存在 `.tools/foonathan-build.log`。
原始诊断的字节检查确认，转码将左引号与 `align_of` 的首字母合并，
实际留下 `lign_of<char,1>`。同样的诊断输出方式也用于容器节点大小探针。
经用户确认，已应用
[诊断解析补丁](../cmake/patches/foonathan-memory-msvc-diagnostics.patch)：
仅允许这两个已知模板名的首字母在转码后缺失，保留完整数值参数检查，
并为 CMake 正则输入加引号。未填入预设对齐值或容器节点大小。

补丁应用于 `eProsima/memory` 的 `vendor-1.4.1` 源码；在 vendor 首次拉取
源码之后执行：

```powershell
git -C .tools/foonathan-build/foo_mem-ext-prefix/src/foo_mem-ext apply --check F:/code/Corobot/cmake/patches/foonathan-memory-msvc-diagnostics.patch
git -C .tools/foonathan-build/foo_mem-ext-prefix/src/foo_mem-ext apply F:/code/Corobot/cmake/patches/foonathan-memory-msvc-diagnostics.patch
.tools/with-msvc.cmd cmake --build .tools/foonathan-build --target install
```

已应用过补丁时不重复执行 `git apply`。修补后所有容器探针完成，
`foonathan_memory-0.7.4.lib` 成功构建并安装；
日志保存在 `.tools/foonathan-patched-build.log`。
临时兼容补丁由本变更维护者负责，2026-12-31 前复核上游修复情况。
此补丁不改变库的运行期内存分配实现。

### DDS 与 Python bindings 构建

完成前述内存依赖安装后，执行：

```powershell
.tools/with-msvc.cmd cmake -S .tools/fastdds-3.6.2 -B .tools/fastdds-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=F:/code/Corobot/.tools/simulation-install -DCMAKE_INSTALL_PREFIX=F:/code/Corobot/.tools/simulation-install -DTHIRDPARTY=ON -DSECURITY=OFF -DNO_TLS=ON -DSQLITE3_SUPPORT=OFF -DCOMPILE_TOOLS=OFF -DBUILD_TESTING=OFF '-DCMAKE_CXX_FLAGS=/DWIN32 /D_WINDOWS /W3 /GR /EHsc /utf-8' '-DCMAKE_C_FLAGS=/DWIN32 /D_WINDOWS /W3 /utf-8'
.tools/with-msvc.cmd cmake --build .tools/fastdds-build --target install --parallel 4

$env:JAVA_HOME = 'F:/coding/java/JDK21'
$env:GRADLE_USER_HOME = "$pwd/.tools/gradle-cache"
.tools/fastddsgen-4.3.0/gradlew.bat -p .tools/fastddsgen-4.3.0 assemble --no-daemon

.tools/with-msvc.cmd cmake -S .tools/fastdds-python-2.6.2/fastdds_python -B .tools/fastdds-python-build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=F:/code/Corobot/.tools/simulation-install -DCMAKE_INSTALL_PREFIX=F:/code/Corobot/.tools/simulation-install -DSWIG_EXECUTABLE=F:/code/Corobot/.tools/simulation-venv/Scripts/swig.exe -DPython3_EXECUTABLE=F:/code/Corobot/.tools/simulation-venv/Scripts/python.exe -DPython3_ROOT_DIR=C:/Users/chenn/miniforge3/envs/lerobot '-DCMAKE_CXX_FLAGS=/DWIN32 /D_WINDOWS /W3 /GR /EHsc /utf-8' -DBUILD_TESTING=OFF
.tools/with-msvc.cmd cmake --build .tools/fastdds-python-build --target install --parallel 2
```

`/utf-8` 避免第三方头文件触发 C4819；保留 `/EHsc` 等原有编译器标志。
本次使用普通 UDPv4 序列化通信，未启用安全扩展、TLS 或持久化。

### 双进程冒烟测试

测试位于 `tests/simulation_smoke/`，输入共享的 `Probe.idl`。
`-python` 生成的文件包含 C++ 类型库、SWIG 接口和 Python 类型支持库，
必须编译安装，不能只生成 `.py` 文件。

在 IDL 所在目录执行生成命令，避免生成器把输入相对路径写入构建目标：

```powershell
New-Item -ItemType Directory -Path .tools/dds-smoke/generated -Force
Push-Location tests/simulation_smoke
F:/code/Corobot/.tools/with-msvc.cmd F:/coding/java/JDK21/bin/java.exe -jar F:/code/Corobot/.tools/fastddsgen-4.3.0/share/fastddsgen/java/fastddsgen.jar -replace -python -d F:/code/Corobot/.tools/dds-smoke/generated Probe.idl
Pop-Location

.tools/with-msvc.cmd cmake -S tests/simulation_smoke -B build-simulation-smoke -G Ninja -DCMAKE_BUILD_TYPE=Release -DPROBE_GENERATED_DIR=F:/code/Corobot/.tools/dds-smoke/generated -DCMAKE_PREFIX_PATH=F:/code/Corobot/.tools/simulation-install -DCMAKE_INSTALL_PREFIX=F:/code/Corobot/.tools/simulation-install -DSWIG_EXECUTABLE=F:/code/Corobot/.tools/simulation-venv/Scripts/swig.exe -DPython3_EXECUTABLE=F:/code/Corobot/.tools/simulation-venv/Scripts/python.exe -DPython3_ROOT_DIR=C:/Users/chenn/miniforge3/envs/lerobot '-DCMAKE_CXX_FLAGS=/DWIN32 /D_WINDOWS /W3 /GR /EHsc /utf-8'
.tools/with-msvc.cmd cmake --build build-simulation-smoke --target install --parallel 2
.tools/simulation-venv/Scripts/python.exe tests/simulation_smoke/run_smoke.py --prefix .tools/simulation-install --client build-simulation-smoke/corobot_dds_smoke.exe
```

实际输出：

```text
MuJoCo 3.3.7: time=0.002
C++ -> Python -> C++: 41/1.25/cpp -> 42/2.5/python
```

测试使用 DDS domain 77、可靠 UDPv4、禁用共享数据，允许首次发现等待 15 秒。
该期限是环境冒烟预算，不是正式控制协议的操作超时。
Windows 生成模块使用 `win32api.LoadLibrary`，因此脚本在导入前设置
安装目录的 DLL 搜索路径。沙箱内 UDP 发现超时；沙箱外往返通过，
未修改系统防火墙或放宽测试期限。

### 既有 HAL 基线

通过本机 MSVC 环境脚本执行：

```powershell
.tools/with-msvc.cmd cmake --build build-release
.tools/with-msvc.cmd ctest --test-dir build-release --output-on-failure
```

依赖实验开始时构建成功，CTest 14/14 通过。
完成控制层后，默认关闭仿真的 Release 回归为 15/15 通过；
新增仿真集成结果见 [验证记录](verification.md)。
本机未找到 GCC/Clang，未宣称通过其编译验证。
