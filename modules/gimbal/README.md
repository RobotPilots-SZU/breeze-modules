# Breeze Modules - Gimbal

breeze 云台模块. 包含内容:

- HeightModule: 伸缩云台高度控制. 用于果冻车.
- YawModule: Yaw控制.
- PitchModule: Pitch控制.
- 组合模块: 方便应用层使用的模块组合, 包括:
  - LiftModule: 升降云台. 即高度控制+单Yaw
  - ...

## 设计思路

扩展 model 中对于反馈设备以及受控设备的数据定义, 然后将这些数据作为模块输入, 间接传递给算法层, 从而让模块与算法解耦.

模块层封装边界:

| 项目 | 内容 |
| 固定参数(构造函数) | 算法委托实现 |
| 输入 | 相关设备的数据, 控制指令 |
| 输出 | 控制状态等等 |

## 单 Yaw / 单 Pitch 相机云台调试

`Yaw1Pitch1PidModule` 的调试功能默认关闭。开启 `CONFIG_BREEZE_MODULE_GIMBAL_DEBUG` 后，应用可以接入一个 `Debug` 对象，读取最近一次 `InMachTarget` 更新的快照。Shell、Shell 调参、Shell 测试输入和 VOFA+ 各有独立开关。

### RTT 配置

在已启用云台模块的应用中，以下配置启用完整调试功能。RTT 0 用于 Shell 和日志，RTT 1 上行用于 VOFA+：

```ini
CONFIG_BREEZE_MODULE_GIMBAL_DEBUG=y
CONFIG_BREEZE_MODULE_GIMBAL_SHELL=y
CONFIG_BREEZE_MODULE_GIMBAL_TUNING=y
CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT=y
CONFIG_BREEZE_MODULE_GIMBAL_VOFA=y
CONFIG_BREEZE_MODULE_GIMBAL_VOFA_CHANNEL=1
CONFIG_BREEZE_MODULE_GIMBAL_VOFA_BUFFER_SIZE=4096
CONFIG_BREEZE_MODULE_GIMBAL_VOFA_DECIMATION=5

CONFIG_USE_SEGGER_RTT=y
CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS=2
CONFIG_SEGGER_RTT_MAX_NUM_DOWN_BUFFERS=1
CONFIG_SHELL=y
CONFIG_SHELL_BACKEND_RTT=y
CONFIG_SHELL_BACKEND_RTT_BUFFER=0
CONFIG_SHELL_BACKEND_SERIAL=n
CONFIG_LOG=y
CONFIG_LOG_MODE_DEFERRED=y
CONFIG_SHELL_LOG_BACKEND=y
CONFIG_LOG_BACKEND_RTT=n
CONFIG_LOG_BACKEND_UART=n
```

应用自行保留 VOFA+ 通道，避免其他代码复用同一个上行缓冲区。若应用自定义了 `CONFIG_SHELL_ARGC_MAX`，建议至少设为 13，以便一条 `param set` 写入全部七个字段。

### 应用接入

应用持有 `Debug`，在开始推送目标前调用 `AttachDebug()`。使用 Shell 时，由应用定义 `ShellDebugTarget()` 返回已接入的对象：

```cpp
#include <breeze/gimbal/debug.hpp>

namespace
{
breeze::gimbal::Debug cameraDebug;
}

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_SHELL
breeze::gimbal::Debug* breeze::gimbal::ShellDebugTarget() { return &cameraDebug; }
#endif

void StartCameraGimbal(breeze::gimbal::Yaw1Pitch1PidModule& camera)
{
    camera.AttachDebug(cameraDebug);
    camera.Start();
}
```

一个 `Debug` 对象供一台云台使用，其使用期须覆盖云台和 Shell 对它的访问。`Start()`、`Reset()` 和 `InMachTarget` 仍由应用在同一控制上下文中调用。仅使用 VOFA+ 时可关闭 Shell 并在接入后调用 `cameraDebug.EnableVofa(true)`。

### Shell 指令

```text
gimbal status
gimbal param list
gimbal param get <axis> <mode> <loop>
gimbal param set <axis> <mode> <loop> <key=value> [...]
gimbal param restore <axis> <mode> <loop>
gimbal param restore all
gimbal test status
gimbal test set <axis> <angle|speed> <value> [<axis> <angle|speed> <value>]
gimbal test release <yaw|pitch|all>
gimbal vofa start
gimbal vofa stop
gimbal vofa status
gimbal vofa channels
gimbal vofa decimation <n>
```

- `status` 显示最近一次更新的控制模式、两轴输入来源以及快照年龄。应用停止推送目标时，年龄继续增长。
- 参数组由轴 `yaw|pitch`、模式 `gyro|mechanical` 和环 `angle|speed` 三部分定位。可修改的字段是 `kp`、`ki`、`kd`、`limit_i`、`separation`、`max_output`、`deadband`。例如 `gimbal param set yaw gyro speed kp=0.8 ki=0.05`。整条命令校验通过后才提交，下一次更新重建参数发生变化的 PID。`get` 和 `list` 显示已提交的值；`submitted` 与 `applied` 不同时还有修改待应用。修改只保存在 RAM，`restore` 恢复构造参数。
- `gimbal test set yaw speed 10 pitch angle -3` 在同一更新中接管两轴，速度单位为 `deg/s`，角度单位为 `deg`。未指定的轴保持原有输入来源。速度输入绕过角度 PID，仍遵守角度环的速度限幅和速度环的扭矩限幅；进入或退出速度输入时清除该轴的 PID 历史。测试输入持续到 `release`、应用切换模式（含 `None`）或调用 `Reset()`。
- Shell 只提交目标。测试和解除接管都要等下一次 `InMachTarget` 推送，应用继续决定更新周期和控制模式。

### VOFA+ 通道

将配置的 RTT 上行通道原样转发到 VOFA+，选择 **JustFloat**。`gimbal vofa channels` 打印实际通道编号、名称和单位。每帧 22 个浮点值：前六个是时间、周期、更新序号、模式、已应用参数版本和使能状态，随后是 Yaw 与 Pitch 的目标来源、角度与速度的目标/反馈/误差及扭矩输出。

- 模式编码：`0` 为 `None`、`1` 为 `Gyro`、`2` 为 `Mechanical`；目标来源：`0` 为应用、`1` 为角度测试、`2` 为速度测试。
- 误差为应用死区后参与 PID 的值；速度目标和扭矩均为限幅后的值。速度测试时角度目标和角度误差填 `0`。`None` 模式下不读取反馈，轴数据填 `0`。非有限值在发送时编码为 `0`，避免和 JustFloat 帧尾混淆。
- `decimation <n>` 以控制周期为单位抽样（`1–1000`）。每帧一次非阻塞写入；RTT 空间不足时丢弃整帧，`status` 显示累计发送、丢弃及抽样跳过计数。
