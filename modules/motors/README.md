# Breeze Modules - Motors

电机模块接收 `MotorControl` 指令，将驱动反馈转换为 `MotorReport`。

## 启用调试

在应用配置中启用 Shell 和电机调试。只需要调参时可以省略 VOFA+ 配置。

```ini
CONFIG_SHELL=y
CONFIG_BREEZE_MODULE_MOTORS_DEBUG=y

CONFIG_USE_SEGGER_RTT=y
CONFIG_BREEZE_MODULE_MOTORS_VOFA=y
CONFIG_BREEZE_MODULE_MOTORS_VOFA_RTT_CHANNEL=1
CONFIG_BREEZE_MODULE_MOTORS_VOFA_PERIOD_MS=5
```

在构造时指定唯一名称，字符串须在实例存续期间有效。空名称不接入，重名时保留先注册的实例。
具名调试实例通过互斥锁串行处理控制、Tick、读取和重置，只能在线程上下文中使用。

```cpp
breeze::motors::Module motor{
    dev,
    {.SpeedPid = speedPid, .PositionPid = positionPid, .DebugName = "left"}
};
```

MC02 的 [调试配置](../../samples/motor/debug.conf) 可通过 `-DEXTRA_CONF_FILE=debug.conf` 加载。
它使用 RTT 0 输出日志、RTT 1 输出 VOFA+、RTT 2 收发 Shell 命令。
调试入口只驱动 `motor1` 的 Tick，软件双环增益初始为零，不运行默认样例的自动控制序列。

## Shell

```text
motors show left
motors set left speed kp 0.5 ki 0.01 kd 0 ilim 10 isep 5
motors set left position kp 2
motors app left off
motors control left speed 0
motors control left position 0
motors control left torque 0
motors app left on
motors vofa start left
motors vofa stop
```

- `show` 显示构造时选定的控制路径、实际使用的软件 PID、应用输入及遥测状态。
- `set` 一次更新一组字段，保留其余字段和当前目标，清空该环的积分和微分历史。只解析语法，不校验增益范围，不持久化。示例参数仅演示语法。
- `control` 依次支持转速（rpm）、多圈角度（°）和扭矩（N·m）。速度指令跳过位置环。应用与 Shell 默认都可下发指令，并发时按取得实例锁的顺序处理。
- **`app off` 不会停机。** 它只忽略后续应用控制指令，保留当前目标和 Tick。重新开启后只接收新指令。

## VOFA+ JustFloat

启动后一次观测一台电机，再次 `start` 可切换实例。发送线程按配置的最小间隔取最新 Tick 快照，无新快照时等待。每帧包含 13 个小端 float32 和帧尾 `00 00 80 7F`，RTT 空间不足时丢弃整帧。

| 通道 | 内容 |
| --- | --- |
| CH0 | 系统运行时间（s） |
| CH1 | 扭矩 0、速度 1、位置 2，无指令时为 -1 |
| CH2 | 应用 0、Shell 1，无指令时为 -1 |
| CH3 / CH4 | 目标 / 反馈角度（°） |
| CH5 / CH6 | 目标 / 反馈转速（rpm） |
| CH7 / CH8 | 目标 / 反馈扭矩（N·m） |
| CH9 / CH10 | 温度（°C） / 在线标志 |
| CH11 / CH12 | 反馈 / 目标有效位掩码 |

目标包含已接受的外部指令，以及本次 Tick 中软件环计算并限幅后的中间目标。
无效量填零。掩码的 bit 0、1、2 依次表示角度、转速、扭矩，反馈掩码的 bit 3 表示温度。

## 维护边界

- `MotorCore` 负责控制选路、驱动读写和生效的 PID 配置。每次 Tick 返回 `StepResult`，其中只包含本轮软件环输出和复位标志。
- `Module::Impl` 负责 Ramen 接线。开启调试后，它在应用指令入口检查输入开关，应用和 Shell 都直接调用同一个 `MotorCore::OnControl`。
- `debug::Instance` 随电机登记和注销名称，按需读取核心配置生成 `show` 快照。修改 PID 时，读取、合并和替换在同一把实例锁内完成。
- VOFA+ 只在调试侧记录指令及来源。控制线程在快照锁下覆盖最新数据，发送线程取出副本后编码并写入 RTT。切换数据源与发送互斥，发送线程不获取电机实例锁。
