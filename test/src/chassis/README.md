麦轮和全向轮测试通过 Kconfig 二选一，使用标准 RAMEN 端口连接真实底盘模块与四个模拟电机。

麦轮测试 `mecanum.cpp` 和全向轮测试 `omni.cpp` 均按调用职责划分为三个区域。

1. `motor` 中的模拟电机保存整条 `MotorControl` 指令。调用 `Advance()` 后，转速反馈才跟随上一帧的目标 rpm。离线收到零扭矩后，忽略摩擦，保持原转速。
2. `chassis` 中的 `ChassisFlow` 连接真实底盘的 `TargetPort`、`InTickPort`、`WheelReportPorts`、`WheelControlPorts` 和 `CurrentSpeedPort`。
3. `test` 组装四个电机，推送目标并周期触发 Tick，分别核对每轮指令和底盘反馈车速。

**运行**

在工作区根目录使用 32 位 `native_sim/native`。当前配置下，两种底盘的 `Impl` 均为 52 字节，符合 64 字节的预留空间。64 位模拟器上为 80 字节，会触发编译期断言。

```bash
cd /home/zqr/breeze-workspace
.venv/bin/west build -b native_sim/native \
  -d breeze-modules/build/mecanum_sim32 \
  breeze-modules/test \
  -- -DWEST_TOPDIR=/home/zqr/breeze-workspace \
     -DUSER_CACHE_DIR=/home/zqr/breeze-workspace/breeze-modules/build/native_cache \
     -DCONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER=n
breeze-modules/build/mecanum_sim32/zephyr/zephyr.exe -test='mecanum::*'
```

最后一项构建参数用于绕开射击模块热量限制测试的构造函数歧义，仅对此构建目录生效。麦轮套件通过时显示 `[mecanum]: pass = 14, fail = 0, skip = 0`。

全向轮使用独立构建目录，并切换底盘类型：

```bash
.venv/bin/west build -b native_sim/native \
  -d breeze-modules/build/omni_sim32 \
  breeze-modules/test \
  -- -DWEST_TOPDIR=/home/zqr/breeze-workspace \
     -DUSER_CACHE_DIR=/home/zqr/breeze-workspace/breeze-modules/build/native_cache \
     -DCONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER=n \
     -DCONFIG_BREEZE_MODULE_CHASSIS_MECANUM=n \
     -DCONFIG_BREEZE_MODULE_CHASSIS_OMNI=y
breeze-modules/build/omni_sim32/zephyr/zephyr.exe -test='omni::*'
```

全向轮套件通过时显示 `[omni]: pass = 14, fail = 0, skip = 0`。

**模拟条件与检查内容**

左侧两轮为 `Clockwise`，右侧两轮为 `CounterClockwise`。轮子半径为 0.076 m，旋转半径为 0.4 m。两种底盘均以每秒一圈（60 rpm）为基准。麦轮的单轴平移速度取每秒一个轮周长，全向轮因 45° 投影取该速度的 √2 倍。两者的自转角速度均取 68.4 度/s。斜移时 X 和 Y 各取一份基准平移速度。

下表按左前、左后、右前、右后的顺序列出指令符号。两种底盘在线时均逐轮检查带符号的目标 rpm，离线时检查零扭矩。

| 目标 | 麦轮目标转速符号 | 全向轮目标转速符号 |
| --- | --- | --- |
| 前进 | `- - + +` | `- - + +` |
| 后退 | `+ + - -` | `+ + - -` |
| 右移 | `+ - + -` | `- + - +` |
| 左移 | `- + - +` | `+ - + -` |
| 逆时针旋转 | `+ + + +` | `+ + + +` |
| 顺时针旋转 | `- - - -` | `- - - -` |
| 右前斜移 | `0 - + 0` | `- 0 0 +` |
| 左前斜移 | `- 0 0 +` | `0 - + 0` |

两套测试还覆盖混合运动、运动中反向、单轮反馈、目标缓存、同一周期多次更新和离线恢复。每帧检查四路反馈读取、四路指令发送和一次车速发布。在线停车必须发送 0 rpm，离线必须发送 0 N·m。

测试验证底盘的解算和端口行为。模拟电机理想跟随速度指令，不验证电机 PID、真实负载、打滑或实际装配方向。
