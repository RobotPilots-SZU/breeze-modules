# MC02 串口双向收发测试

同一块 `damiao_mc02` 上用两根跳线交叉连接，双方均为 115200、8N1。

| 发送端 | 接收端 |
| --- | --- |
| UART8 TX（PE1） | UART9 RX（PD14） |
| UART9 TX（PD15） | UART8 RX（PE0） |

修改 `loopback.hpp` 中的测试宏，然后在父工作区重新编译。两种模式共用 `build/serial`，调试时也选择该目录。

```sh
cd ~/breeze-workspace
source env.sh
west build -b damiao_mc02 -d breeze-modules/build/serial breeze-modules/samples/serial
```

## 双向测试（`SERIAL_TEST_REFEREE=0`）

两个串口均使用 `TxRx`。`SERIAL_TEST_ASYNC=1`（默认）使用 Async DMA，设为 `0` 使用 Interrupt。RTT 启动时显示当前模式。

本示例为 UART8 的 TX/RX 分配 DMAMUX1 通道 13/14，为 UART9 分配 11/12。两个实例放在 `__nocache` 区，避免 STM32H7 D-cache 影响 DMA。

每秒各发 12 字节，首字节分别为 08、09，其余字节随轮次变化。程序在 50 ms 内汇总接收片段，逐方向比较长度和内容。

RTT 每轮显示两行 TX、RX 和累计失败次数。两个方向都 PASS 才算本轮通过。Live Watch 展开 `serialWatch.from8`（8 → 9）和 `serialWatch.from9`（9 → 8），查看 `tx`、`rx`、`rxLength`、`passed` 和 `failures`。正常时每轮总发送和总接收各增加 24 字节。

断开 PE1 → PD14 时应只有 8 → 9 失败，接回后应恢复通过，累计失败次数保留。

## 裁判系统测试（`SERIAL_TEST_REFEREE=1`，固定中断模式）

只需连接 UART8 TX → UART9 RX。逐帧比对串口字节并检查 Referee 输出。

按《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0》常规链路格式组帧，序号从 0 递增，每帧计算帧头 CRC8 和整帧 CRC16。每秒发送一组，表中为第一轮的值。剩余时间每轮减 1 秒，血量减 5，功率上限加 2 W，热量加 4，10 轮后重复。

| 命令码 | 载荷 / 整帧 | 解析预期 |
| --- | --- | --- |
| 0x0001 | 11 / 20 B | UC，比赛中，剩余 123 秒 |
| 0x0201 | 17 / 26 B | 红方 3 号步兵，等级 2，血量 180，底盘功率上限 60 W |
| 0x0202 | 14 / 23 B | 上述机器人的 17 mm 发射机构热量为 86 |
| 0x0203 | 12 / 21 B | 位置 (1, 12) m，朝向 0°，每轮 X 加 1、Y 减 1、朝向加 30° |
| 0x0204 | 8 / 17 B | 冷却增益 10，攻击增益 5%，每轮分别加 1 和 5 个百分点 |
| 0x0208 | 8 / 17 B | 17 mm 允许发弹量 200，金币 100，每轮分别减 10 和加 20 |

RTT 打印的是模型枚举值，协议阶段 4 对应 `InMatch`（枚举值 5）。0x0202 的缓冲能量填入 45 J，当前 Referee 仅输出 17 mm 热量，其他字段只做字节比对。

调试停在 `main` 时按 F5 继续，在 MCU Debug 的 `Zephyr RTT` 查看每帧解析结果、发送值和每轮 PASS/FAIL。

在 Live Watch 添加 `serialWatch` 并展开，或直接添加字段。两种模式都有轮次 `round`、累计字节数 `txBytes` 和 `rxBytes`、本轮结果 `passed`。裁判模式还提供模拟发送值 `remain`、`hp`、`power`、`heat`、`x`、`y`、`angle`、`cooling`、`attack`、`ammo` 和 `gold`。即使回环线未接，发送值也会变化，接收是否成功以 `passed` 为准。

## 双向测试的线程分组

在 `loopback.hpp` 中设置 `SERIAL_TEST_WORKERS`，此选项仅在 `SERIAL_TEST_REFEREE=0` 时生效。

| 值 | UART8 / UART9 接收 | UART8 / UART9 发送 |
| --- | --- | --- |
| 0（默认） | 共享 serial_rx | 共享 serial_tx |
| 1 | 独立 rx8、rx9 | 共享 serial_tx |
| 2 | 共享 serial_rx | 独立 tx8、tx9 |
| 3 | 全部收发共用 uart8_9 | 同一条 uart8_9 |

应用层在连接端口后先启动所有 Worker，再启动 UART8 和 UART9。Worker 保持在普通静态存储区，DMA 缓冲仍随 Module 位于 `__nocache` 区。可通过调试器查看线程名称并按原有双向回环流程比较结果。
