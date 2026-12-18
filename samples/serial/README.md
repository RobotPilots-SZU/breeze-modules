# MC02 串口回环测试

在同一块 `damiao_mc02` 上连接 **UART8 TX（PE1）→ UART9 RX（PD14）**。两端均为 115200、8N1。UART8 轮询发送，UART9 通过 Serial 中断接收，每次最多交付 8 字节。

修改 `loopback.hpp` 中的 `SERIAL_TEST_REFEREE`，然后在父工作区重新编译。两种模式共用 `build/serial`，调试时也选择该目录。

```sh
cd ~/breeze-workspace
source env.sh
west build -b damiao_mc02 -d breeze-modules/build/serial breeze-modules/samples/serial
```

- `0` 运行随机回环。每秒生成 12 个伪随机字节，跨接收片段逐字节比较。长度不符、内容不同、丢字节或串口报错均判为 FAIL。
- `1` 运行裁判系统测试，依次发送下表六帧，逐帧比对串口字节并检查 Referee 输出。

## 随机回环
RTT 用十六进制显示 TX、RX。Live Watch 添加 `serialWatch.tx`、`serialWatch.rx`、`serialWatch.rxLength` 和 `serialWatch.passed`。接收数组只保存前 12 字节，未收到的位置补零，实际长度以 `rxLength` 为准。

## 裁判系统测试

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
