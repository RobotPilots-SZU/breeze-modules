# Breeze Modules - Tuning

这是模块内集成的调参模块, 旨在实现这些目标:

- 模块仅声明调参配置, 杜绝散装调试
- KConfig开关后直接集成到模块中, 几乎不侵入模块主线和应用层逻辑 
- 支持VOFA+, zephyr shell, 以及自制上位机

## 设计思路

极简设计:

- 协议: 只用JustFloat.
- 扁平: 不嵌套命令结构, 通过名字+字段能定位到目标
- 声明式: 只需要定义数据就能开调

### 命令

提供这几种命令:

- 读写参数
- 发现参数
- inspect参数, 实际上为打开vofa端口并绑定rtt和channel

## 使用方法

### Zephyr Shell

读取参数

```sh
tune get <实例>.<属性>
```

写入参数

```sh
tune set <实例>.<属性> <值>
```

发现参数

```sh
# 列出所有可用示例
tune ls
# 列出目标实例中的所有参数
tune ls <实例>
```

启动和关闭观测
```sh
# 启动
tune ins on
# 关闭
tune ins off
```

在指定Channel观测属性

```sh
tune ins <Channel> <实例>.<属性>
```

移除观测

```sh
# 移除单个观测
tune ins <Channel> -
# 移除全部观测
tune ins -
```

## 上位机协议

`modules/tuning` 支持通过 **SEGGER RTT + Protobuf（`rp-proto` / `nanopb`）** 与上位机进行双向调参与数据上报，与 Log / VOFA+ / Shell 并存、互不互斥：

- **RTT 通道约定**：`0`=Log，`1`=VOFA+ JustFloat，`2`=Shell，`3`=Protobuf 上位机（双向 Up/Down Buffer）。
- **帧封装**：`SOF(0x52, 0x50) + LEN(uint16 LE) + PAYLOAD(protobuf) + CRC16(uint16 LE)`；CRC16 复用 `algo` 库的 **CRC-16/MCRF4XX**（`init=0xFFFF`，反射多项式 `0x8408`，覆盖 `LEN + PAYLOAD`）。
- **协议模型**（`robotpilots.proto.tuning`）：
  - 发现与握手：`Hello`、`ListInstances`、`ListProperties`（分页返回 `(instance_id, property_id)` 短句柄）。
  - 参数读写：`GetProperty`、`SetProperty`（不回读 `applied_value`，需要确认生效值时由上位机重新 `Get`）。
  - 独立数据通路上报：`SetStream`、`RemoveStream`、`SetStreamingEnabled`、`ListStreams` 与主动上报 `StreamData`。每条通路拥有独立的采样周期、递增 `seq`、`timestamp_ms` 和无损强类型 `PropertyValue`。

完整字节序、消息字段、状态码、Kconfig 配置与推荐交互流程请参阅 [Tuning 上位机协议参考](docs/master_reference.md)。

