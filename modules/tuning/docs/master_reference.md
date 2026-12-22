# Tuning 上位机协议参考

维护方式: AI. 需要核对时效性.

本文档面向 `modules/tuning` 的 RTT + Protobuf 上位机开发，描述传输层、帧封装、Protobuf 协议语义、状态码及推荐交互流程。

- 协议定义：`zephyr-extras/rp-proto/proto/robotpilots/proto/tuning/tuning.proto`（包名 `robotpilots.proto.tuning`）
- Nanopb 约束：`zephyr-extras/rp-proto/proto/robotpilots/proto/tuning/tuning.options`
- 固件实现：`modules/tuning/src/rtt.cpp`、`modules/tuning/src/frame.{hpp,cpp}`、`modules/tuning/src/proto_service.cpp`

---

## 1. 传输层与 RTT 通道约定

协议运行在独立的 SEGGER RTT **双向通道**（同索引的 Up/Down Buffer，缓冲名 `"tuning_proto"`，模式 `SEGGER_RTT_MODE_NO_BLOCK_SKIP`）上。

默认通道约定（可同时开启，互不互斥）：

| RTT 通道 | 用途 | 方向 |
| :--- | :--- | :--- |
| `0` | Logging | Up |
| `1` | VOFA+ JustFloat 波形 | Up |
| `2` | Zephyr Shell | Up / Down |
| `3` | Protobuf 上位机协议 | Up / Down |

### 固件 Kconfig 配置

```kconfig
CONFIG_ALGO=y
CONFIG_NANOPB=y
CONFIG_BREEZE_MODULE_TUNING_PROTO=y
CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS=4
CONFIG_SEGGER_RTT_MAX_NUM_DOWN_BUFFERS=4
```

常用可选项（均在 `modules/tuning/Kconfig` 定义）：

| 选项 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `CONFIG_BREEZE_MODULE_TUNING_PROTO_RTT_CHANNEL` | `3` | 独立 RTT Up/Down Buffer 索引（编译期校验与 Log/Shell/VOFA 不冲突） |
| `CONFIG_BREEZE_MODULE_TUNING_PROTO_RTT_UP_BUFFER_SIZE` | `1024` | 上行环形缓冲区大小（字节） |
| `CONFIG_BREEZE_MODULE_TUNING_PROTO_RTT_DOWN_BUFFER_SIZE` | `512` | 下行环形缓冲区大小（字节） |
| `CONFIG_BREEZE_MODULE_TUNING_PROTO_MAX_FRAME_PAYLOAD` | `256` | 单帧最大 Protobuf payload 长度（字节） |
| `CONFIG_BREEZE_MODULE_TUNING_PROTO_MAX_STREAMS` | `16` | 最大独立上报通路数 |
| `CONFIG_BREEZE_MODULE_TUNING_PROTO_MIN_PERIOD_MS` | `2` | 单通路最小采样/上报周期（ms） |
| `CONFIG_BREEZE_MODULE_TUNING_PROTO_POLL_INTERVAL_MS` | `2` | 下行空闲轮询休眠间隔（ms） |
| `CONFIG_BREEZE_MODULE_TUNING_PROTO_STACK_SIZE` | `2560` | 协议服务线程栈大小（字节） |

---

## 2. 帧封装与校验

由于 RTT 是无消息边界的字节流，且 `NO_BLOCK_SKIP` 在主机未及时读取时可能丢帧或出现半帧，所有 Protobuf 消息均采用固定帧格式封装：

| 字段 | 长度 | 字节序 | 说明 |
| :--- | :--- | :--- | :--- |
| `SOF` | 2 B | 固定字节 | `0x52, 0x50`（ASCII `"RP"`） |
| `LEN` | 2 B | Little-Endian `uint16` | 仅表示 `PAYLOAD` 字节数（不得超过 `max_frame_payload_bytes`） |
| `PAYLOAD` | `LEN` B | — | 序列化后的 `TuningRequest`（下行）或 `TuningMessage`（上行） |
| `CRC16` | 2 B | Little-Endian `uint16` | 覆盖 `LEN (2 B) + PAYLOAD (LEN B)` |

### CRC16 参数（对齐 `algo` 库）

固件直接复用 `robotpilots::algorithm::Crc16Calculate`（`zephyr-extras/algo/src/crc.cpp`），上位机必须使用一致参数：

- 算法：**CRC-16/MCRF4XX**（查表反射实现）
- 初始值（init）：`0xFFFF`
- 反射多项式（reflected poly）：`0x8408`（正向多项式 `0x1021`）
- 输入/输出反转：true / true（refin/refout = true）
- 结果异或（xorout）：`0x0000`
- 覆盖范围：`LEN` 的 2 字节 + `PAYLOAD` 全部字节

### 解析与重同步规则

1. 依次搜索 `0x52`、`0x50`；等待 `0x50` 时若再次收到 `0x52`，继续保持等待 `0x50` 状态。
2. 读取小端 `LEN`；若 `LEN > 本地缓冲上限`，丢弃并重新搜索帧头。
3. 读取 `LEN` 字节 `PAYLOAD` 与小端 `CRC16`。
4. 若 CRC 校验失败，丢弃当前帧并回到搜索帧头状态（若最后一字节恰好为 `0x52`，直接进入等待 `0x50` 状态）。

---

## 3. Protobuf 语义与信封结构

### 顶层信封

- **上位机 → 下位机**：`TuningRequest`
  - `request_id`：调用方自增序列号，固件在对应 `TuningResponse` 中原样回显。
  - `oneof payload`：具体请求体。
- **下位机 → 上位机**：`TuningMessage`
  - `response`：`TuningResponse`（RPC 响应，含 `request_id`、`status`、`oneof payload`）。
  - `stream_data`：`StreamData`（主动上报的单条通路采样数据）。

### 属性类型与无损值编码

| `PropertyType` | `PropertyValue` oneof 字段 | 对应 C++ 类型 |
| :--- | :--- | :--- |
| `PROPERTY_TYPE_F32` | `f32_value` (`float`) | `float` |
| `PROPERTY_TYPE_I32` | `i32_value` (`sint32`) | `std::int32_t` |
| `PROPERTY_TYPE_U32` | `u32_value` (`uint32`) | `std::uint32_t` |
| `PROPERTY_TYPE_BOOL` | `bool_value` (`bool`) | `bool` |
| `PROPERTY_TYPE_ENUM8` | `enum8_value` (`uint32`，低 8 位有效) | 底层为 `uint8_t` 的枚举 |

> 写入 `enum8_value` 时若超过 `0xFF`，固件返回 `STATUS_CODE_INVALID_ARGUMENT`。

### 短 ID 寻址约定

发现阶段固件返回：
- `instance_id`：对应 `registry` 数组下标。
- `property_id`：对应目标实例 `Props` span 下标。

后续 `GetProperty`、`SetProperty`、`SetStream` 均通过 `PropertyRef { instance_id, property_id }` 进行 O(1) 寻址。上位机应在连接握手后拉取元数据并在本地维护 `name <-> (instance_id, property_id, type, read_only)` 映射。

---

## 4. 命令与上报参考

### RPC 请求表

| `TuningRequest.payload` | `TuningResponse.payload` | 说明 |
| :--- | :--- | :--- |
| `hello` (`HelloRequest`) | `hello` (`HelloResponse`) | 握手并获取固件协议版本、实例总数、`max_streams`、`min_stream_period_ms`、`max_frame_payload_bytes` |
| `list_instances` (`offset`, `limit`) | `list_instances` (`total`, `instances[]`) | 分页列出所有已注册实例；`limit=0` 时使用固件单页上限（4） |
| `list_properties` (`instance_id`, `offset`, `limit`) | `list_properties` (`total`, `properties[]`) | 分页列出指定实例的属性元数据；`limit=0` 时使用单页上限（4） |
| `get_property` (`target`) | `get_property` (`target`, `type`, `value`) | 读取单个属性当前值 |
| `set_property` (`target`, `value`) | `set_property` (`target`) | 写入单个属性；**不返回 `applied_value`**，如需确认 clamp 后实际生效值，请再发一次 `get_property` |
| `set_stream` (`StreamConfig`) | 无 payload（仅 `status`） | 新增或覆盖更新单条上报通路（`stream_id`、`target`、`period_ms`、`enabled`）；`period_ms` 会被夹紧到 `>= min_stream_period_ms` |
| `remove_stream` (`clear_all`, `stream_id`) | 无 payload（仅 `status`） | `clear_all=true` 清空全部通路；否则移除指定 `stream_id` |
| `set_streaming_enabled` (`enabled`) | 无 payload（仅 `status`） | 全局暂停/恢复所有通路传输，保留各自配置与频率 |
| `list_streams` (`offset`, `limit`) | `list_streams` (`streaming_enabled`, `total`, `streams[]`) | 分页查询当前全局总开关与已配置通路表，便于断线重连恢复状态 |

### 独立上报：`StreamData`

每条已启用通路在到达自身 `period_ms` 时独立发送一条 `TuningMessage { stream_data = ... }`：

| 字段 | 说明 |
| :--- | :--- |
| `stream_id` | 所属通路 ID（`[0, max_streams)`） |
| `seq` | 该通路**独立**递增序号（从 0 开始，每次 `set_stream` 覆盖配置时归零）；上位机可用相邻差值检测单路 `NO_BLOCK_SKIP` 丢帧 |
| `timestamp_ms` | 采样时刻的 `k_uptime_get()` 毫秒时间戳（`uint32`） |
| `value` | 无损强类型 `PropertyValue` |

### 状态码映射

| `StatusCode` | 含义 / 触发条件 |
| :--- | :--- |
| `STATUS_CODE_OK` | 成功 |
| `STATUS_CODE_NOT_FOUND` | 实例、属性或待移除的 `stream_id` 不存在（`-ENOENT`） |
| `STATUS_CODE_READ_ONLY` | 尝试写入只读属性（`-EACCES`） |
| `STATUS_CODE_TYPE_MISMATCH` | `SetProperty` 值类型与属性声明不一致 |
| `STATUS_CODE_INVALID_ARGUMENT` | 缺失必填子消息、`stream_id` 越界、`enum8_value > 255`、未知请求等 |
| `STATUS_CODE_NOT_SUPPORTED` | 目标回调/访问操作不支持（`-ENOTSUP`） |
| `STATUS_CODE_RESOURCE_EXHAUSTED` | 预留（资源不足） |
| `STATUS_CODE_INTERNAL_ERROR` | 其它内部错误 |

### Nanopb 静态上限（`tuning.options`）

| 字段 | 上限 |
| :--- | :--- |
| `InstanceInfo.name` | `max_size: 24`（超长截断并保留 `'\0'`） |
| `PropertyInfo.name` | `max_size: 24`（超长截断并保留 `'\0'`） |
| `ListInstancesResponse.instances` | `max_count: 4` |
| `ListPropertiesResponse.properties` | `max_count: 4` |
| `ListStreamsResponse.streams` | `max_count: 4` |

---

## 5. 推荐上位机交互流程

1. **连接与握手**：打开 RTT 通道 3 Up/Down Buffer，发送 `HelloRequest`，记录 `max_streams`、`min_stream_period_ms`、`max_frame_payload_bytes`。
2. **元数据发现**：
   - 按 `offset` 循环调用 `ListInstances` 直到收齐 `total` 条；
   - 对每个实例按 `offset` 循环调用 `ListProperties` 直到收齐 `total` 条；
   - 如为断线重连，可调用 `ListStreams` 同步固件当前正在上报的通路状态。
3. **参数读写**：
   - 使用 `GetProperty` 读取初始值；
   - 使用 `SetProperty` 写入新值，收到 `STATUS_CODE_OK` 后如有 clamp/校验逻辑（例如频率下限夹紧），再发一次 `GetProperty` 刷新显示。
4. **独立通路上报**：
   - 上位机勾选某参数时发 `SetStream { config: { stream_id, target, period_ms, enabled: true } }`；
   - 取消勾选时发 `RemoveStream { stream_id }`（或 `enabled: false` 暂停保留配置）；
   - 接收线程区分 `response`（按 `request_id` 匹配等待方）与 `stream_data`（按 `stream_id` 独立入队、统计 `seq` 跳变并绘图）。

## 6. 注意事项

- 固件协议线程为低优先级单线程（`K_LOWEST_APPLICATION_THREAD_PRIO`），`period_ms` 为**尽力周期**而非硬实时定时器；实际采样间隔请以 `StreamData.timestamp_ms` 为准。
- 当前 `ENUM8` 协议仅传输数值，不包含枚举项名称映射表。
