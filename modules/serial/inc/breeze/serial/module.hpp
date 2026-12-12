/**
 * @file module.hpp
 * @brief UART 字节流接收接口。
 * @version 0.1
 *
 * @author GPT-6.1 Sol
 * @date 2026-12-08
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "executor.hpp"

#include <cstddef>
#include <cstdint>
#include <etl/span.h>
#include <ramen.hpp>
#include <zephyr/device.h>

namespace breeze::serial
{

enum class ReceiveMode : std::uint8_t
{
	Async,     ///< UART Async API；DMA 普通/循环模式由设备树和驱动决定。
	Interrupt, ///< IRQ/FIFO API，适用于普通 UART 和 USB CDC。
	Polling,   ///< 首次读取在 Start 中执行，后续由执行器定时读取。
};

struct Config
{
	static constexpr std::int32_t DEFAULT_RX_TIMEOUT_US = 1000;
	static constexpr std::uint32_t DEFAULT_RX_RETRY_INTERVAL_MS = 100;
	static constexpr std::size_t DEFAULT_DELIVERY_SIZE = 512;

	ReceiveMode Mode = ReceiveMode::Async;
	/// 单次 OutReceive 的字节上限。每个交付工作项最多输出一段连续数据。
	std::size_t DeliverySize = DEFAULT_DELIVERY_SIZE;
	/// 轮询周期，单位 ms，仅 Polling 模式使用。
	std::uint32_t PollIntervalMs = 1;

	/// Async 接收超时，单位 μs。具体行为由驱动决定。
	std::int32_t RxTimeoutUs = DEFAULT_RX_TIMEOUT_US;
	/// Async 接收故障后的恢复退避间隔，单位 ms。
	std::uint32_t RxRetryIntervalMs = DEFAULT_RX_RETRY_INTERVAL_MS;
};

/**
 * @brief 应用提供的驱动接收存储。模块按值保存视图。
 * Async 的 Data 须位于 DMA 可达且符合驱动对齐、缓存要求的区域。
 * IRQ 和 Polling 的 Data 可放普通 RAM，各提供一块即可。
 * 普通 DMA 持续轮换通常至少需要两块，循环 DMA 可配置一块。
 * 所有底层数组与 Module 一样存活到应用结束，交给模块后应用不得改写。
 */
struct RxBuffers
{
	/// 连续数据区，必须按 Free 的元素数量等分。每块 1–65535 字节。
	etl::span<std::uint8_t> Data{};
	/// 元素数即缓冲块数，至少一个。空闲标记由模块初始化与维护。
	etl::span<bool> Free{};
};

/**
 * @brief 应用提供的接收队列（字节环形缓冲区）。
 * 存储由本实例独占并存活到应用结束，至少容纳一个驱动缓冲，且不超过 RING_BUFFER_MAX_SIZE。
 * 空间不足时整批丢弃新到的字节。
 */
struct RxStorage
{
	etl::span<std::uint8_t> Queue{};
};

/**
 * @brief UART 字节流接收模块，每个实例绑定一个 UART 和一个执行器。
 * OutReceive 在绑定的执行器线程同步调用，消费者应短小且不阻塞。
 * 模块独占设备的接收接口。实例、执行器和存储均须存活到应用结束，输出连接在启动前固定。
 * Async 驱动须支持完整接收握手，驱动回调可来自 ISR 或同步驱动调用。
 * IRQ/FIFO 需要同一设备的驱动回调保持串行。
 */
class Module
{
public:
	/// 数据直接借用接收队列，仅在本次调用内有效。长度可短于 DeliverySize，协议由下游解析。
	ramen::Pusher<etl::span<const std::uint8_t>> OutReceive{};

	/// 复制存储视图；调用者保证配置和数组尺寸符合约定，构造中以断言检查。
	Module(Executor& executor, const device& uart, RxBuffers buffers, RxStorage storage, Config config = {});
	~Module();
	Module(const Module&) = delete;
	Module(Module&&) = delete;
	Module& operator=(const Module&) = delete;
	Module& operator=(Module&&) = delete;

	/**
	 * @brief 启动接收。Async 和 IRQ 注册驱动回调，Polling 直接读取。
	 * 先连接输出并启动执行器，再在启动线程串行调用。OutReceive 可能在本函数返回前执行。
	 * 成功返回 0，驱动失败时返回原生负 errno，设备未就绪时返回 -ENODEV。
	 * 首次 Async 启用失败归还未提交的缓冲，已注册的回调保持绑定。
	 * 首次轮询失败前取得的字节仍可交付。失败后可修正问题再重试，成功后只调用一次。
	 */
	[[nodiscard]] int Start();

	/// 模块主动丢弃的累计字节数（ring 容量不足时整批丢弃），按 uint32_t 自然回绕。
	/// 不含未知的硬件损失及下游丢弃，可并发读取。
	[[nodiscard]] std::uint32_t DroppedBytes() const;

private:
	struct Impl;
	static constexpr std::size_t IMPL_SIZE = 512;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE]{};
	Impl& _impl;
};

} // namespace breeze::serial
