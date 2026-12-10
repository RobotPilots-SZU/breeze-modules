/**
 * @file module.hpp
 * @brief
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-08
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "executor.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <etl/span.h>
#include <ramen.hpp>
#include <zephyr/device.h>

namespace breeze::serial
{

enum class RxOverflowPolicy : std::uint8_t
{
	DropNewest, ///< 队列满时丢弃本次新接收的数据块。
	DropOldest, ///< 队列满时移除最旧的待交付块，再将新块加入队尾。
};

enum class ReceiveMode : std::uint8_t
{
	Async,     ///< UART Async API；DMA 普通/循环模式由设备树和驱动决定。
	Interrupt, ///< IRQ/FIFO API，适用于普通 UART 和 USB CDC。
	Polling,   ///< 由执行器定时调用 uart_poll_in。
};

struct Config
{
	static constexpr std::int32_t DEFAULT_RX_TIMEOUT_US = 1000;
	static constexpr std::uint32_t DEFAULT_RX_RETRY_INTERVAL_MS = 100;

	ReceiveMode Mode = ReceiveMode::Async;
	/// 轮询周期，单位 ms，仅 Polling 模式使用。
	std::uint32_t PollIntervalMs = 1;

	/// 底层 UART RX 超时，单位 μs；具体行为遵循设备驱动约定。
	std::int32_t RxTimeoutUs = DEFAULT_RX_TIMEOUT_US;
	std::uint32_t RxRetryIntervalMs = DEFAULT_RX_RETRY_INTERVAL_MS;
	RxOverflowPolicy OverflowPolicy = RxOverflowPolicy::DropNewest;
};

/**
 * @brief 驱动接收缓冲；容量和数量按实例指定。
 * Async 模式按 DMA 要求放置内存，IRQ/Polling 模式可放普通 RAM。
 * 一个缓冲可供循环 DMA 或 IRQ/Polling 使用，普通 DMA 可用多个缓冲轮换。
 * 与 Module 一样存活到应用结束。
 */
template <std::size_t BufferSize = 512, std::size_t BufferCount = 2>
class RxBuffers
{
	static_assert(BufferSize > 0 && BufferSize <= 65535);
	static_assert(BufferCount > 0);
	friend class Module;

	std::array<std::uint8_t, BufferSize * BufferCount> Data{};
	std::array<bool, BufferCount> Free = [] {
		std::array<bool, BufferCount> free{};
		free.fill(true);
		return free;
	}();
};

/**
 * @brief 每口独占的固定块队列与交付缓冲。
 * 模板参数依次为单块字节数、队列块数、单次交付字节上限。
 * 与 Module 一样存活到应用结束；交给模块后不得由应用访问。
 */
template <std::size_t BlockSize = 1024, std::size_t QueueDepth = 2, std::size_t DeliverySize = 512>
class RxStorage
{
	static_assert(BlockSize > 0 && BlockSize <= 65535);
	static_assert(QueueDepth > 0);
	static_assert(DeliverySize > 0);
	friend class Module;

	std::array<std::uint8_t, BlockSize * QueueDepth> Queue{};
	std::array<std::size_t, QueueDepth> Lengths{};
	std::array<std::uint8_t, BlockSize> Delivery{};
};

struct Outputs
{
	/// 同步借用的数据块，仅在本次调用期间有效；块边界不代表协议帧边界。
	ramen::Pusher<etl::span<const std::uint8_t>> Receive{};
};

/**
 * @brief UART 字节流接收模块，每个实例绑定一个 UART 和一个执行器。
 * 所有 Out 端口在绑定执行器的线程中调用；回调应短小且不阻塞。
 * 实例、执行器及 DMA 存储存活到应用结束。UART 的接收接口
 * 由本实例独占；输出连接在启动前完成，运行期不销毁、改连或迁移。
 */
class Module
{
public:
	Outputs Out{};

	/// 配置合法性在构造时断言。
	template <
	    std::size_t BufferSize,
	    std::size_t BufferCount,
	    std::size_t BlockSize,
	    std::size_t QueueDepth,
	    std::size_t DeliverySize
	>
	Module(
	    Executor& executor,
	    const device& uart,
	    RxBuffers<BufferSize, BufferCount>& buffers,
	    RxStorage<BlockSize, QueueDepth, DeliverySize>& rx,
	    Config config = {}
	)
	    : Module(
	          executor,
	          uart,
	          StorageView{
	              .Input = buffers.Data,
	              .InputSize = BufferSize,
	              .FreeBuffers = buffers.Free,
	              .Queue = rx.Queue,
	              .Lengths = rx.Lengths,
	              .Delivery = rx.Delivery,
	              .DeliveryLimit = DeliverySize
	          },
	          config
	      )
	{
		static_assert(BufferSize <= BlockSize, "RX queue blocks must hold one complete input block");
	}
	~Module();
	Module(const Module&) = delete;
	Module(Module&&) = delete;
	Module& operator=(const Module&) = delete;
	Module& operator=(Module&&) = delete;

	/**
	 * @brief 注册 UART 回调并启动接收。
	 * 由启动线程在执行器启动后调用一次。设备未就绪、回调注册失败或首次启用失败时触发内核 panic。
	 */
	void Start();

private:
	struct StorageView
	{
		etl::span<std::uint8_t> Input;
		std::size_t InputSize;
		etl::span<bool> FreeBuffers;
		etl::span<std::uint8_t> Queue;
		etl::span<std::size_t> Lengths;
		etl::span<std::uint8_t> Delivery;
		std::size_t DeliveryLimit;
	};

	Module(Executor& executor, const device& uart, StorageView storage, Config config);
	struct Impl;
	static constexpr std::size_t IMPL_SIZE = 512;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE]{};
	Impl& _impl;
};

} // namespace breeze::serial
