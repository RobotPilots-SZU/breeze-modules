/**
 * @file receiver.hpp
 * @brief 按配置分配接收队列和 DMA 缓冲区。
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-19
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <breeze/serial/detail/callbacks.hpp>
#include <etl/circular_buffer.h>
#include <etl/span.h>
#include <ramen.hpp>
#include <type_traits>
#include <zephyr/device.h>
#include <zephyr/kernel.h>

namespace breeze::serial::detail
{
template <Config C>
struct Storage
{
	static_assert(
	    C.RxMode == Mode::Async || C.RxMode == Mode::Interrupt || C.RxMode == Mode::Polling,
	    "Set Config.RxMode to Mode::Async, Interrupt or Polling for Rx or TxRx"
	);
	static_assert(C.RxQueueSize >= 2 && C.RxRetryIntervalMs);
	static_assert(C.RxMode != Mode::Polling || C.PollIntervalMs);
	static_assert(
	    C.RxMode != Mode::Async ||
	    (C.RxBufferSize && C.RxBufferSize <= 65535 && C.RxBufferSize <= C.RxQueueSize && C.RxTimeoutUs >= -1)
	);

#ifdef CONFIG_DCACHE_LINE_SIZE
	static constexpr auto ALIGNMENT = CONFIG_DCACHE_LINE_SIZE > 4 ? CONFIG_DCACHE_LINE_SIZE : 4;
#else
	static constexpr auto ALIGNMENT = 4;
#endif
	// 每块单独对齐，块尾填充不计入交给驱动的长度。
	struct alignas(ALIGNMENT) Block
	{
		std::uint8_t Data[C.RxBufferSize];
	};
	struct NoDma
	{};
	struct Dma
	{
		Block Buffers[C.DoubleBuffer ? 2 : 1]{};
	};

	etl::circular_buffer<std::uint8_t, C.RxQueueSize> Queue{};
	[[no_unique_address]] std::conditional_t<C.RxMode == Mode::Async, Dma, NoDma> Rx{};

	std::uint8_t* Buffer(unsigned index)
	{
		if constexpr (C.RxMode == Mode::Async)
		{
			return (index == 0 || C.DoubleBuffer) ? Rx.Buffers[index].Data : nullptr;
		}
		return nullptr;
	}
};

using Output = ramen::Pusher<etl::span<const std::uint8_t>>;

// 所有配置共用一份接收实现，避免按缓冲区尺寸重复生成状态机。
class Receiver
{
public:
	template <Config C>
	Receiver(const device& uart, Output& output, Storage<C>& storage, Callbacks& callbacks, k_work_q& worker)
	    : Receiver(uart, C, output, storage.Queue, storage.Buffer(0), storage.Buffer(1), callbacks, worker)
	{}
	~Receiver();
	Receiver(const Receiver&) = delete;
	Receiver& operator=(const Receiver&) = delete;
	void Start();
	k_work_q& Queue() const noexcept;

private:
	Receiver(
	    const device& uart,
	    const Config& settings,
	    Output& output,
	    etl::icircular_buffer<std::uint8_t>& queue,
	    std::uint8_t* first,
	    std::uint8_t* second,
	    Callbacks& callbacks,
	    k_work_q& worker
	);

	struct Impl;
	alignas(std::max_align_t) std::byte _storage[256]{};
	Impl& _impl;
};
} // namespace breeze::serial::detail
