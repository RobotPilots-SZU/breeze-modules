/**
 * @file transmitter.hpp
 * @brief 发送队列、分块缓冲区和工作项。
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-19
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <atomic>
#include <breeze/serial/detail/callbacks.hpp>
#include <etl/queue_spsc_atomic.h>
#include <etl/span.h>
#include <zephyr/kernel.h>

namespace breeze::serial::detail
{
struct TxWork
{
	using Queue = etl::iqueue_spsc_atomic<std::uint8_t>;
	TxWork(
	    const device& uart,
	    Queue& queue,
	    Mode mode,
	    Callbacks& callbacks,
	    etl::span<std::uint8_t> block,
	    k_work_q& worker
	);
	void Send(etl::span<const std::uint8_t> bytes);
	void Submit(k_timeout_t delay = K_NO_WAIT);
	void Run();
	void Retry(int error);
	void Fail(int error);
	static void OnAsync(const device*, uart_event*, void*);
	static void OnIrq(const device*, void*);

	const device* const Uart;
	Queue* const Pending;
	k_work_q* const Worker;
	const Mode Method;
	etl::span<std::uint8_t> Block;
	k_work_delayable Work{};
	std::atomic<bool> Enabled{}; ///< 允许提交数据，永久故障后关闭。
	std::atomic<bool> Active{};  ///< 非轮询发送进行中，工作线程须等待驱动回调移交发送块。
	unsigned Retries = 0;
	k_timepoint_t RetryAfter{};
	std::size_t Offset = 0;
	std::size_t Length = 0;
};

template <Config C>
class Transmitter
{
	static_assert(
	    C.TxMode == Mode::Async || C.TxMode == Mode::Interrupt || C.TxMode == Mode::Polling,
	    "Set Config.TxMode to Mode::Async, Interrupt or Polling for Tx or TxRx"
	);
	static_assert(C.TxQueueSize > 0);
	static constexpr std::size_t CHUNK = 64;
	etl::queue_spsc_atomic<std::uint8_t, C.TxQueueSize> _queue{};
	// 驱动持有期间不复用。Polling 直接消费队列。
	alignas(C.TxMode == Mode::Async ? CHUNK : 1) std::uint8_t _block[C.TxMode == Mode::Polling ? 1 : CHUNK]{};
	TxWork _work;

public:
	Transmitter(const device& uart, Callbacks& callbacks, k_work_q& worker)
	    : _work(uart, _queue, C.TxMode, callbacks, _block, worker)
	{}

	TxWork& Work() { return _work; }
};
} // namespace breeze::serial::detail
