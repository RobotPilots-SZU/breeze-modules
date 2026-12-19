/**
 * @file transmitter.hpp
 * @brief
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-19
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <breeze/serial/detail/callbacks.hpp>
#include <etl/queue_spsc_atomic.h>
#include <etl/span.h>
#include <zephyr/kernel.h>

namespace breeze::serial::detail
{
struct TxWork
{
	using Queue = etl::iqueue_spsc_atomic<std::uint8_t>;
	TxWork(const device& uart, Queue& queue, Mode mode, Callbacks& callbacks, etl::span<std::uint8_t> block);
	void Start();
	void Send(etl::span<const std::uint8_t> bytes);
	void Submit(k_timeout_t delay = K_NO_WAIT);
	void Run();
	void Retry(int error);
	void Fail(int error);
	static void OnAsync(const device*, uart_event*, void*);
	static void OnIrq(const device*, void*);

	const device* const Uart;
	Queue* const Pending;
	const Mode Method;
	Callbacks* const Hooks;
	etl::span<std::uint8_t> Block;
	k_work_delayable Work{};
	std::atomic<bool> Enabled{};
	std::atomic<bool> Active{};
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
	Transmitter(const device& uart, Callbacks& callbacks)
	    : _work(uart, _queue, C.TxMode, callbacks, _block)
	{}

	void Start() { _work.Start(); }
	void Send(etl::span<const std::uint8_t> bytes) { _work.Send(bytes); }
};
} // namespace breeze::serial::detail
