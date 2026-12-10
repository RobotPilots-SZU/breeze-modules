/**
 * @file module.cpp
 * @brief
 * @version 0.1
 *
 * @author Codex
 * @note
 * @date 2026-12-08
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#include <breeze/serial/module.hpp>

#include <algorithm>
#include <cassert>
#include <cstring>
#include <memory>
#include <optional>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

namespace breeze::serial
{

struct Module::Impl
{
	enum class RxState : std::uint8_t
	{
		Receiving,
		Stopped,
		Disabled,
	};

	struct ReceiveContext
	{
		k_work Work{};
		Impl* Owner = nullptr;
	};

	struct RecoveryContext
	{
		k_work_delayable Work{};
		Impl* Owner = nullptr;
	};

	Outputs& Out;
	Executor& Dispatcher;
	const device& Uart;
	StorageView Storage;
	Config Settings;
	std::size_t ReadIndex = 0;
	std::size_t WriteIndex = 0;
	std::size_t QueuedCount = 0;
	std::size_t DeliveryOffset = 0;
	std::size_t DeliveryLength = 0;
	ReceiveContext Receive{.Owner = this};
	RecoveryContext Recovery{.Owner = this};
	k_spinlock Lock{};
	RxState State = RxState::Disabled;
	bool OfferPending = false;
	bool BufferRequested = false;
	std::int64_t NextEnableTick = 0;
	bool Started = false;

	Impl(Outputs& out, Executor& executor, const device& uart, StorageView storage, Config config)
	    : Out(out),
	      Dispatcher(executor),
	      Uart(uart),
	      Storage(storage),
	      Settings(config)
	{
		if ((Settings.RxTimeoutUs < 0 && Settings.RxTimeoutUs != SYS_FOREVER_US) || Settings.RxRetryIntervalMs == 0 ||
		    Settings.OverflowPolicy > RxOverflowPolicy::DropOldest || Settings.Mode > ReceiveMode::Polling ||
		    (Settings.Mode == ReceiveMode::Polling && Settings.PollIntervalMs == 0))
		{
			__ASSERT(false, "Invalid UART RX configuration");
			k_panic();
		}
		k_work_init(&Receive.Work, [](k_work* work) {
			auto* context = CONTAINER_OF(work, ReceiveContext, Work);
			context->Owner->Deliver();
		});
		k_work_init_delayable(&Recovery.Work, [](k_work* work) {
			auto* context = CONTAINER_OF(k_work_delayable_from_work(work), RecoveryContext, Work);
			context->Owner->Recover();
		});
	}

	void WakeReceive()
	{
		[[maybe_unused]] const auto result = k_work_submit_to_queue(&Dispatcher.Queue(), &Receive.Work);
		assert(result >= 0);
	}

	void ScheduleRecovery(k_timeout_t delay)
	{
		[[maybe_unused]] const auto result = k_work_reschedule_for_queue(&Dispatcher.Queue(), &Recovery.Work, delay);
		assert(result >= 0);
	}

	etl::span<std::uint8_t> InputBuffer(std::size_t index)
	{
		return {Storage.Input.data() + index * Storage.InputSize, Storage.InputSize};
	}

	int EnableRx()
	{
		K_SPINLOCK(&Lock)
		{
			assert(!OfferPending);
			assert(std::all_of(Storage.FreeBuffers.begin(), Storage.FreeBuffers.end(), [](bool free) { return free; }));
			Storage.FreeBuffers[0] = false;
			OfferPending = true;
			BufferRequested = false;
			State = RxState::Receiving;
		}
		const auto result = uart_rx_enable(&Uart, InputBuffer(0).data(), InputBuffer(0).size(), Settings.RxTimeoutUs);
		K_SPINLOCK(&Lock)
		{
			if (result != 0)
			{
				Storage.FreeBuffers[0] = true;
			}
			OfferPending = false;
		}
		if (result == 0)
		{
			ProvideBuffer();
		}
		return result;
	}

	void ProvideBuffer()
	{
		for (;;)
		{
			std::optional<std::size_t> index;
			K_SPINLOCK(&Lock)
			{
				if (State == RxState::Receiving && BufferRequested && !OfferPending)
				{
					const auto free = std::find(Storage.FreeBuffers.begin(), Storage.FreeBuffers.end(), true);
					if (free != Storage.FreeBuffers.end())
					{
						index = static_cast<std::size_t>(free - Storage.FreeBuffers.begin());
						Storage.FreeBuffers[*index] = false;
						OfferPending = true;
						BufferRequested = false;
					}
				}
			}
			if (!index)
			{
				return;
			}
			const auto result = uart_rx_buf_rsp(&Uart, InputBuffer(*index).data(), InputBuffer(*index).size());
			bool recover = false;
			K_SPINLOCK(&Lock)
			{
				OfferPending = false;
				if (result != 0)
				{
					Storage.FreeBuffers[*index] = true;
					NextEnableTick =
					    k_uptime_ticks() + static_cast<std::int64_t>(k_ms_to_ticks_ceil64(Settings.RxRetryIntervalMs));
					if (State == RxState::Receiving)
					{
						State = RxState::Stopped;
					}
				}
				recover = State != RxState::Receiving;
			}
			if (recover)
			{
				ScheduleRecovery(K_NO_WAIT);
				return;
			}
		}
	}

	void Enqueue(etl::span<const std::uint8_t> bytes)
	{
		if (bytes.empty())
		{
			return;
		}
		bool queued = false;
		K_SPINLOCK(&Lock)
		{
			if (QueuedCount == Storage.Lengths.size() && Settings.OverflowPolicy == RxOverflowPolicy::DropOldest)
			{
				ReadIndex = (ReadIndex + 1) % Storage.Lengths.size();
				--QueuedCount;
			}
			if (QueuedCount < Storage.Lengths.size())
			{
				std::memcpy(Storage.Queue.data() + WriteIndex * Storage.Delivery.size(), bytes.data(), bytes.size());
				Storage.Lengths[WriteIndex] = bytes.size();
				WriteIndex = (WriteIndex + 1) % Storage.Lengths.size();
				++QueuedCount;
				queued = true;
			}
		}
		if (queued)
		{
			WakeReceive();
		}
	}

	static void OnUart(const device*, uart_event* event, void* userData)
	{
		auto& self = *static_cast<Impl*>(userData);
		switch (event->type)
		{
		case UART_RX_BUF_REQUEST:
			K_SPINLOCK(&self.Lock) { self.BufferRequested = true; }
			self.ProvideBuffer();
			break;
		case UART_RX_RDY:
			self.Enqueue({event->data.rx.buf + event->data.rx.offset, event->data.rx.len});
			break;
		case UART_RX_BUF_RELEASED: {
			const auto index =
			    static_cast<std::size_t>(event->data.rx_buf.buf - self.Storage.Input.data()) / self.Storage.InputSize;
			assert(index < self.Storage.FreeBuffers.size());
			assert(event->data.rx_buf.buf == self.InputBuffer(index).data());
			K_SPINLOCK(&self.Lock) { self.Storage.FreeBuffers[index] = true; }
			break;
		}
		case UART_RX_STOPPED:
			K_SPINLOCK(&self.Lock)
			{
				if (self.State == RxState::Receiving)
				{
					self.State = RxState::Stopped;
				}
			}
			self.ScheduleRecovery(K_NO_WAIT);
			break;
		case UART_RX_DISABLED:
			K_SPINLOCK(&self.Lock)
			{
				self.State = RxState::Disabled;
				self.BufferRequested = false;
			}
			self.ScheduleRecovery(K_NO_WAIT);
			break;
		default:
			break;
		}
	}

	static void OnInterrupt(const device*, void* userData)
	{
		auto& self = *static_cast<Impl*>(userData);
		uart_irq_update(&self.Uart);
		[[maybe_unused]] const auto errors = uart_err_check(&self.Uart);
		const auto buffer = self.InputBuffer(0);
		while (uart_irq_rx_ready(&self.Uart) > 0)
		{
			const auto length = uart_fifo_read(&self.Uart, buffer.data(), static_cast<int>(buffer.size()));
			if (length < 0)
			{
				uart_irq_rx_disable(&self.Uart);
				K_SPINLOCK(&self.Lock) { self.State = RxState::Stopped; }
				self.ScheduleRecovery(K_MSEC(self.Settings.RxRetryIntervalMs));
				break;
			}
			if (length != 0)
			{
				self.Enqueue({buffer.data(), static_cast<std::size_t>(length)});
			}
			if (static_cast<std::size_t>(length) < buffer.size())
			{
				break;
			}
		}
	}

	int ReadPolling()
	{
		const auto buffer = InputBuffer(0);
		std::size_t length = 0;
		int result = 0;
		while (length < buffer.size())
		{
			result = uart_poll_in(&Uart, buffer.data() + length);
			if (result != 0)
			{
				break;
			}
			++length;
		}
		if (length != 0)
		{
			Enqueue({buffer.data(), length});
		}
		return result == -1 ? 0 : result;
	}

	int StartInput()
	{
		switch (Settings.Mode)
		{
		case ReceiveMode::Async:
			if (const auto result = uart_callback_set(&Uart, OnUart, this); result != 0)
			{
				return result;
			}
			return EnableRx();
		case ReceiveMode::Interrupt:
			if (const auto result = uart_irq_callback_user_data_set(&Uart, OnInterrupt, this); result != 0)
			{
				return result;
			}
			K_SPINLOCK(&Lock) { State = RxState::Receiving; }
			uart_irq_rx_enable(&Uart);
			return 0;
		case ReceiveMode::Polling:
			K_SPINLOCK(&Lock) { State = RxState::Receiving; }
			return ReadPolling();
		}
		return -EINVAL;
	}

	void Deliver()
	{
		bool started = false;
		K_SPINLOCK(&Lock) { started = Started; }
		if (!started)
		{
			return;
		}
		constexpr std::size_t BATCH_SIZE = 4;
		for (std::size_t i = 0; i < BATCH_SIZE; ++i)
		{
			if (DeliveryOffset == DeliveryLength)
			{
				K_SPINLOCK(&Lock)
				{
					DeliveryOffset = 0;
					DeliveryLength = 0;
					if (QueuedCount != 0)
					{
						DeliveryLength = Storage.Lengths[ReadIndex];
						std::memcpy(
						    Storage.Delivery.data(), Storage.Queue.data() + ReadIndex * Storage.Delivery.size(),
						    DeliveryLength
						);
						ReadIndex = (ReadIndex + 1) % Storage.Lengths.size();
						--QueuedCount;
					}
				}
			}
			if (DeliveryLength == 0)
			{
				return;
			}
			const auto length = std::min(DeliveryLength - DeliveryOffset, Storage.DeliveryLimit);
			Out.Receive({Storage.Delivery.data() + DeliveryOffset, length});
			DeliveryOffset += length;
		}
		bool remaining = DeliveryOffset != DeliveryLength;
		K_SPINLOCK(&Lock) { remaining = remaining || QueuedCount != 0; }
		if (remaining)
		{
			WakeReceive();
		}
	}

	void Recover()
	{
		bool ready = false;
		RxState state{};
		std::int64_t remaining = 0;
		K_SPINLOCK(&Lock)
		{
			ready = Started && !OfferPending;
			state = State;
			remaining = NextEnableTick - k_uptime_ticks();
		}
		if (!ready)
		{
			return;
		}
		if (Settings.Mode == ReceiveMode::Polling)
		{
			const auto result = ReadPolling();
			ScheduleRecovery(K_MSEC(result == 0 ? Settings.PollIntervalMs : Settings.RxRetryIntervalMs));
			return;
		}
		if (Settings.Mode == ReceiveMode::Interrupt)
		{
			if (state == RxState::Stopped)
			{
				K_SPINLOCK(&Lock) { State = RxState::Receiving; }
				uart_irq_rx_enable(&Uart);
			}
			return;
		}
		if (state == RxState::Stopped)
		{
			const auto result = uart_rx_disable(&Uart);
			bool retry = false;
			K_SPINLOCK(&Lock) { retry = result != 0 && State == RxState::Stopped; }
			if (retry)
			{
				ScheduleRecovery(K_MSEC(Settings.RxRetryIntervalMs));
			}
			return;
		}
		if (state != RxState::Disabled)
		{
			return;
		}
		if (remaining > 0)
		{
			ScheduleRecovery(K_TICKS(remaining));
			return;
		}
		if (EnableRx() != 0)
		{
			K_SPINLOCK(&Lock)
			{
				State = RxState::Disabled;
				NextEnableTick =
				    k_uptime_ticks() + static_cast<std::int64_t>(k_ms_to_ticks_ceil64(Settings.RxRetryIntervalMs));
			}
			ScheduleRecovery(K_MSEC(Settings.RxRetryIntervalMs));
		}
	}
};

Module::Module(Executor& executor, const device& uart, StorageView storage, Config config)
    : _impl(*std::construct_at(reinterpret_cast<Impl*>(_storage), Out, executor, uart, storage, config))
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(Module));
}

Module::~Module() { std::destroy_at(&_impl); }

void Module::Start()
{
	assert(!k_is_in_isr());
	assert(_impl.Dispatcher.IsStarted());
	K_SPINLOCK(&_impl.Lock) { assert(!_impl.Started); }
	if (!device_is_ready(&_impl.Uart) || _impl.StartInput() != 0)
	{
		__ASSERT(false, "UART %s failed to start RX", _impl.Uart.name);
		k_panic();
	}
	bool recover = false;
	K_SPINLOCK(&_impl.Lock)
	{
		_impl.Started = true;
		recover = _impl.Settings.Mode == ReceiveMode::Polling || _impl.State != Impl::RxState::Receiving;
	}
	_impl.WakeReceive();
	if (recover)
	{
		_impl.ScheduleRecovery(K_NO_WAIT);
	}
}

} // namespace breeze::serial
