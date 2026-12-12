/**
 * @file module.cpp
 * @brief UART 接收与执行器交付。
 * @version 0.1
 *
 * @author GPT-6.1 Sol
 * @date 2026-12-08
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#include <algorithm>
#include <atomic>
#include <breeze/serial/module.hpp>
#include <cerrno>
#include <memory>
#include <type_traits>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

namespace breeze::serial
{
struct Module::Impl
{
	enum class RxState : std::uint8_t
	{
		Disabled,
		Receiving,
		Stopped,
		Disabling,
	};
	Module* const owner;
	Executor* const dispatcher;
	const device* const uart;
	const RxBuffers buffers;
	const Config settings;
	const std::size_t bufferSize = buffers.Free.empty() ? 0 : buffers.Data.size() / buffers.Free.size();
	ring_buf Ring{};
	k_spinlock Lock{};
	k_work DeliveryWork{};
	k_work_delayable RxWork{};
	RxState State = RxState::Disabled;
	bool Submitting = false;
	bool Requested = false;
	k_timepoint_t EnableAfter = sys_timepoint_calc(K_NO_WAIT);
	std::atomic<std::uint32_t> Dropped{};

	void Init(RxStorage storage)
	{
		__ASSERT_NO_MSG(bufferSize > 0 && bufferSize <= 65535 && buffers.Data.size() % buffers.Free.size() == 0);
		__ASSERT_NO_MSG(storage.Queue.size() >= bufferSize && storage.Queue.size() <= RING_BUFFER_MAX_SIZE);
		__ASSERT_NO_MSG(settings.DeliverySize > 0);
		__ASSERT_NO_MSG(settings.Mode != ReceiveMode::Polling || settings.PollIntervalMs > 0);
		[[maybe_unused]] const bool validTimeout = settings.RxTimeoutUs >= 0 || settings.RxTimeoutUs == SYS_FOREVER_US;
		__ASSERT_NO_MSG(settings.Mode != ReceiveMode::Async || (settings.RxRetryIntervalMs > 0 && validTimeout));
		ring_buf_init(&Ring, storage.Queue.size(), storage.Queue.data());
		std::fill(buffers.Free.begin(), buffers.Free.end(), true);
		k_work_init(&DeliveryWork, [](k_work* work) { CONTAINER_OF(work, Impl, DeliveryWork)->Deliver(); });
		k_work_init_delayable(&RxWork, [](k_work* work) {
			auto& self = *CONTAINER_OF(k_work_delayable_from_work(work), Impl, RxWork);
			if (self.settings.Mode == ReceiveMode::Polling)
			{
				Require(self.Poll() == 0);
			}
			else
			{
				self.Recover();
			}
		});
	}

	static void Require(bool condition)
	{
		if (!condition)
		{
			k_panic();
		}
	}

	void ScheduleRx(k_timeout_t delay)
	{
		Require(k_work_schedule_for_queue(&dispatcher->Queue(), &RxWork, delay) >= 0);
	}

	void Enqueue(etl::span<const std::uint8_t> bytes)
	{
		if (bytes.empty())
		{
			return;
		}
		bool accepted = false;
		K_SPINLOCK(&Lock)
		{
			accepted = ring_buf_space_get(&Ring) >= bytes.size();
			if (accepted)
			{
				ring_buf_put(&Ring, bytes.data(), bytes.size());
			}
		}
		if (accepted)
		{
			Require(k_work_submit_to_queue(&dispatcher->Queue(), &DeliveryWork) >= 0);
		}
		else
		{
			Dropped.fetch_add(bytes.size(), std::memory_order_relaxed);
		}
	}

	int Poll()
	{
		const auto buffer = buffers.Data.first(bufferSize);
		std::size_t size = 0;
		int result = 0;
		while (size < buffer.size() && (result = uart_poll_in(uart, buffer.data() + size)) == 0)
		{
			++size;
		}
		Enqueue({buffer.data(), size});
		if (result == 0 || result == -1)
		{
			ScheduleRx(K_MSEC(settings.PollIntervalMs));
		}
		return result == -1 ? 0 : result;
	}

	int EnableRx()
	{
		K_SPINLOCK(&Lock)
		{
			__ASSERT_NO_MSG(State == RxState::Disabled && !Submitting && AllReleased());
			buffers.Free[0] = false;
			Submitting = true;
			State = RxState::Receiving;
			EnableAfter = sys_timepoint_calc(K_NO_WAIT);
		}
		const int result = uart_rx_enable(uart, buffers.Data.data(), bufferSize, settings.RxTimeoutUs);
		auto key = k_spin_lock(&Lock);
		Submitting = false;
		if (result == 0)
		{
			ServiceRx(key);
		}
		else
		{
			buffers.Free[0] = true;
			State = RxState::Disabled;
			EnableAfter = sys_timepoint_calc(K_MSEC(settings.RxRetryIntervalMs));
			k_spin_unlock(&Lock, key);
		}
		return result;
	}

	bool AllReleased() const { return std::ranges::find(buffers.Free, false) == buffers.Free.end(); }

	// 持有 Lock 进入，返回前释放。调用驱动和调度恢复均在锁外。
	void ServiceRx(k_spinlock_key_t key)
	{
		while (State == RxState::Receiving && !Submitting && Requested)
		{
			const auto free = std::find(buffers.Free.begin(), buffers.Free.end(), true);
			if (free == buffers.Free.end() || std::count(buffers.Free.begin(), buffers.Free.end(), false) == 2)
			{
				break;
			}
			// 调用驱动前消费请求，避免重入时再次响应同一请求。
			Requested = false;
			Submitting = true;
			*free = false;
			k_spin_unlock(&Lock, key);
			const int result =
			    uart_rx_buf_rsp(uart, buffers.Data.data() + (free - buffers.Free.begin()) * bufferSize, bufferSize);
			Require(result == 0 || result == -EBUSY || result == -EACCES);
			key = k_spin_lock(&Lock);
			Submitting = false;
			if (result != 0)
			{
				*free = true;
			}
			if (result == -EACCES && State == RxState::Receiving)
			{
				State = RxState::Disabling; // 等待驱动的 UART_RX_DISABLED，避免重复停用。
			}
		}
		const bool recover = !Submitting && (State == RxState::Stopped || State == RxState::Disabled);
		k_spin_unlock(&Lock, key);
		if (recover)
		{
			ScheduleRx(K_NO_WAIT);
		}
	}

	static void OnUart(const device*, uart_event* event, void* data)
	{
		auto& self = *static_cast<Impl*>(data);
		if (event->type == UART_RX_RDY)
		{
			const auto& rx = event->data.rx;
			if (rx.len != 0)
			{
				self.Enqueue({rx.buf + rx.offset, rx.len});
			}
			return;
		}
		auto key = k_spin_lock(&self.Lock);
		switch (event->type)
		{
		case UART_RX_BUF_REQUEST:
			self.Requested = self.State == RxState::Receiving;
			break;
		case UART_RX_BUF_RELEASED: {
			const auto offset = reinterpret_cast<std::uintptr_t>(event->data.rx_buf.buf) -
			                    reinterpret_cast<std::uintptr_t>(self.buffers.Data.data());
			const auto index = offset / self.bufferSize;
			__ASSERT_NO_MSG(
			    offset < self.buffers.Data.size() && offset % self.bufferSize == 0 && !self.buffers.Free[index]
			);
			self.buffers.Free[index] = true;
			break;
		}
		case UART_RX_STOPPED:
			if (self.State != RxState::Receiving)
			{
				break;
			}
			self.State = RxState::Stopped;
			self.EnableAfter = sys_timepoint_calc(K_MSEC(self.settings.RxRetryIntervalMs));
			break;
		case UART_RX_DISABLED:
			self.State = RxState::Disabled;
			self.Requested = false;
			break;
		default:
			break;
		}
		self.ServiceRx(key);
	}

	static void OnInterrupt(const device*, void* data)
	{
		auto& self = *static_cast<Impl*>(data);
		uart_irq_update(self.uart);
		const int ready = uart_irq_rx_ready(self.uart);
		Require(ready >= 0);
		if (ready == 0)
		{
			return;
		}
		const auto buffer = self.buffers.Data.first(self.bufferSize);
		for (;;)
		{
			const int size = uart_fifo_read(self.uart, buffer.data(), static_cast<int>(buffer.size()));
			Require(size >= 0);
			self.Enqueue({buffer.data(), static_cast<std::size_t>(size)});
			if (size < static_cast<int>(buffer.size()))
			{
				break;
			}
		}
	}

	int Start()
	{
		__ASSERT_NO_MSG(!k_is_in_isr() && k_work_queue_thread_get(&dispatcher->Queue()) != nullptr);
		if (!device_is_ready(uart))
		{
			return -ENODEV;
		}
		if (settings.Mode == ReceiveMode::Polling)
		{
			return Poll();
		}
		if (settings.Mode == ReceiveMode::Async)
		{
			const int result = uart_callback_set(uart, OnUart, this);
			return result == 0 ? EnableRx() : result;
		}
		__ASSERT_NO_MSG(settings.Mode == ReceiveMode::Interrupt);
		const int result = uart_irq_callback_user_data_set(uart, OnInterrupt, this);
		if (result == 0)
		{
			uart_irq_rx_enable(uart);
		}
		return result;
	}

	void Recover()
	{
		auto delay = K_FOREVER;
		bool disable = false;
		K_SPINLOCK(&Lock)
		{
			disable = State == RxState::Stopped && !Submitting;
			if (disable)
			{
				State = RxState::Disabling;
			}
			else if (State == RxState::Disabled && !Submitting && AllReleased())
			{
				delay = sys_timepoint_timeout(EnableAfter);
			}
		}
		if (disable)
		{
			const int result = uart_rx_disable(uart);
			Require(result == 0 || result == -EFAULT);
		}
		else if (K_TIMEOUT_EQ(delay, K_NO_WAIT))
		{
			const int result = EnableRx();
			if (result == 0)
			{
				return;
			}
			Require(result == -EFAULT || result == -EINVAL || result == -EAGAIN);
			delay = K_MSEC(settings.RxRetryIntervalMs);
		}
		if (!K_TIMEOUT_EQ(delay, K_FOREVER))
		{
			ScheduleRx(delay);
		}
	}

	void Deliver()
	{
		std::uint8_t* bytes = nullptr;
		const auto size = std::min<std::size_t>(settings.DeliverySize, ring_buf_get_ptr(&Ring, &bytes, 0));
		if (size == 0)
		{
			return;
		}
		owner->OutReceive({bytes, size});
		ring_buf_consume(&Ring, size);
		if (!ring_buf_is_empty(&Ring))
		{
			Require(k_work_submit_to_queue(&dispatcher->Queue(), &DeliveryWork) >= 0);
		}
	}
};

Module::Module(Executor& executor, const device& uart, RxBuffers buffers, RxStorage storage, Config config)
    : _impl(*std::construct_at(reinterpret_cast<Impl*>(_storage), this, &executor, &uart, buffers, config))
{
	static_assert(std::is_standard_layout_v<Impl>);
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(Module));
	static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
	_impl.Init(storage);
}

Module::~Module() { std::destroy_at(&_impl); }
int Module::Start() { return _impl.Start(); }
std::uint32_t Module::DroppedBytes() const { return _impl.Dropped.load(std::memory_order_relaxed); }
} // namespace breeze::serial
