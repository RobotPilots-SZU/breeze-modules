/**
 * @file module.cpp
 * @brief 在应用工作队列交付 UART 接收数据。
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-18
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
	k_work_q* const workQueue;
	const device* const uart;
	const Storage storage;
	const Config settings;
	static constexpr std::size_t POLL_CHUNK = 32, IRQ_CHUNK = 64;
	std::size_t bufferSize = 0; // 配置无效时保持为零，Start 返回 -EINVAL。
	bool inUse[2]{};
	std::uint8_t enableFailures = 0;
	std::atomic<int> Error{};
	ring_buf Ring{};
	k_spinlock Lock{};
	k_work DeliveryWork{};
	k_work_delayable RxWork{};
	RxState State = RxState::Disabled;
	bool Submitting = false;
	bool Requested = false;
	k_timepoint_t EnableAfter = sys_timepoint_calc(K_NO_WAIT);
	std::atomic<std::uint32_t> Dropped{};

	void Init()
	{
		const auto capacity = storage.Queue.size();
		if (!capacity || capacity > RING_BUFFER_MAX_SIZE || !settings.DeliverySize)
		{
			return;
		}
		switch (settings.Mode)
		{
		case ReceiveMode::Async: {
			const auto size = storage.Buffer.size();
			const auto next = storage.NextBuffer;
			if (!size || size > 65535 || size > capacity || (!next.empty() && next.size() != size) ||
			    !settings.RxRetryIntervalMs || (settings.RxTimeoutUs < 0 && settings.RxTimeoutUs != SYS_FOREVER_US))
			{
				return;
			}
			const auto overlaps = [](auto a, auto b) {
				const auto x = reinterpret_cast<std::uintptr_t>(a.data());
				const auto y = reinterpret_cast<std::uintptr_t>(b.data());
				return x <= y ? y - x < a.size() : x - y < b.size();
			};
			if (overlaps(storage.Buffer, storage.Queue) ||
			    (!next.empty() && (overlaps(next, storage.Buffer) || overlaps(next, storage.Queue))))
			{
				return;
			}
			bufferSize = size;
			break;
		}
		case ReceiveMode::Polling:
			if (!settings.PollIntervalMs || !settings.RxRetryIntervalMs)
			{
				return;
			}
			bufferSize = std::min(capacity, POLL_CHUNK);
			break;
		case ReceiveMode::Interrupt:
			bufferSize = std::min(capacity, IRQ_CHUNK);
			break;
		default:
			return;
		}
		ring_buf_init(&Ring, capacity, storage.Queue.data());
		k_work_init(&DeliveryWork, [](k_work* work) { CONTAINER_OF(work, Impl, DeliveryWork)->Deliver(); });
		k_work_init_delayable(&RxWork, [](k_work* work) {
			auto& self = *CONTAINER_OF(k_work_delayable_from_work(work), Impl, RxWork);
			if (self.settings.Mode == ReceiveMode::Polling)
			{
				const int result = self.Poll();
				if (result == -EBUSY || result == -EAGAIN || result == -EIO)
				{
					self.ScheduleRx(K_MSEC(self.settings.RxRetryIntervalMs));
				}
				else if (result)
				{
					self.Error = result;
				}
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

	void ScheduleRx(k_timeout_t delay) { Require(k_work_schedule_for_queue(workQueue, &RxWork, delay) >= 0); }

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
			Require(k_work_submit_to_queue(workQueue, &DeliveryWork) >= 0);
		}
		else
		{
			Dropped.fetch_add(bytes.size(), std::memory_order_relaxed);
		}
	}

	int Poll()
	{
		std::uint8_t buffer[POLL_CHUNK];
		std::size_t size = 0;
		int result = 0;
		while (size < bufferSize && (result = uart_poll_in(uart, buffer + size)) == 0)
		{
			++size;
		}
		Enqueue({buffer, size});
		if (result == 0 || result == -1)
		{
			ScheduleRx(size == bufferSize ? K_NO_WAIT : K_MSEC(settings.PollIntervalMs));
		}
		return result == -1 ? 0 : result;
	}

	int EnableRx()
	{
		K_SPINLOCK(&Lock)
		{
			__ASSERT_NO_MSG(State == RxState::Disabled && !Submitting && !inUse[0] && !inUse[1]);
			inUse[0] = true;
			Submitting = true;
			State = RxState::Receiving;
			EnableAfter = sys_timepoint_calc(K_NO_WAIT);
		}
		const int result = uart_rx_enable(uart, storage.Buffer.data(), bufferSize, settings.RxTimeoutUs);
		K_SPINLOCK(&Lock)
		{
			Submitting = false;
			if (result != 0)
			{
				inUse[0] = false;
				Requested = false;
				State = RxState::Disabled;
				EnableAfter = sys_timepoint_calc(K_MSEC(settings.RxRetryIntervalMs));
			}
		}
		if (!result)
		{
			ServiceRx();
		}
		return result;
	}

	// 只在锁内预占缓冲区。驱动可能在返回前同步发出新的请求或释放通知。
	void ServiceRx()
	{
		for (;;)
		{
			const auto key = k_spin_lock(&Lock);
			const unsigned index = inUse[0] ? 1 : 0;
			const auto buffer = index ? storage.NextBuffer : storage.Buffer;
			if (Submitting || State != RxState::Receiving || !Requested || inUse[index] || buffer.empty())
			{
				const bool recover =
				    !Submitting && (State == RxState::Stopped || (State == RxState::Disabled && !Error));
				k_spin_unlock(&Lock, key);
				if (recover)
				{
					ScheduleRx(K_NO_WAIT);
				}
				return;
			}
			Requested = false;
			Submitting = true;
			inUse[index] = true;
			k_spin_unlock(&Lock, key);

			const int result = uart_rx_buf_rsp(uart, buffer.data(), bufferSize);
			K_SPINLOCK(&Lock)
			{
				Submitting = false;
				if (!result)
				{
					K_SPINLOCK_BREAK;
				}
				inUse[index] = false;
				if (result == -EACCES)
				{
					if (State == RxState::Receiving)
					{
						State = RxState::Disabling;
					}
				}
				else if (result != -EBUSY)
				{
					Error = result;
					if (State == RxState::Receiving)
					{
						State = RxState::Stopped;
					}
				}
			}
		}
	}

	static void OnUart(const device*, uart_event* event, void* data)
	{
		auto& self = *static_cast<Impl*>(data);
		if (event->type == UART_RX_RDY)
		{
			const auto& rx = event->data.rx;
			if (rx.len != 0 && !self.Error)
			{
				self.Enqueue({rx.buf + rx.offset, rx.len});
			}
			return;
		}
		K_SPINLOCK(&self.Lock)
		{
			switch (event->type)
			{
			case UART_RX_BUF_REQUEST:
				self.Requested = self.State == RxState::Receiving;
				break;
			case UART_RX_BUF_RELEASED: {
				const auto* buffer = event->data.rx_buf.buf;
				const unsigned index = buffer == self.storage.Buffer.data() ? 0 : 1;
				__ASSERT_NO_MSG((!index || buffer == self.storage.NextBuffer.data()) && self.inUse[index]);
				self.inUse[index] = false;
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
		}
		self.ServiceRx();
	}

	static void OnInterrupt(const device*, void* data)
	{
		auto& self = *static_cast<Impl*>(data);
		uart_irq_update(self.uart);
		int result = uart_irq_rx_ready(self.uart);
		std::uint8_t buffer[IRQ_CHUNK];
		while (result > 0)
		{
			result = uart_fifo_read(self.uart, buffer, static_cast<int>(self.bufferSize));
			if (result <= 0)
			{
				break;
			}
			self.Enqueue({buffer, static_cast<std::size_t>(result)});
			if (result < static_cast<int>(self.bufferSize))
			{
				return;
			}
		}
		if (result < 0)
		{
			self.Error = result;
			uart_irq_rx_disable(self.uart);
		}
	}

	int Start()
	{
		__ASSERT_NO_MSG(!k_is_in_isr());
		if (!bufferSize || !k_work_queue_thread_get(workQueue))
		{
			return -EINVAL;
		}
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
			else if (State == RxState::Disabled && !Error && !Submitting && !inUse[0] && !inUse[1])
			{
				delay = sys_timepoint_timeout(EnableAfter);
			}
		}
		if (disable)
		{
			const int result = uart_rx_disable(uart);
			if (result && result != -EFAULT)
			{
				Error = result;
			}
		}
		else if (K_TIMEOUT_EQ(delay, K_NO_WAIT))
		{
			const int result = EnableRx();
			if (!result)
			{
				enableFailures = 0;
				return;
			}
			// 配置或内存错误只做有限次重试，避免永久空转。
			if (result != -EBUSY && result != -EAGAIN &&
			    ((result != -EFAULT && result != -EINVAL) || ++enableFailures >= 3))
			{
				Error = result;
				return;
			}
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
			Require(k_work_submit_to_queue(workQueue, &DeliveryWork) >= 0);
		}
	}
};

Module::Module(const device& uart, k_work_q& workQueue, Storage storage, Config config)
    : _impl(*std::construct_at(reinterpret_cast<Impl*>(_storage), this, &workQueue, &uart, storage, config))
{
	static_assert(std::is_standard_layout_v<Impl>);
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(Module));
	static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
	_impl.Init();
}

Module::~Module() { std::destroy_at(&_impl); }
int Module::Start() { return _impl.Start(); }
int Module::Error() const { return _impl.Error.load(); }
std::uint32_t Module::DroppedBytes() const { return _impl.Dropped.load(std::memory_order_relaxed); }
} // namespace breeze::serial
