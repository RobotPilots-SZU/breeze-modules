/**
 * @file module.cpp
 * @brief 在串口专用工作队列交付 UART 接收数据。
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
#include <new>
#include <type_traits>
#include <zephyr/drivers/uart.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "worker.hpp"

// DEVICE_API_GET 在断言开启时引用全局链接符号，需在全局命名空间展开。
static bool CanReceive(const device* uart, const breeze::serial::Config& config)
{
	using breeze::serial::Mode;
	const auto* api = DEVICE_API_GET(uart, uart);
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	if (config.RxMode == Mode::Interrupt)
	{
		return api->irq_callback_set && api->irq_rx_enable && api->irq_rx_disable && api->irq_rx_ready && api->fifo_read;
	}
#endif
#ifdef CONFIG_UART_ASYNC_API
	if (config.RxMode == Mode::Async)
	{
		return api->callback_set && api->rx_enable && api->rx_disable && (!config.DoubleBuffer || api->rx_buf_rsp);
	}
#endif
	return config.RxMode == Mode::Polling && api->poll_in;
}

namespace breeze::serial
{
LOG_MODULE_REGISTER(breeze_serial);

namespace
{
K_KERNEL_STACK_DEFINE(serialStack, CONFIG_SERIAL_STACK_SIZE);
k_work_q serialQueue{};

int InitQueue()
{
	return detail::InitWorker(serialQueue, serialStack, K_KERNEL_STACK_SIZEOF(serialStack), "serial_rx");
}
SYS_INIT(InitQueue, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
} // namespace

namespace detail
{
struct Receiver::Impl
{
	enum class RxState : std::uint8_t
	{
		Disabled,
		Receiving,
		Stopped,
		Disabling,
	};
	Output* const output;
	const device* const uart;
	const Config* const settings;
	etl::icircular_buffer<std::uint8_t>* const ring;
	std::uint8_t* const buffers[2];
	Callbacks* const callbacks;
	static constexpr std::size_t POLL_CHUNK = 32, IRQ_CHUNK = 64;
	const std::size_t bufferSize =
	    settings->RxMode == Mode::Async
	        ? settings->RxBufferSize
	        : std::min(ring->capacity(), settings->RxMode == Mode::Polling ? POLL_CHUNK : IRQ_CHUNK);
	bool inUse[2]{};
	std::uint8_t enableFailures = 0;
	std::atomic<bool> failed{};
	std::atomic<bool> irqEnabled{};
	bool pollWaiting = false;
	k_spinlock Lock{};
	k_work DeliveryWork{};
	k_work_delayable RxWork{};
	RxState State = RxState::Disabled;
	bool Submitting = false;
	bool Requested = false;
	k_timepoint_t EnableAfter = sys_timepoint_calc(K_NO_WAIT);

	void Init()
	{
		k_work_init(&DeliveryWork, [](k_work* work) { CONTAINER_OF(work, Impl, DeliveryWork)->Deliver(); });
		k_work_init_delayable(&RxWork, [](k_work* work) {
			CONTAINER_OF(k_work_delayable_from_work(work), Impl, RxWork)->RunRx();
		});
	}

	void Fail(const char* operation, int error)
	{
		if (!failed.exchange(true))
		{
			LOG_ERR("%s: %s (%d)", uart->name, operation, error);
		}
	}

	void ScheduleRx(k_timeout_t delay)
	{
		if (const int rc = k_work_schedule_for_queue(&serialQueue, &RxWork, delay); rc < 0)
		{
			Fail("schedule RX", rc);
		}
	}

	void SubmitDelivery()
	{
		if (const int rc = k_work_submit_to_queue(&serialQueue, &DeliveryWork); rc < 0)
		{
			Fail("submit delivery", rc);
		}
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
			accepted = ring->available() >= bytes.size();
			if (accepted)
			{
				ring->push(bytes.begin(), bytes.end());
			}
		}
		if (accepted)
		{
			SubmitDelivery();
		}
		else
		{
			LOG_WRN_RATELIMIT("%s: RX queue full, dropped %zu bytes", uart->name, bytes.size());
		}
	}

	void Poll()
	{
		// Poll 是唯一生产者。满队列由 Deliver 释放空间后唤醒。
		std::size_t limit = 0;
		K_SPINLOCK(&Lock)
		{
			limit = std::min(bufferSize, ring->available());
			pollWaiting = limit == 0;
		}
		if (!limit)
		{
			return;
		}
		std::uint8_t buffer[POLL_CHUNK];
		std::size_t size = 0;
		int result = 0;
		while (size < limit && (result = uart_poll_in(uart, buffer + size)) == 0)
		{
			++size;
		}
		Enqueue({buffer, size});
		if (result == 0 || result == -1)
		{
			ScheduleRx(size == limit ? K_NO_WAIT : K_MSEC(settings->PollIntervalMs));
		}
		else if (result == -EBUSY || result == -EAGAIN || result == -EIO)
		{
			LOG_DBG("%s: retry poll (%d)", uart->name, result);
			ScheduleRx(K_MSEC(settings->RxRetryIntervalMs));
		}
		else
		{
			Fail("poll", result);
		}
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
		const int result = uart_rx_enable(uart, buffers[0], bufferSize, settings->RxTimeoutUs);
		K_SPINLOCK(&Lock)
		{
			Submitting = false;
			if (!result)
			{
				enableFailures = 0;
			}
			else
			{
				inUse[0] = false;
				Requested = false;
				State = RxState::Disabled;
				EnableAfter = sys_timepoint_calc(K_MSEC(settings->RxRetryIntervalMs));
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
			const auto buffer = buffers[index];
			if (Submitting || State != RxState::Receiving || !Requested || inUse[index] || !buffer)
			{
				const bool recover =
				    !Submitting && (State == RxState::Stopped || (State == RxState::Disabled && !failed));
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

			const int result = uart_rx_buf_rsp(uart, buffer, bufferSize);
			bool report = false;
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
					if (State == RxState::Receiving)
					{
						State = RxState::Stopped;
					}
					report = !failed.exchange(true);
				}
			}
			if (report)
			{
				LOG_ERR("%s: RX buffer response failed (%d)", uart->name, result);
			}
		}
	}

	static void OnUart(const device*, uart_event* event, void* data)
	{
		auto& self = *static_cast<Impl*>(data);
		if (event->type == UART_RX_RDY)
		{
			const auto& rx = event->data.rx;
			if (rx.len != 0 && !self.failed)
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
				const unsigned index = buffer == self.buffers[0] ? 0 : 1;
				__ASSERT_NO_MSG((!index || buffer == self.buffers[1]) && self.inUse[index]);
				self.inUse[index] = false;
				break;
			}
			case UART_RX_STOPPED:
				if (self.State != RxState::Receiving)
				{
					break;
				}
				self.State = RxState::Stopped;
				self.EnableAfter = sys_timepoint_calc(K_MSEC(self.settings->RxRetryIntervalMs));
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
		if (!self.irqEnabled)
		{
			return;
		}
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
			self.irqEnabled = false;
			uart_irq_rx_disable(self.uart);
			self.Fail("IRQ receive", result);
		}
	}

	void Start()
	{
		__ASSERT_NO_MSG(!k_is_in_isr());
		if (!device_is_ready(uart))
		{
			Fail("device not ready", -ENODEV);
			return;
		}
		if (!CanReceive(uart, *settings))
		{
			Fail("RX unavailable", -ENOTSUP);
			return;
		}
		RunRx();
	}

	void RunRx()
	{
		if (settings->RxMode == Mode::Polling)
		{
			Poll();
			return;
		}
		if (const int rc = callbacks->Register(uart, settings->RxMode))
		{
			if (rc == -EAGAIN || rc == -EBUSY)
			{
				ScheduleRx(K_MSEC(settings->RxRetryIntervalMs));
			}
			else
			{
				Fail("register callback", rc);
			}
			return;
		}
		if (settings->RxMode == Mode::Interrupt)
		{
			// 驱动使能时可能同步触发回调。
			irqEnabled = true;
			uart_irq_rx_enable(uart);
			return;
		}
		Recover();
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
			else if (State == RxState::Disabled && !failed && !Submitting && !inUse[0] && !inUse[1])
			{
				delay = sys_timepoint_timeout(EnableAfter);
			}
		}
		if (disable)
		{
			LOG_DBG("%s: stopping RX", uart->name);
			const int result = uart_rx_disable(uart);
			if (result && result != -EFAULT)
			{
				Fail("disable RX", result);
			}
		}
		else if (K_TIMEOUT_EQ(delay, K_NO_WAIT))
		{
			const int result = EnableRx();
			if (!result)
			{
				return;
			}
			// 配置或内存错误只做有限次重试，避免永久空转。
			if (result != -EBUSY && result != -EAGAIN &&
			    ((result != -EFAULT && result != -EINVAL) || ++enableFailures >= 3))
			{
				Fail("enable RX", result);
				return;
			}
			LOG_DBG("%s: retry RX enable (%d)", uart->name, result);
			delay = K_MSEC(settings->RxRetryIntervalMs);
		}
		if (!K_TIMEOUT_EQ(delay, K_FOREVER))
		{
			ScheduleRx(delay);
		}
	}

	void Deliver()
	{
		auto& queue = *ring;
		etl::span<const std::uint8_t> bytes{};
		K_SPINLOCK(&Lock)
		{
			if (!queue.empty())
			{
				// ETL 额外保留一个槽位。只借出回绕前的连续段，回调结束后再释放。
				const auto contiguous = queue.capacity() + 1 - queue.begin().get_index();
				bytes = {&queue.front(), std::min({queue.capacity() / 2, queue.size(), contiguous})};
			}
		}
		if (bytes.empty())
		{
			return;
		}
		(*output)(bytes);
		bool more = false;
		bool resumePoll = false;
		K_SPINLOCK(&Lock)
		{
			queue.pop(bytes.size());
			more = !queue.empty();
			resumePoll = pollWaiting;
			pollWaiting = false;
		}
		if (more)
		{
			SubmitDelivery();
		}
		if (resumePoll)
		{
			ScheduleRx(K_NO_WAIT);
		}
	}
};

Receiver::Receiver(
    const device& uart,
    const Config& settings,
    Output& output,
    etl::icircular_buffer<std::uint8_t>& queue,
    std::uint8_t* first,
    std::uint8_t* second,
    Callbacks& callbacks
)
    : _impl(*::new (_storage) Impl{&output, &uart, &settings, &queue, {first, second}, &callbacks})
{
	static_assert(std::is_standard_layout_v<Impl>);
	static_assert(sizeof(Impl) <= sizeof(_storage));
	static_assert(alignof(Impl) <= alignof(Receiver));
	if (settings.RxMode != Mode::Polling)
	{
		callbacks.Rx = {&_impl, Impl::OnUart, Impl::OnInterrupt};
	}
	_impl.Init();
}

Receiver::~Receiver() { std::destroy_at(&_impl); }
void Receiver::Start() { _impl.Start(); }
} // namespace detail
} // namespace breeze::serial
