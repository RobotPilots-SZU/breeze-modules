/**
 * @file transmitter.cpp
 * @brief
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-19
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#include <breeze/serial/detail/transmitter.hpp>
#include <type_traits>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>

#include "worker.hpp"

// DEVICE_API_GET 在断言开启时引用全局链接符号，需在全局命名空间展开。
static bool CanTransmit(const device* uart, breeze::serial::Mode mode)
{
	using breeze::serial::Mode;
	const auto* api = DEVICE_API_GET(uart, uart);
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	if (mode == Mode::Interrupt)
	{
		return api->irq_tx_enable && api->irq_tx_disable && api->irq_tx_ready && api->fifo_fill;
	}
#endif
#ifdef CONFIG_UART_ASYNC_API
	if (mode == Mode::Async)
	{
		return api->tx;
	}
#endif
	return mode == Mode::Polling && api->poll_out;
}

namespace breeze::serial::detail
{
LOG_MODULE_REGISTER(breeze_serial_tx);

namespace
{
K_KERNEL_STACK_DEFINE(txStack, CONFIG_SERIAL_STACK_SIZE);
k_work_q txQueue{};

int InitTx() { return InitWorker(txQueue, txStack, K_KERNEL_STACK_SIZEOF(txStack), "serial_tx"); }
SYS_INIT(InitTx, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
} // namespace

TxWork::TxWork(const device& uart, Queue& queue, Mode mode, Callbacks& callbacks, etl::span<std::uint8_t> block)
    : Uart(&uart),
      Pending(&queue),
      Method(mode),
      Hooks(&callbacks),
      Block(block)
{
	static_assert(std::is_standard_layout_v<TxWork>);
	if (mode != Mode::Polling)
	{
		callbacks.Tx = {this, OnAsync, OnIrq};
	}
	k_work_init_delayable(&Work, [](k_work* work) {
		CONTAINER_OF(k_work_delayable_from_work(work), TxWork, Work)->Run();
	});
}

void TxWork::Start()
{
	__ASSERT_NO_MSG(!k_is_in_isr());
	if (!device_is_ready(Uart) || !CanTransmit(Uart, Method))
	{
		LOG_ERR("%s: TX unavailable", Uart->name);
		return;
	}
	Enabled = true;
}

void TxWork::Send(etl::span<const std::uint8_t> bytes)
{
	if (bytes.empty() || !Enabled)
	{
		return;
	}
	// 单生产者预检后，消费者只会增加可用空间。
	if (bytes.size() > Pending->available())
	{
		LOG_WRN_RATELIMIT("%s: TX queue full, dropped %zu bytes", Uart->name, bytes.size());
		return;
	}
	for (auto byte : bytes)
	{
		Pending->push(byte);
	}
	Submit();
}

void TxWork::Fail(int error)
{
	if (Enabled.exchange(false))
	{
		LOG_ERR("%s: TX stopped (%d)", Uart->name, error);
	}
}

void TxWork::Submit(k_timeout_t delay)
{
	if (const int rc = k_work_schedule_for_queue(&txQueue, &Work, delay); rc < 0)
	{
		Fail(rc);
	}
}

void TxWork::Retry(int error)
{
	if (error != -EBUSY && error != -EAGAIN)
	{
		Fail(error);
		return;
	}
	const bool slow = Retries >= 3;
	if (slow)
	{
		LOG_WRN_RATELIMIT("%s: TX busy, retrying (%d)", Uart->name, error);
	}
	else
	{
		++Retries;
	}
	const auto delay = K_MSEC(slow ? 100 : 1);
	RetryAfter = sys_timepoint_calc(delay);
	Active = false;
	Submit(delay);
}

void TxWork::Run()
{
	if (!Enabled || Active)
	{
		return;
	}
	if (Method == Mode::Polling)
	{
		std::uint8_t byte;
		for (unsigned i = 0; i < 32 && Pending->pop(byte); ++i)
		{
			uart_poll_out(Uart, byte);
		}
		if (!Pending->empty())
		{
			Submit();
		}
		return;
	}

	// 已排队的工作项可能先于重试期限执行。
	if (Retries && !sys_timepoint_expired(RetryAfter))
	{
		Submit(sys_timepoint_timeout(RetryAfter));
		return;
	}
	if (const int rc = Hooks->Register(Uart, Method))
	{
		Retry(rc);
		return;
	}

	// Active 为 true 时只有驱动回调能推进 Offset。中止后仅重发未发送的后缀。
	if (Offset == Length)
	{
		Offset = Length = 0;
		while (Length < Block.size() && Pending->pop(Block[Length]))
		{
			++Length;
		}
		if (!Length)
		{
			return;
		}
	}
	Active = true;
	if (Method == Mode::Interrupt)
	{
		uart_irq_tx_enable(Uart);
		return;
	}
	const int rc = uart_tx(Uart, Block.data() + Offset, Length - Offset, SYS_FOREVER_US);
	if (rc)
	{
		Retry(rc);
	}
}

void TxWork::OnAsync(const device*, uart_event* event, void* data)
{
	auto& self = *static_cast<TxWork*>(data);
	const auto& tx = event->data.tx;
	if (!self.Active || tx.buf != self.Block.data() + self.Offset)
	{
		return;
	}
	if (tx.len > self.Length - self.Offset || (event->type == UART_TX_DONE && tx.len != self.Length - self.Offset))
	{
		self.Fail(-EIO);
		return;
	}
	self.Offset += tx.len;
	if (self.Offset < self.Length)
	{
		self.Retry(-EAGAIN);
		return;
	}
	self.Retries = 0;
	self.Active = false;
	self.Submit();
}

void TxWork::OnIrq(const device* uart, void* data)
{
	auto& self = *static_cast<TxWork*>(data);
	if (!self.Active)
	{
		return;
	}
	const int ready = uart_irq_tx_ready(uart);
	if (!ready)
	{
		return;
	}
	const int remaining = static_cast<int>(self.Length - self.Offset);
	const int count = ready < 0 ? ready : uart_fifo_fill(uart, self.Block.data() + self.Offset, remaining);
	if (count <= 0 || count > remaining)
	{
		uart_irq_tx_disable(uart);
		self.Retry(count == 0 ? -EAGAIN : count);
		return;
	}
	self.Offset += count;
	if (self.Offset == self.Length)
	{
		uart_irq_tx_disable(uart);
		self.Retries = 0;
		self.Active = false;
		self.Submit();
	}
}
} // namespace breeze::serial::detail
