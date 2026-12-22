/**
 * @file transmitter.cpp
 * @brief 按发送模式调度数据、处理完成通知和重试。
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-19
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#include <breeze/serial/module.hpp>
#include <type_traits>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>

namespace breeze::serial::detail
{
LOG_MODULE_REGISTER(breeze_serial_tx);

TxWork::TxWork(
    const device& uart,
    Queue& queue,
    Mode mode,
    Callbacks& callbacks,
    etl::span<std::uint8_t> block,
    k_work_q& worker
)
    : Uart(&uart),
      Pending(&queue),
      Worker(&worker),
      Method(mode),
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

void TxWork::Send(etl::span<const std::uint8_t> bytes)
{
	if (bytes.empty() || !Enabled)
	{
		return;
	}
	// 仅一个生产者入队。预检通过后，消费者出队只会增加可用空间。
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
	if (const int rc = k_work_schedule_for_queue(Worker, &Work, delay); rc < 0)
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
	// 前一块全部发完后才能复用 Block。中止后从 Offset 续发。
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

Input MakeInput(TxWork& transmitter)
{
	return Input{[&transmitter](const auto& bytes) { transmitter.Send(bytes); }};
}

// 纯发送的启动入口留在本编译单元，避免引入接收实现。
void StartModule(Callbacks& callbacks, const Config& config, TxWork& transmitter)
{
	if (QueueReady(*transmitter.Worker) && callbacks.Start(config).Tx)
	{
		transmitter.Enabled = true;
	}
}
} // namespace breeze::serial::detail
