// Copyright (c) 2026 RobotPilots-SZU
// SPDX-License-Identifier: Apache-2.0
#include <breeze/serial/detail/callbacks.hpp>
#include <cerrno>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

// DEVICE_API_GET 在断言开启时引用全局链接符号，需在全局命名空间展开。
static breeze::serial::detail::Callbacks::Ready Capabilities(const device* uart, const breeze::serial::Config& config)
{
	using breeze::serial::Mode;
	const auto* api = DEVICE_API_GET(uart, uart);
	bool rx = config.RxMode == Mode::Polling && api->poll_in;
	bool tx = config.TxMode == Mode::Polling && api->poll_out;
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	if (config.RxMode == Mode::Interrupt)
	{
		rx = api->irq_callback_set && api->irq_rx_enable && api->irq_rx_disable && api->irq_rx_ready && api->fifo_read;
	}
	if (config.TxMode == Mode::Interrupt)
	{
		tx = api->irq_callback_set && api->irq_tx_enable && api->irq_tx_disable && api->irq_tx_ready && api->fifo_fill;
	}
#endif
#ifdef CONFIG_UART_ASYNC_API
	if (config.RxMode == Mode::Async)
	{
		rx = api->callback_set && api->rx_enable && api->rx_disable && (!config.DoubleBuffer || api->rx_buf_rsp);
	}
	if (config.TxMode == Mode::Async)
	{
		tx = api->callback_set && api->tx;
	}
#endif
	return {rx, tx};
}

namespace breeze::serial::detail
{
LOG_MODULE_REGISTER(breeze_serial_start);

Callbacks::Ready Callbacks::Start(const Config& config)
{
	__ASSERT_NO_MSG(!k_is_in_isr());
	if (!device_is_ready(&Uart))
	{
		LOG_ERR("%s: device not ready", Uart.name);
		return {};
	}

	const auto supported = Capabilities(&Uart, config);
	Ready ready{config.Dir != Direction::Tx, config.Dir != Direction::Rx};
	if (ready.Rx && !supported.Rx)
	{
		LOG_ERR("%s: RX unavailable", Uart.name);
		ready.Rx = false;
		Rx = {};
	}
	if (ready.Tx && !supported.Tx)
	{
		LOG_ERR("%s: TX unavailable", Uart.name);
		ready.Tx = false;
		Tx = {};
	}

	// 只有通过能力检查的非轮询方向需要回调。双向共用时模式相同。
	if (!Rx.Context && !Tx.Context)
	{
		return ready;
	}
	const auto mode = Rx.Context ? config.RxMode : config.TxMode;
	for (unsigned attempt = 1; ; ++attempt)
	{
		const int rc = mode == Mode::Async ? uart_callback_set(&Uart, OnAsync, this)
		                                   : uart_irq_callback_user_data_set(&Uart, OnIrq, this);
		if (!rc)
		{
			return ready;
		}
		if (attempt == 3 || (rc != -EBUSY && rc != -EAGAIN))
		{
			LOG_ERR("%s: register callback failed (%d)", Uart.name, rc);
			return {ready.Rx && !Rx.Context, ready.Tx && !Tx.Context};
		}
		k_sleep(K_MSEC(10));
	}
}
} // namespace breeze::serial::detail
