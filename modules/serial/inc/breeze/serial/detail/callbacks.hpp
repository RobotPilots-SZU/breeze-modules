/**
 * @file callbacks.hpp
 * @brief 将同一 UART 的驱动回调分发给收发两端。
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-19
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <breeze/serial/config.hpp>
#include <zephyr/drivers/uart.h>

namespace breeze::serial::detail
{
// 每个 UART 只有一组回调。构造时绑定两端，仅在 Start 中注册。
struct Callbacks
{
	struct Endpoint
	{
		void* Context{};
		uart_callback_t Async{};
		uart_irq_callback_user_data_t Irq{};
	};

	struct Ready
	{
		bool Rx;
		bool Tx;
	};

	const device& Uart;
	Endpoint Rx{}, Tx{};

	Ready Start(const Config& config);

	static void OnAsync(const device* uart, uart_event* event, void* data)
	{
		auto& self = *static_cast<Callbacks*>(data);
		auto& target = event->type == UART_TX_DONE || event->type == UART_TX_ABORTED ? self.Tx : self.Rx;
		if (target.Async)
		{
			target.Async(uart, event, target.Context);
		}
	}

	static void OnIrq(const device* uart, void* data)
	{
		auto& self = *static_cast<Callbacks*>(data);
		uart_irq_update(uart);
		if (self.Rx.Irq)
		{
			self.Rx.Irq(uart, self.Rx.Context);
		}
		if (self.Tx.Irq)
		{
			self.Tx.Irq(uart, self.Tx.Context);
		}
	}
};
} // namespace breeze::serial::detail
