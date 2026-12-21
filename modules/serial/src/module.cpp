/**
 * @file module.cpp
 * @brief 检查工作队列并启动接收或双向串口。
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-20
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#include <breeze/serial/module.hpp>

namespace breeze::serial::detail
{
void StartModule(Callbacks& callbacks, const Config& config, Receiver& receiver)
{
	if (QueueReady(receiver.Queue()) && callbacks.Start(config).Rx)
	{
		receiver.Start();
	}
}

void StartModule(Callbacks& callbacks, const Config& config, Receiver& receiver, TxWork& transmitter)
{
	if (!QueueReady(receiver.Queue()) || !QueueReady(*transmitter.Worker))
	{
		return;
	}
	const auto ready = callbacks.Start(config);
	if (ready.Tx)
	{
		transmitter.Enabled = true;
	}
	if (ready.Rx)
	{
		receiver.Start();
	}
}
} // namespace breeze::serial::detail
