// SPDX-License-Identifier: Apache-2.0
#include <breeze/serial/module.hpp>
#include <cerrno>
#include <zephyr/device.h>

namespace
{
using namespace breeze::serial;

constexpr Config config{
    .Dir = Direction::TxRx,
    .RxMode = Mode::Interrupt,
    .TxMode = Mode::Interrupt,
    .RxQueueSize = 2048,
    .TxQueueSize = 2048,
};

const device* const usb = DEVICE_DT_GET(DT_NODELABEL(usb_echo));
Worker<> worker{"usb_echo"};
Module<config> port{*usb, {.Rx = worker, .Tx = worker}};
} // namespace

int main()
{
	if (!device_is_ready(usb))
	{
		return -ENODEV;
	}

	// 每批接收数据直接复制到发送队列，保留所有字节，不追加换行。
	port.OutReceive >> port.InSend;
	worker.Start();
	port.Start();
	return 0;
}
