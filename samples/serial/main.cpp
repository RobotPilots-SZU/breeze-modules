// SPDX-License-Identifier: Apache-2.0
#include "loopback.hpp"
#include <breeze/serial/module.hpp>
#include <zephyr/cache.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

volatile SerialWatch serialWatch{};

namespace
{

const auto* const tx = DEVICE_DT_GET(DT_NODELABEL(uart8));
K_THREAD_STACK_DEFINE(rxStack, 4096);
k_work_q workQueue{};
std::uint8_t ring[256]{};
breeze::serial::Module serial{
    *DEVICE_DT_GET(DT_NODELABEL(uart9)),
    workQueue,
    {.Queue = ring},
    {.Mode = breeze::serial::ReceiveMode::Interrupt, .DeliverySize = 8}
};

// 一次发送可能触发多次回调，按连续字节流校验。
K_MUTEX_DEFINE(lock);
Bytes expected{};
std::size_t count = 0;
bool match = true;
ramen::Pushable<Bytes>* downstream = nullptr;

ramen::Pushable<Bytes> onReceive{[](const Bytes& bytes) {
	k_mutex_lock(&lock, K_FOREVER);
	for (const auto byte : bytes)
	{
		if (count >= expected.size() || byte != expected[count])
		{
			match = false;
		}
		++count;
	}
	if (downstream)
	{
		(*downstream)(bytes);
	}
	k_mutex_unlock(&lock);
}};

} // namespace

bool Loopback(Bytes data, ramen::Pushable<Bytes>* sink)
{
	k_mutex_lock(&lock, K_FOREVER);
	expected = data;
	count = 0;
	match = true;
	downstream = sink;
	k_mutex_unlock(&lock);

	for (const auto byte : data)
	{
		uart_poll_out(tx, byte);
	}

	// 115200 8N1 下最长的 26 字节帧约需 2.26 ms，留 50 ms 给收尾和工作队列。
	k_sleep(K_MSEC(50));

	k_mutex_lock(&lock, K_FOREVER);
	const bool ok = match && count == data.size();
	const auto length = count;
	expected = {};
	downstream = nullptr;
	k_mutex_unlock(&lock);
	serialWatch.txBytes = serialWatch.txBytes + data.size();
	serialWatch.rxBytes = serialWatch.rxBytes + length;
	printk(
	    "TX=%u RX=%u dropped=%u error=%d\n", unsigned(data.size()), unsigned(length), serial.DroppedBytes(),
	    serial.Error()
	);
	return ok && !serial.DroppedBytes() && !serial.Error();
}

int main()
{
	if (!device_is_ready(tx))
	{
		printk("UART8 not ready\n");
		return 1;
	}
	k_work_queue_init(&workQueue);
	k_work_queue_start(&workQueue, rxStack, K_THREAD_STACK_SIZEOF(rxStack), 5, nullptr);
	serial.OutReceive >> onReceive;
	if (const int err = serial.Start(); err != 0)
	{
		printk("UART9 start failed: %d\n", err);
		return 1;
	}

	for (unsigned round = 1;; ++round)
	{
		const auto next = k_uptime_get() + 1000;
		const bool passed = RunTest(round);
		serialWatch.passed = passed;
		serialWatch.round = round;
		// SWD 直接读取 RAM，需将 M7 数据缓存中的观测值写回。
		sys_cache_data_flush_range(const_cast<SerialWatch*>(&serialWatch), sizeof(serialWatch));
		printk(
		    "round=%u TX=%u RX=%u UART8 -> UART9: %s\n", round, serialWatch.txBytes, serialWatch.rxBytes,
		    passed ? "PASS" : "FAIL"
		);
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
}
