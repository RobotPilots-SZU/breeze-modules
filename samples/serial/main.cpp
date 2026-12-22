// SPDX-License-Identifier: Apache-2.0
#include "loopback.hpp"
#include <breeze/serial/module.hpp>
#include <zephyr/cache.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

volatile SerialWatch serialWatch{};

#if SERIAL_TEST_REFEREE
namespace
{

breeze::serial::Worker<> refereeRx{"referee_rx"}, refereeTx{"referee_tx"};
const auto* const tx = DEVICE_DT_GET(DT_NODELABEL(uart8));
breeze::serial::Module<{.Dir = breeze::serial::Direction::Tx, .TxMode = breeze::serial::Mode::Interrupt}> transmitter{
    *tx, refereeTx
};
constexpr breeze::serial::Config rxConfig{
    .Dir = breeze::serial::Direction::Rx,
    .RxMode = breeze::serial::Mode::Interrupt
};
breeze::serial::Module<rxConfig> serial{*DEVICE_DT_GET(DT_NODELABEL(uart9)), refereeRx};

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

	transmitter.InSend(data);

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
	printk("TX=%u RX=%u\n", unsigned(data.size()), unsigned(length));
	return ok;
}

#endif

int main()
{
	if (!device_is_ready(DEVICE_DT_GET(DT_NODELABEL(uart8))) || !device_is_ready(DEVICE_DT_GET(DT_NODELABEL(uart9))))
	{
		printk("UART8 or UART9 not ready\n");
		return 1;
	}
#if SERIAL_TEST_REFEREE
	serial.OutReceive >> onReceive;
	refereeRx.Start();
	refereeTx.Start();
	serial.Start();
	transmitter.Start();
#else
	InitRaw();
#endif

	for (unsigned round = 1;; ++round)
	{
		const auto next = k_uptime_get() + 1000;
		const bool passed = RunTest(round);
		serialWatch.passed = passed;
		serialWatch.round = round;
		// SWD 直接读取 RAM，需将 M7 数据缓存中的观测值写回。
		sys_cache_data_flush_range(const_cast<SerialWatch*>(&serialWatch), sizeof(serialWatch));
		printk("round=%u TX=%u RX=%u %s\n", round, serialWatch.txBytes, serialWatch.rxBytes, passed ? "PASS" : "FAIL");
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
}
