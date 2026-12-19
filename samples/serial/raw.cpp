// SPDX-License-Identifier: Apache-2.0
#include "loopback.hpp"

#if !SERIAL_TEST_REFEREE
#include <breeze/serial/module.hpp>
#include <cstring>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

namespace
{
using namespace breeze::serial;
constexpr Mode mode = SERIAL_TEST_ASYNC ? Mode::Async : Mode::Interrupt;
constexpr Config config{.Dir = Direction::TxRx, .RxMode = mode, .TxMode = mode};
// MC02 的 DMA 收发缓冲区必须位于非缓存区。
__nocache Module<config> uart8{*DEVICE_DT_GET(DT_NODELABEL(uart8))};
__nocache Module<config> uart9{*DEVICE_DT_GET(DT_NODELABEL(uart9))};

K_MUTEX_DEFINE(lock);
struct Capture
{
	std::uint8_t data[RawSize]{};
	unsigned length{};

	void Append(Bytes bytes)
	{
		k_mutex_lock(&lock, K_FOREVER);
		for (auto byte : bytes)
		{
			if (length < RawSize)
			{
				data[length] = byte;
			}
			++length;
		}
		k_mutex_unlock(&lock);
	}
};

Capture rx8, rx9;
ramen::Pushable<Bytes> on8{[](const Bytes& bytes) { rx8.Append(bytes); }};
ramen::Pushable<Bytes> on9{[](const Bytes& bytes) { rx9.Append(bytes); }};

bool Check(const char* path, Bytes tx, const Capture& rx, volatile LinkWatch& watch)
{
	const bool ok = rx.length == RawSize && std::memcmp(tx.data(), rx.data, RawSize) == 0;
	for (unsigned i = 0; i < RawSize; ++i)
	{
		watch.tx[i] = tx[i];
		watch.rx[i] = rx.data[i];
	}
	watch.rxLength = rx.length;
	watch.passed = ok;
	watch.failures = watch.failures + !ok;
	char sent[2 * RawSize + 1], received[2 * RawSize + 1];
	bin2hex(tx.data(), RawSize, sent, sizeof(sent));
	bin2hex(rx.data, MIN(rx.length, RawSize), received, sizeof(received));
	printk("%s TX=%s RX=%s (%u B) %s failures=%u\n", path, sent, received, rx.length, ok ? "PASS" : "FAIL",
	       watch.failures);
	return ok;
}
} // namespace

void InitRaw()
{
	printk("UART8 <-> UART9: %s\n", SERIAL_TEST_ASYNC ? "Async DMA" : "Interrupt");
	uart8.OutReceive >> on8;
	uart9.OutReceive >> on9;
	uart8.Start();
	uart9.Start();
}

bool RunTest(unsigned round)
{
	// 首字节标识发送端，其余字节随轮次变化，避免自环或上一轮数据误判。
	std::uint8_t tx8[RawSize]{8}, tx9[RawSize]{9};
	for (unsigned i = 1; i < RawSize; ++i)
	{
		tx8[i] = static_cast<std::uint8_t>(round + i);
		tx9[i] = static_cast<std::uint8_t>(~tx8[i]);
	}
	k_mutex_lock(&lock, K_FOREVER);
	rx8 = rx9 = {};
	k_mutex_unlock(&lock);
	uart8.InSend(tx8);
	uart9.InSend(tx9);
	k_sleep(K_MSEC(50));

	k_mutex_lock(&lock, K_FOREVER);
	const auto received8 = rx8;
	const auto received9 = rx9;
	k_mutex_unlock(&lock);
	const bool forward = Check("8 -> 9", tx8, received9, serialWatch.from8);
	const bool reverse = Check("9 -> 8", tx9, received8, serialWatch.from9);
	serialWatch.txBytes = serialWatch.txBytes + 2 * RawSize;
	serialWatch.rxBytes = serialWatch.rxBytes + received8.length + received9.length;
	return forward && reverse;
}
#endif
