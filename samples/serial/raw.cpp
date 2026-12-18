// SPDX-License-Identifier: Apache-2.0
#include "loopback.hpp"

#if !SERIAL_TEST_REFEREE
#include <random>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

namespace
{
std::uint8_t received[RawSize];

// Loopback 在持锁期间转发接收片段，返回后本轮数据不再更新。
ramen::Pushable<Bytes> capture{[](const Bytes& bytes) {
	for (const auto byte : bytes)
	{
		const auto index = serialWatch.rxLength;
		if (index < RawSize)
		{
			received[index] = byte;
		}
		serialWatch.rxLength = index + 1;
	}
}};
} // namespace

bool RunTest(unsigned)
{
	static std::minstd_rand random{k_cycle_get_32()};
	std::uint8_t data[RawSize];
	serialWatch.rxLength = 0;
	for (unsigned i = 0; i < RawSize; ++i)
	{
		data[i] = static_cast<std::uint8_t>(random());
		serialWatch.tx[i] = data[i];
		received[i] = 0;
	}

	const bool passed = Loopback(data, &capture);
	for (unsigned i = 0; i < RawSize; ++i)
	{
		serialWatch.rx[i] = received[i];
	}
	char txHex[2 * RawSize + 1];
	char rxHex[2 * RawSize + 1];
	bin2hex(data, RawSize, txHex, sizeof(txHex));
	const unsigned length = serialWatch.rxLength;
	bin2hex(received, length < RawSize ? length : RawSize, rxHex, sizeof(rxHex));
	printk("TX: %s\nRX: %s\n", txHex, rxHex);
	return passed;
}
#endif
