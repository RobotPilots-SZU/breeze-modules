// SPDX-License-Identifier: Apache-2.0
#pragma once

// 0：双向收发，1：裁判系统解析。
#define SERIAL_TEST_REFEREE 0
// 仅双向测试，0：Interrupt，1：Async DMA。
#define SERIAL_TEST_ASYNC 1
// 0：共享接收和共享发送，1：独立接收，2：独立发送，3：全部收发共用。
#define SERIAL_TEST_WORKERS 0

#include <cstdint>
#include <etl/span.h>
#include <ramen.hpp>

using Bytes = etl::span<const std::uint8_t>;

#if SERIAL_TEST_REFEREE
// 比对 UART9 的每一段输出，可选地同步转发给下游。
bool Loopback(Bytes data, ramen::Pushable<Bytes>* sink = nullptr);
#else
void InitRaw();
inline constexpr unsigned RawSize = 12;
struct LinkWatch
{
	std::uint8_t tx[RawSize];
	std::uint8_t rx[RawSize];
	unsigned rxLength;
	unsigned failures;
	bool passed;
};
#endif

struct alignas(32) SerialWatch
{
	unsigned round;
#if SERIAL_TEST_REFEREE
	unsigned remain;
	unsigned hp;
	unsigned power;
	unsigned heat;
	float x;
	float y;
	float angle;
	unsigned cooling;
	unsigned attack;
	unsigned ammo;
	unsigned gold;
#else
	LinkWatch from8;
	LinkWatch from9;
#endif
	unsigned txBytes;
	unsigned rxBytes;
	bool passed;
};

extern volatile SerialWatch serialWatch;
bool RunTest(unsigned round);
