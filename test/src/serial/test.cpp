/*
 * Copyright (c) 2026 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 */
#include "fake_uart.h"
#include <breeze/serial/module.hpp>

#ifdef CONFIG_BREEZE_MODULE_REFEREE
#include <breeze/referee/module.h>
#include <robotpilots/algorithm/crc.hpp>
#endif

#include <algorithm>
#include <array>
#include <cerrno>
#include <limits>
#include <numeric>
#include <type_traits>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

namespace
{

using breeze::serial::Config;
using breeze::serial::Executor;
using breeze::serial::Module;
using breeze::serial::ReceiveMode;
using breeze::serial::RxBuffers;
using breeze::serial::RxStorage;
static_assert(std::is_same_v<RxBuffers<>, RxBuffers<512, 2>>);
static_assert(std::is_same_v<RxStorage<>, RxStorage<1024, 2, 512>>);
static_assert(std::is_constructible_v<Module, Executor&, const device&, RxBuffers<>&, RxStorage<>&>);

K_THREAD_STACK_DEFINE(sharedStack, 4096);
K_THREAD_STACK_DEFINE(isolatedStack, 4096);
K_THREAD_STACK_DEFINE(responseStack, 2048);
k_thread responseThread{};
constexpr std::uint32_t RETRY_INTERVAL_MS = 5;
constexpr std::array<std::size_t, 3> BUFFER_SIZES{256, 64, 2048};
constexpr std::array<std::size_t, 3> QUEUE_DEPTHS{8, 3, 2};
constexpr std::array<std::size_t, 3> DELIVERY_SIZES{8, 5, 31};

struct Entry
{
	std::array<std::uint8_t, 8> Bytes{};
	std::size_t Length = 0;
	std::uint32_t ByteSum = 0;
	k_tid_t Thread = nullptr;
	bool InIsr = false;
	std::size_t PeerCount = 0;
};

struct Recorder
{
	k_spinlock Lock{};
	k_sem Changed{};
	k_sem Blocked{};
	k_sem Release{};
	std::array<Entry, 128> Entries{};
	std::array<std::uint8_t, 4096> Stream{};
	std::size_t ByteCount = 0;
	std::size_t Count = 0;
	bool BlockNext = false;
	Recorder* Peer = nullptr;

	ramen::Pushable<etl::span<const std::uint8_t>> Receive{[this](const auto& bytes) {
		Entry entry{
		    .Length = bytes.size(),
		    .ByteSum = std::accumulate(bytes.begin(), bytes.end(), std::uint32_t{0}),
		    .Thread = k_current_get(),
		    .InIsr = k_is_in_isr(),
		    .PeerCount = Peer == nullptr ? 0 : Peer->Size()
		};
		std::copy_n(bytes.begin(), std::min(bytes.size(), entry.Bytes.size()), entry.Bytes.begin());
		bool block = false;
		K_SPINLOCK(&Lock)
		{
			zassert_true(Count < Entries.size());
			zassert_true(ByteCount + bytes.size() <= Stream.size());
			std::copy(bytes.begin(), bytes.end(), Stream.begin() + ByteCount);
			ByteCount += bytes.size();
			Entries[Count++] = entry;
			block = BlockNext;
			BlockNext = false;
		}
		k_sem_give(&Changed);
		if (block)
		{
			k_sem_give(&Blocked);
			k_sem_take(&Release, K_FOREVER);
			zassert_equal(std::accumulate(bytes.begin(), bytes.end(), std::uint32_t{0}), entry.ByteSum);
		}
	}};

	Recorder()
	{
		k_sem_init(&Changed, 0, std::numeric_limits<unsigned int>::max());
		k_sem_init(&Blocked, 0, 1);
		k_sem_init(&Release, 0, 1);
	}

	void Reset()
	{
		K_SPINLOCK(&Lock)
		{
			Count = 0;
			ByteCount = 0;
		}
		k_sem_reset(&Changed);
	}

	void Wait(std::size_t count)
	{
		for (;;)
		{
			if (Size() >= count)
			{
				return;
			}
			zassert_ok(k_sem_take(&Changed, K_SECONDS(1)), "missing serial output");
		}
	}

	std::size_t Bytes()
	{
		std::size_t count = 0;
		K_SPINLOCK(&Lock) { count = ByteCount; }
		return count;
	}

	void WaitBytes(std::size_t count)
	{
		while (Bytes() < count)
		{
			zassert_ok(k_sem_take(&Changed, K_SECONDS(1)), "missing serial bytes");
		}
	}

	void ExpectBytes(etl::span<const std::uint8_t> expected)
	{
		WaitBytes(expected.size());
		K_SPINLOCK(&Lock)
		{
			zassert_equal(ByteCount, expected.size());
			zassert_mem_equal(Stream.data(), expected.data(), expected.size());
		}
	}

	Entry At(std::size_t index)
	{
		Entry entry{};
		K_SPINLOCK(&Lock) { entry = Entries[index]; }
		return entry;
	}

	std::size_t Size()
	{
		std::size_t count = 0;
		K_SPINLOCK(&Lock) { count = Count; }
		return count;
	}

	void Block()
	{
		k_sem_reset(&Blocked);
		k_sem_reset(&Release);
		K_SPINLOCK(&Lock) { BlockNext = true; }
	}
};

struct Harness
{
	RxBuffers<BUFFER_SIZES[0]> FirstDma{};
	RxBuffers<BUFFER_SIZES[1]> SecondDma{};
	RxBuffers<BUFFER_SIZES[2]> ThirdDma{};
	RxStorage<BUFFER_SIZES[0], QUEUE_DEPTHS[0], DELIVERY_SIZES[0]> FirstRx{};
	RxStorage<1024, QUEUE_DEPTHS[1], DELIVERY_SIZES[1]> SecondRx{};
	RxStorage<BUFFER_SIZES[2], QUEUE_DEPTHS[2], DELIVERY_SIZES[2]> ThirdRx{};
	Executor Shared{{.Stack = sharedStack, .StackSize = K_THREAD_STACK_SIZEOF(sharedStack)}};
	Executor Isolated{{.Stack = isolatedStack, .StackSize = K_THREAD_STACK_SIZEOF(isolatedStack)}};
	Module First{Shared, *SerialTestDevice(0), FirstDma, FirstRx, {.RxRetryIntervalMs = RETRY_INTERVAL_MS}};
	Module Second{
	    Shared,
	    *SerialTestDevice(1),
	    SecondDma,
	    SecondRx,
	    {.RxRetryIntervalMs = RETRY_INTERVAL_MS, .OverflowPolicy = breeze::serial::RxOverflowPolicy::DropOldest}
	};
	Module Third{
	    Isolated,
	    *SerialTestDevice(2),
	    ThirdDma,
	    ThirdRx,
	    {.RxRetryIntervalMs = RETRY_INTERVAL_MS, .OverflowPolicy = breeze::serial::RxOverflowPolicy::DropNewest}
	};
	std::array<Recorder, 3> Recorders{};
	RxBuffers<64, 1> IrqBuffers{}, CyclicBuffers{}, SingleBuffers{};
	RxBuffers<32, 1> PollBuffers{};
	RxBuffers<64, 3> PoolBuffers{};
	RxStorage<64, 8, 16> IrqStorage{}, CyclicStorage{}, SingleStorage{}, PoolStorage{};
	RxStorage<32, 8, 16> PollStorage{};
	Module Irq{
	    Shared,
	    *SerialTestDevice(3),
	    IrqBuffers,
	    IrqStorage,
	    {.Mode = ReceiveMode::Interrupt, .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	Module Poll{
	    Shared,
	    *SerialTestDevice(4),
	    PollBuffers,
	    PollStorage,
	    {.Mode = ReceiveMode::Polling, .PollIntervalMs = 1, .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	Module Cyclic{Shared, *SerialTestDevice(5), CyclicBuffers, CyclicStorage, {.RxRetryIntervalMs = RETRY_INTERVAL_MS}};
	Module Single{Shared, *SerialTestDevice(6), SingleBuffers, SingleStorage, {.RxRetryIntervalMs = RETRY_INTERVAL_MS}};
	Module Pool{Shared, *SerialTestDevice(7), PoolBuffers, PoolStorage, {.RxRetryIntervalMs = RETRY_INTERVAL_MS}};
	Recorder Extra{};

#ifdef CONFIG_BREEZE_MODULE_REFEREE
	breeze::referee::Module Referee{};
	ramen::Pushable<etl::span<const std::uint8_t>> Forward{[this](const auto& bytes) {
		Referee.InReferee(bytes);
		Recorders[0].Receive(bytes);
	}};
#endif

	Harness()
	{
#ifdef CONFIG_BREEZE_MODULE_REFEREE
		First.Out.Receive >> Forward;
#else
		First.Out.Receive >> Recorders[0].Receive;
#endif
		Second.Out.Receive >> Recorders[1].Receive;
		Third.Out.Receive >> Recorders[2].Receive;
		Irq.Out.Receive >> Extra.Receive;
		Poll.Out.Receive >> Extra.Receive;
		Cyclic.Out.Receive >> Extra.Receive;
		Single.Out.Receive >> Extra.Receive;
		Pool.Out.Receive >> Extra.Receive;
		Recorders[1].Peer = &Recorders[0];
		Shared.Start();
		Isolated.Start();
		First.Start();
		Second.Start();
		Third.Start();
		Irq.Start();
		Poll.Start();
		Cyclic.Start();
		Single.Start();
		Pool.Start();
	}
};

Harness* harness = nullptr;

void* Setup()
{
	static Harness state;
	harness = &state;
	return harness;
}

void Before(void*)
{
	SerialTestResetSupplied(SerialTestDevice(0));
	for (std::size_t i = 5; i < 8; ++i)
	{
		SerialTestResetSupplied(SerialTestDevice(i));
		SerialTestResetEnabled(SerialTestDevice(i));
	}
	harness->Extra.Reset();
	for (auto& recorder : harness->Recorders)
	{
		recorder.Reset();
	}
}

ZTEST(serial, receives_offsets_and_reuses_released_buffers)
{
	auto& output = harness->Recorders[0];
	const std::array<std::uint8_t, 2> first{10, 11};
	const std::array<std::uint8_t, 1> second{12};
	SerialTestFeed(SerialTestDevice(0), first.data(), first.size(), 3);
	SerialTestFeed(SerialTestDevice(0), second.data(), second.size(), 5);
	SerialTestRotate(SerialTestDevice(0));
	SerialTestFeed(SerialTestDevice(0), first.data(), first.size(), 8);
	SerialTestRotate(SerialTestDevice(0));
	SerialTestFeed(SerialTestDevice(0), second.data(), second.size(), 1);
	const std::array<std::uint8_t, 6> expected{10, 11, 12, 10, 11, 12};
	output.ExpectBytes(expected);
}

ZTEST(serial, outputs_use_assigned_executors)
{
	const std::uint8_t byte = 42;
	for (std::size_t i = 0; i < 3; ++i)
	{
		SerialTestFeed(SerialTestDevice(i), &byte, 1, 0);
		harness->Recorders[i].Wait(1);
		zassert_false(harness->Recorders[i].At(0).InIsr);
		zassert_not_equal(harness->Recorders[i].At(0).Thread, k_current_get());
	}
	zassert_equal(harness->Recorders[0].At(0).Thread, harness->Recorders[1].At(0).Thread);
	zassert_not_equal(harness->Recorders[0].At(0).Thread, harness->Recorders[2].At(0).Thread);
}

ZTEST(serial, overflow_keeps_queued_bytes_and_shares_executor)
{
	auto& output = harness->Recorders[0];
	output.Block();
	const std::uint8_t first = 0;
	SerialTestFeed(SerialTestDevice(0), &first, 1, 0);
	zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
	for (std::size_t i = 1; i <= QUEUE_DEPTHS[0] + 1; ++i)
	{
		const auto byte = static_cast<std::uint8_t>(i);
		SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	}
	SerialTestFeed(SerialTestDevice(1), &first, 1, 0);
	k_sem_give(&output.Release);
	harness->Recorders[1].Wait(1);
	zassert_true(harness->Recorders[1].At(0).PeerCount <= 8, "one UART monopolized the executor");
	std::array<std::uint8_t, QUEUE_DEPTHS[0] + 1> expected{};
	std::iota(expected.begin(), expected.end(), std::uint8_t{0});
	output.ExpectBytes(expected);
}

ZTEST(serial, overflow_policies_drop_whole_receive_blocks)
{
	for (std::size_t port = 0; port < 3; ++port)
	{
		auto& output = harness->Recorders[port];
		const auto* dev = SerialTestDevice(port);
		const auto depth = QUEUE_DEPTHS[port];
		output.Block();
		const std::uint8_t first = 0;
		SerialTestFeed(dev, &first, 1, 0);
		zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
		for (std::size_t i = 1; i <= depth; ++i)
		{
			const std::array<std::uint8_t, 2> block{static_cast<std::uint8_t>(i), static_cast<std::uint8_t>(i + 0xA0)};
			SerialTestFeed(dev, block.data(), block.size(), 0);
		}
		const std::array<std::uint8_t, 3> incoming{0xD0, 0xD1, 0xD2};
		SerialTestFeed(dev, incoming.data(), incoming.size(), 0);
		k_sem_give(&output.Release);
		std::array<std::uint8_t, 2 * QUEUE_DEPTHS[0] + 4> expected{};
		std::size_t length = 1;
		for (std::size_t i = port == 1 ? 2 : 1; i <= depth; ++i)
		{
			expected[length++] = static_cast<std::uint8_t>(i);
			expected[length++] = static_cast<std::uint8_t>(i + 0xA0);
		}
		if (port == 1)
		{
			std::copy(incoming.begin(), incoming.end(), expected.begin() + length);
			length += incoming.size();
		}
		output.ExpectBytes({expected.data(), length});
		zassert_equal(output.At(0).Length, 1);
		zassert_equal(output.At(1).Length, 2);
	}
}

ZTEST(serial, per_uart_delivery_limit_splits_full_dma_blocks)
{
	static std::array<std::uint8_t, BUFFER_SIZES[2]> payload{};
	for (std::size_t port = 0; port < BUFFER_SIZES.size(); ++port)
	{
		const auto size = BUFFER_SIZES[port];
		const auto* dev = SerialTestDevice(port);
		zassert_equal(SerialTestBufferSize(dev), size);
		std::iota(payload.begin(), payload.begin() + size, std::uint8_t{0});
		SerialTestFeed(dev, payload.data(), size, 0);
		harness->Recorders[port].ExpectBytes({payload.data(), size});
		for (std::size_t i = 0; i < harness->Recorders[port].Size(); ++i)
		{
			zassert_true(harness->Recorders[port].At(i).Length <= DELIVERY_SIZES[port]);
		}
		SerialTestRotate(dev);
	}
}

ZTEST(serial, drop_oldest_preserves_active_block_tail)
{
	auto& output = harness->Recorders[1];
	const auto* dev = SerialTestDevice(1);
	std::array<std::uint8_t, 11> active{};
	std::iota(active.begin(), active.end(), std::uint8_t{10});
	output.Block();
	SerialTestFeed(dev, active.data(), active.size(), 0);
	zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
	for (std::size_t i = 0; i <= QUEUE_DEPTHS[1]; ++i)
	{
		const auto value = static_cast<std::uint8_t>(100 + i);
		SerialTestFeed(dev, &value, 1, 0);
	}
	k_sem_give(&output.Release);
	std::array<std::uint8_t, 11 + QUEUE_DEPTHS[1]> expected{};
	std::copy(active.begin(), active.end(), expected.begin());
	std::iota(expected.begin() + active.size(), expected.end(), std::uint8_t{101});
	output.ExpectBytes(expected);
}

ZTEST(serial, block_queue_wraps_without_merging_notifications)
{
	auto& output = harness->Recorders[1];
	const auto* dev = SerialTestDevice(1);
	std::array<std::uint8_t, 2 * QUEUE_DEPTHS[1]> expected{};
	std::iota(expected.begin(), expected.end(), std::uint8_t{10});
	for (std::size_t i = 0; i < expected.size(); ++i)
	{
		SerialTestFeed(dev, expected.data() + i, 1, 0);
		output.WaitBytes(i + 1);
	}
	output.ExpectBytes(expected);
	zassert_equal(output.Size(), expected.size());
}

ZTEST(serial, recovers_after_repeated_enable_failures)
{
	auto& output = harness->Recorders[0];
	const auto before = SerialTestEnableCount(SerialTestDevice(0));
	SerialTestFaults faults{};
	faults.EnableError = -EIO;
	faults.EnableFailures = 2;
	SerialTestSetFaults(SerialTestDevice(0), faults);
	SerialTestStop(SerialTestDevice(0), UART_ERROR_PARITY);
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(0)));
	zassert_equal(SerialTestEnableCount(SerialTestDevice(0)) - before, 3);
	const std::uint8_t byte = 12;
	SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	output.Wait(1);
	zassert_equal(output.At(0).Bytes[0], byte);
}

ZTEST(serial, recovery_waits_for_async_disable_notification)
{
	const auto* dev = SerialTestDevice(0);
	const auto before = SerialTestEnableCount(dev);
	SerialTestFaults faults{};
	faults.DeferDisable = true;
	SerialTestSetFaults(dev, faults);
	SerialTestStop(dev, UART_ERROR_PARITY);
	zassert_ok(SerialTestWaitDisable(dev));
	const std::uint8_t byte = 21;
	SerialTestFeed(SerialTestDevice(1), &byte, 1, 0);
	harness->Recorders[1].Wait(1);
	zassert_equal(SerialTestEnableCount(dev), before);
	SerialTestDisable(dev);
	zassert_ok(SerialTestWaitSupplied(dev));
	SerialTestFeed(dev, &byte, 1, 0);
	harness->Recorders[0].Wait(1);
	zassert_equal(harness->Recorders[0].At(0).Bytes[0], byte);
}

ZTEST(serial, recovery_retries_failed_disable)
{
	const auto* dev = SerialTestDevice(0);
	const auto before = SerialTestDisableCount(dev);
	SerialTestFaults faults{};
	faults.DisableError = -EIO;
	faults.DisableFailures = 2;
	SerialTestSetFaults(dev, faults);
	const auto start = k_uptime_ticks();
	SerialTestStop(dev, UART_ERROR_PARITY);
	zassert_ok(SerialTestWaitSupplied(dev));
	zassert_equal(SerialTestDisableCount(dev) - before, 3);
	zassert_true(k_uptime_ticks() - start >= static_cast<std::int64_t>(2 * k_ms_to_ticks_ceil64(RETRY_INTERVAL_MS)));
	const std::uint8_t byte = 22;
	SerialTestFeed(dev, &byte, 1, 0);
	harness->Recorders[0].Wait(1);
	zassert_equal(harness->Recorders[0].At(0).Bytes[0], byte);
}

ZTEST(serial, unexpected_disable_is_recovered)
{
	auto& output = harness->Recorders[0];
	SerialTestDisable(SerialTestDevice(0));
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(0)));
	const std::uint8_t byte = 13;
	SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	output.Wait(1);
	zassert_equal(output.At(0).Bytes[0], byte);
}

ZTEST(serial, buffer_submission_failure_is_recovered)
{
	auto& output = harness->Recorders[0];
	SerialTestFaults faults{};
	faults.BufferError = -EIO;
	SerialTestSetFaults(SerialTestDevice(0), faults);
	SerialTestRotate(SerialTestDevice(0));
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(0)));
	const std::uint8_t byte = 14;
	SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	output.Wait(1);
	zassert_equal(output.At(0).Bytes[0], byte);
}

ZTEST(serial, repeated_buffer_failures_respect_retry_interval)
{
	constexpr unsigned int FAILURES = 3;
	auto& output = harness->Recorders[0];
	const auto before = SerialTestEnableCount(SerialTestDevice(0));
	SerialTestFaults faults{};
	faults.BufferError = -EIO;
	faults.BufferFailures = FAILURES;
	SerialTestSetFaults(SerialTestDevice(0), faults);
	const auto start = k_uptime_ticks();
	SerialTestRotate(SerialTestDevice(0));
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(0)));
	const auto minimumTicks = static_cast<std::int64_t>(FAILURES * k_ms_to_ticks_ceil64(RETRY_INTERVAL_MS));
	zassert_true(k_uptime_ticks() - start >= minimumTicks);
	zassert_equal(SerialTestEnableCount(SerialTestDevice(0)) - before, FAILURES);
	const std::uint8_t byte = 16;
	SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	output.Wait(1);
	zassert_equal(output.At(0).Bytes[0], byte);
}

ZTEST(serial, disabled_pending_offer_finishes_before_restart)
{
	auto& output = harness->Recorders[0];
	const auto before = SerialTestEnableCount(SerialTestDevice(0));
	SerialTestFaults faults{};
	faults.BufferAction = SerialTestHoldDisabledBeforeAccept;
	SerialTestSetFaults(SerialTestDevice(0), faults);
	k_thread_create(
	    &responseThread, responseStack, K_THREAD_STACK_SIZEOF(responseStack),
	    [](void*, void*, void*) { SerialTestRotate(SerialTestDevice(0)); }, nullptr, nullptr, nullptr, 0, 0, K_NO_WAIT
	);
	zassert_ok(SerialTestWaitResponse(SerialTestDevice(0)));
	const std::uint8_t byte = 17;
	SerialTestFeed(SerialTestDevice(1), &byte, 1, 0);
	harness->Recorders[1].Wait(1);
	const auto during = SerialTestEnableCount(SerialTestDevice(0));
	const auto pendingOutputs = output.Size();
	SerialTestReleaseResponse(SerialTestDevice(0));
	zassert_ok(k_thread_join(&responseThread, K_SECONDS(1)));
	zassert_equal(during, before);
	zassert_equal(pendingOutputs, 0);
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(0)));
	SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	output.Wait(1);
	zassert_equal(output.At(0).Bytes[0], byte);
}

ZTEST(serial, released_buffer_stays_free_when_response_returns)
{
	auto& output = harness->Recorders[0];
	SerialTestFaults faults{};
	faults.BufferAction = SerialTestDisableAfterAccept;
	SerialTestSetFaults(SerialTestDevice(0), faults);
	SerialTestRotate(SerialTestDevice(0));
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(0)));
	const std::uint8_t byte = 18;
	SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	output.Wait(1);
	zassert_equal(output.At(0).Bytes[0], byte);
}

ZTEST(serial, irq_fifo_receives_isr_and_usb_style_callbacks)
{
	std::array<std::uint8_t, 200> bytes{};
	std::iota(bytes.begin(), bytes.end(), std::uint8_t{1});
	SerialTestFifoFeed(SerialTestDevice(3), bytes.data(), bytes.size(), true);
	harness->Extra.ExpectBytes(bytes);
	zassert_false(harness->Extra.At(0).InIsr);
	const std::uint8_t marker = 10;
	SerialTestFeed(SerialTestDevice(0), &marker, 1, 0);
	harness->Recorders[0].Wait(1);
	zassert_equal(harness->Extra.At(0).Thread, harness->Recorders[0].At(0).Thread);
	harness->Extra.Reset();
	SerialTestFifoFeed(SerialTestDevice(3), bytes.data(), bytes.size(), false);
	harness->Extra.ExpectBytes(bytes);
}

ZTEST(serial, irq_fifo_read_failure_is_recovered)
{
	SerialTestFaults faults{};
	faults.FifoError = -EIO;
	SerialTestSetFaults(SerialTestDevice(3), faults);
	const std::array<std::uint8_t, 3> bytes{31, 32, 33};
	SerialTestFifoFeed(SerialTestDevice(3), bytes.data(), bytes.size(), true);
	harness->Extra.ExpectBytes(bytes);
}

ZTEST(serial, polling_receives_and_recovers_read_errors)
{
	SerialTestFaults faults{};
	faults.PollError = -EIO;
	SerialTestSetFaults(SerialTestDevice(4), faults);
	std::array<std::uint8_t, 70> bytes{};
	std::iota(bytes.begin(), bytes.end(), std::uint8_t{40});
	SerialTestFifoFeed(SerialTestDevice(4), bytes.data(), bytes.size(), false);
	harness->Extra.ExpectBytes(bytes);
	for (std::size_t i = 0; i < harness->Extra.Size(); ++i)
	{
		zassert_true(harness->Extra.At(i).Length <= 16);
	}
}

ZTEST(serial, cyclic_single_buffer_offsets_preserve_order_and_recover)
{
	const auto* dev = SerialTestDevice(5);
	const std::array<std::uint8_t, 6> bytes{61, 62, 63, 64, 65, 66};
	SerialTestFeed(dev, bytes.data(), 2, 60);
	SerialTestFeed(dev, bytes.data() + 2, 2, 62);
	SerialTestFeed(dev, bytes.data() + 4, 2, 0);
	harness->Extra.ExpectBytes(bytes);
	const auto before = SerialTestEnableCount(dev);
	SerialTestStop(dev, UART_ERROR_OVERRUN);
	zassert_ok(SerialTestWaitEnabled(dev));
	zassert_equal(SerialTestEnableCount(dev), before + 1);
	const std::uint8_t tail = 67;
	SerialTestFeed(dev, &tail, 1, 2);
	harness->Extra.WaitBytes(bytes.size() + 1);
}

ZTEST(serial, single_normal_buffer_restarts_after_full_buffer)
{
	const auto* dev = SerialTestDevice(6);
	const auto before = SerialTestEnableCount(dev);
	const std::uint8_t first = 71;
	SerialTestFeed(dev, &first, 1, 0);
	harness->Extra.Wait(1);
	SerialTestRotate(dev);
	zassert_ok(SerialTestWaitEnabled(dev));
	zassert_equal(SerialTestEnableCount(dev), before + 1);
	const std::uint8_t second = 72;
	SerialTestFeed(dev, &second, 1, 0);
	const std::array<std::uint8_t, 2> expected{first, second};
	harness->Extra.ExpectBytes(expected);
}

ZTEST(serial, buffer_pool_receives_across_rotations)
{
	const auto* dev = SerialTestDevice(7);
	const std::array<std::uint8_t, 6> bytes{81, 82, 83, 84, 85, 86};
	for (std::size_t i = 0; i < bytes.size(); ++i)
	{
		SerialTestFeed(dev, bytes.data() + i, 1, i);
		SerialTestRotate(dev);
	}
	harness->Extra.ExpectBytes(bytes);
}

#ifdef CONFIG_BREEZE_MODULE_REFEREE
ZTEST(serial, split_uart_chunks_reach_the_referee_parser)
{
	constexpr std::size_t FRAME_SIZE = 20;
	constexpr std::uint8_t SOF = 0xA5;
	constexpr std::uint8_t PAYLOAD_SIZE = 11;
	constexpr std::uint8_t TYPE_AND_STAGE = 0x41;
	constexpr std::uint8_t REMAINING_SECONDS = 123;
	std::array<std::uint8_t, FRAME_SIZE> frame{SOF, PAYLOAD_SIZE, 0, 1, 0, 1, 0, TYPE_AND_STAGE, REMAINING_SECONDS};
	frame[4] = robotpilots::algorithm::Crc8Calculate({frame.data(), 4});
	const auto crc = robotpilots::algorithm::Crc16Calculate({frame.data(), FRAME_SIZE - 2});
	frame[FRAME_SIZE - 2] = static_cast<std::uint8_t>(crc);
	frame[FRAME_SIZE - 1] = static_cast<std::uint8_t>(crc >> 8U);
	constexpr std::array<std::size_t, 4> CHUNK_LENGTHS{4, 6, 5, 5};
	std::size_t offset = 0;
	for (const auto length : CHUNK_LENGTHS)
	{
		SerialTestFeed(SerialTestDevice(0), frame.data() + offset, length, offset);
		offset += length;
	}
	harness->Recorders[0].WaitBytes(FRAME_SIZE);
	breeze::models::messages::GameState state{};
	harness->Referee.Out.GameState(state);
	zassert_equal(state.Mode, breeze::models::GameMode::UC);
	zassert_equal(state.Stage, breeze::models::GameStage::InMatch);
	zassert_equal(state.Remain.Value, REMAINING_SECONDS);
}
#endif

ZTEST_SUITE(serial, nullptr, Setup, Before, nullptr, nullptr);

} // namespace
