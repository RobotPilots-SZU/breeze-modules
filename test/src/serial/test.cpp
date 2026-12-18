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
using breeze::serial::Module;
using breeze::serial::ReceiveMode;
using breeze::serial::Storage;
static_assert(Config{}.DeliverySize == 512);
static_assert(std::is_constructible_v<Module, const device&, k_work_q&, Storage>);

// NOLINTBEGIN(bugprone-branch-clone): Zephyr stack alignment expands to MAX(x, x) on this board.
K_THREAD_STACK_DEFINE(sharedStack, 4096);
K_THREAD_STACK_DEFINE(isolatedStack, 4096);
K_THREAD_STACK_DEFINE(responseStack, 2048);
// NOLINTEND(bugprone-branch-clone)
k_thread responseThread{};
constexpr std::uint32_t RETRY_INTERVAL_MS = 5;
constexpr std::array<std::size_t, 3> BUFFER_SIZES{256, 64, 2048};
constexpr std::array<std::size_t, 3> RING_SIZES{256, 64, 2048};
constexpr std::array<std::size_t, 3> DELIVERY_SIZES{8, 5, 31};

struct Entry
{
	std::array<std::uint8_t, 8> Bytes{};
	std::size_t Length = 0;
	std::uint32_t ByteSum = 0;
	k_tid_t Thread = nullptr;
	bool InIsr = false;
	std::size_t PeerBytes = 0;
	const std::uint8_t* Data = nullptr;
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
		    .PeerBytes = Peer == nullptr ? 0 : Peer->Bytes(),
		    .Data = bytes.data()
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
	std::uint8_t FirstInput[2][BUFFER_SIZES[0]]{}, SecondInput[2][BUFFER_SIZES[1]]{}, ThirdInput[2][BUFFER_SIZES[2]]{};

	std::uint8_t FirstQueue[RING_SIZES[0]]{}, SecondQueue[RING_SIZES[1]]{}, ThirdQueue[RING_SIZES[2]]{};

	k_work_q Shared{};
	k_work_q Isolated{};
	Module First{
	    *SerialTestDevice(0),
	    Shared,
	    {FirstInput[0], FirstInput[1], FirstQueue},
	    {.DeliverySize = DELIVERY_SIZES[0], .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	Module Second{
	    *SerialTestDevice(1),
	    Shared,
	    {SecondInput[0], SecondInput[1], SecondQueue},
	    {.DeliverySize = DELIVERY_SIZES[1], .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	Module Third{
	    *SerialTestDevice(2),
	    Isolated,
	    {ThirdInput[0], ThirdInput[1], ThirdQueue},
	    {.DeliverySize = DELIVERY_SIZES[2], .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	std::array<Recorder, 3> Recorders{};
	std::uint8_t CyclicInput[64]{}, SingleInput[64]{}, DualInput[2][64]{};

	std::uint8_t IrqQueue[64 * 8]{}, CyclicQueue[64 * 8]{}, SingleQueue[64 * 8]{}, PollQueue[32 * 8]{},
	    DualQueue[64 * 8]{};

	Module Irq{
	    *SerialTestDevice(3),
	    Shared,
	    {.Queue = IrqQueue},
	    {.Mode = ReceiveMode::Interrupt, .DeliverySize = 16, .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	Module Poll{
	    *SerialTestDevice(4),
	    Shared,
	    {.Queue = PollQueue},
	    {.Mode = ReceiveMode::Polling, .DeliverySize = 16, .PollIntervalMs = 1, .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	Module Cyclic{
	    *SerialTestDevice(5),
	    Shared,
	    {CyclicInput, {}, CyclicQueue},
	    {.DeliverySize = 16, .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	Module Single{
	    *SerialTestDevice(6),
	    Shared,
	    {SingleInput, {}, SingleQueue},
	    {.DeliverySize = 16, .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	Module Dual{
	    *SerialTestDevice(7),
	    Shared,
	    {DualInput[0], DualInput[1], DualQueue},
	    {.DeliverySize = 16, .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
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
		First.OutReceive >> Forward;
#else
		First.OutReceive >> Recorders[0].Receive;
#endif
		Second.OutReceive >> Recorders[1].Receive;
		Third.OutReceive >> Recorders[2].Receive;
		Irq.OutReceive >> Extra.Receive;
		Poll.OutReceive >> Extra.Receive;
		Cyclic.OutReceive >> Extra.Receive;
		Single.OutReceive >> Extra.Receive;
		Dual.OutReceive >> Extra.Receive;
		Recorders[1].Peer = &Recorders[0];
		k_work_queue_init(&Shared);
		k_work_queue_start(&Shared, sharedStack, K_THREAD_STACK_SIZEOF(sharedStack), 5, nullptr);
		k_work_queue_init(&Isolated);
		k_work_queue_start(&Isolated, isolatedStack, K_THREAD_STACK_SIZEOF(isolatedStack), 5, nullptr);
		zassert_ok(First.Start());
		zassert_ok(Second.Start());
		zassert_ok(Third.Start());
		zassert_ok(Irq.Start());
		zassert_ok(Poll.Start());
		zassert_ok(Cyclic.Start());
		zassert_ok(Single.Start());
		zassert_ok(Dual.Start());
	}
};

Harness* harness = nullptr;

void* Setup()
{
	static Harness state;
	harness = &state;
	zassert_equal(state.First.DroppedBytes(), 0U);
	zassert_equal(state.Second.DroppedBytes(), 0U);
	zassert_equal(state.Third.DroppedBytes(), 0U);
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
	const auto droppedBefore = harness->First.DroppedBytes();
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
	zassert_equal(harness->First.DroppedBytes(), droppedBefore);
}

ZTEST(serial, empty_ready_does_not_emit_data)
{
	const auto before = harness->First.DroppedBytes();
	const std::uint8_t byte = 1;
	SerialTestFeed(SerialTestDevice(0), &byte, 0, 0);
	k_sleep(K_MSEC(1));
	zassert_equal(harness->Recorders[0].Bytes(), 0);
	zassert_equal(harness->First.DroppedBytes(), before);
}

ZTEST(serial, delivers_during_start_and_recovers_an_early_disable)
{
	static std::uint8_t input[2][16]{}, queue[32]{};

	static Module receiver{*SerialTestDevice(8), harness->Shared, {input[0], input[1], queue}, {.DeliverySize = 16}};
	receiver.OutReceive >> harness->Extra.Receive;
	SerialTestFaults faults{};
	faults.OnEnable = [](const device* dev) {
		SerialTestSetFaults(dev, {});
		const std::uint8_t byte = 42;
		SerialTestFeed(dev, &byte, 1, 0);
		harness->Extra.Wait(1);
		SerialTestDisable(dev);
		SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
		harness->Recorders[0].Wait(1);
	};
	SerialTestSetFaults(SerialTestDevice(8), faults);
	zassert_ok(receiver.Start());
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(8)));
	zassert_equal(SerialTestEnableCount(SerialTestDevice(8)), 2);
	const std::array<std::uint8_t, 1> expected{42};
	harness->Extra.ExpectBytes(expected);
}

ZTEST(serial, callbacks_borrow_the_application_ring)
{
	auto& output = harness->Recorders[0];
	const std::array<std::uint8_t, 3> bytes{1, 2, 3};
	bool borrowed = false;
	SerialTestFeed(SerialTestDevice(0), bytes.data(), bytes.size(), 0);
	output.ExpectBytes(bytes);
	borrowed = output.At(0).Data >= harness->FirstQueue &&
	           output.At(0).Data + output.At(0).Length <= harness->FirstQueue + RING_SIZES[0];
	zassert_true(borrowed);
}

ZTEST(serial, outputs_use_assigned_work_queues)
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

ZTEST(serial, overflow_drops_and_counts_the_whole_batch)
{
	static std::array<std::uint8_t, 2048> payload{};
	std::iota(payload.begin(), payload.end(), std::uint8_t{0});
	const std::array<const Module*, 3> receivers{&harness->First, &harness->Second, &harness->Third};
	for (std::size_t port = 0; port < receivers.size(); ++port)
	{
		auto& output = harness->Recorders[port];
		const auto before = receivers[port]->DroppedBytes();
		const auto* dev = SerialTestDevice(port);
		output.Block();
		SerialTestFeed(dev, payload.data(), 1, 0);
		zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
		SerialTestFeed(dev, payload.data() + 1, RING_SIZES[port] - 1, 0);
		const std::array<std::uint8_t, 3> incoming{9, 8, 7};
		SerialTestFeed(dev, incoming.data(), incoming.size(), 0);
		k_sem_give(&output.Release);
		output.ExpectBytes({payload.data(), RING_SIZES[port]});

		zassert_equal(receivers[port]->DroppedBytes() - before, incoming.size());
	}
}

ZTEST(serial, work_byte_budget_yields_to_another_uart)
{
	auto& output = harness->Recorders[0];
	std::array<std::uint8_t, 8 * DELIVERY_SIZES[0]> payload{};
	std::iota(payload.begin(), payload.end(), std::uint8_t{64});
	output.Block();
	SerialTestFeed(SerialTestDevice(0), payload.data(), payload.size(), 0);
	zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
	const std::uint8_t marker = 42;
	SerialTestFeed(SerialTestDevice(1), &marker, 1, 0);
	k_sem_give(&output.Release);
	harness->Recorders[1].Wait(1);
	output.ExpectBytes(payload);
	zassert_equal(harness->Recorders[1].At(0).PeerBytes, DELIVERY_SIZES[0]);
}

ZTEST(serial, overflow_does_not_block_later_accepted_batches)
{
	auto& output = harness->Recorders[0];
	const auto* dev = SerialTestDevice(0);
	const auto before = harness->First.DroppedBytes();
	std::array<std::uint8_t, RING_SIZES[0]> bytes{};
	std::iota(bytes.begin(), bytes.end(), std::uint8_t{0});
	output.Block();
	SerialTestFeed(dev, bytes.data(), 1, 0);
	zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
	SerialTestFeed(dev, bytes.data() + 1, bytes.size() - 1, 0);
	const std::array<std::uint8_t, 3> rejected{9, 8, 7};
	SerialTestFeed(dev, rejected.data(), rejected.size(), 0);
	output.Block();
	k_sem_give(&output.Release);
	zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
	const std::uint8_t later = 42;
	SerialTestFeed(dev, &later, 1, 0);
	k_sem_give(&output.Release);
	output.WaitBytes(bytes.size() + 1);

	zassert_equal(harness->First.DroppedBytes() - before, 3U);
	zassert_equal(output.Stream[bytes.size()], later);
}

ZTEST(serial, dropped_bytes_accumulate_independently_for_each_port)
{
	const std::array<const Module*, 2> receivers{&harness->First, &harness->Second};
	for (std::size_t port = 0; port < receivers.size(); ++port)
	{
		auto& output = harness->Recorders[port];
		const auto* dev = SerialTestDevice(port);
		const auto before = receivers[port]->DroppedBytes();
		const auto peerBefore = receivers[1 - port]->DroppedBytes();
		std::array<std::uint8_t, RING_SIZES[0]> queued{};
		output.Block();
		SerialTestFeed(dev, queued.data(), 1, 0);
		zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
		SerialTestFeed(dev, queued.data(), RING_SIZES[port] - 1, 0);
		const std::array<std::uint8_t, 3> incoming{3, 4, 5};
		SerialTestFeed(dev, incoming.data(), incoming.size(), 0);
		const auto first = receivers[port]->DroppedBytes();
		const std::array<std::uint8_t, 4> next{6, 7, 8, 9};
		SerialTestFeed(dev, next.data(), next.size(), 0);
		const auto second = receivers[port]->DroppedBytes();
		k_sem_give(&output.Release);
		output.WaitBytes(RING_SIZES[port]);
		zassert_equal(first - before, 3U);
		zassert_equal(second - before, 7U);

		zassert_equal(receivers[1 - port]->DroppedBytes(), peerBefore);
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

ZTEST(serial, overflow_preserves_the_active_claim)
{
	constexpr std::uint8_t FIRST_ACTIVE_BYTE = 10;
	auto& output = harness->Recorders[1];
	const auto* dev = SerialTestDevice(1);
	std::array<std::uint8_t, RING_SIZES[1]> active{};
	std::iota(active.begin(), active.end(), FIRST_ACTIVE_BYTE);
	output.Block();
	SerialTestFeed(dev, active.data(), active.size(), 0);
	zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
	const std::uint8_t rejected = 99;
	SerialTestFeed(dev, &rejected, 1, 0);
	k_sem_give(&output.Release);
	output.ExpectBytes(active);
}

ZTEST(serial, ring_wraps_without_corrupting_the_stream)
{
	constexpr std::size_t STREAM_SIZE = 200, FEED_SIZE = 20;
	constexpr std::uint8_t FIRST_BYTE = 10;
	auto& output = harness->Recorders[1];
	std::array<std::uint8_t, STREAM_SIZE> expected{};
	std::iota(expected.begin(), expected.end(), FIRST_BYTE);
	for (std::size_t offset = 0; offset < expected.size(); offset += FEED_SIZE)
	{
		SerialTestFeed(SerialTestDevice(1), expected.data() + offset, FEED_SIZE, 0);
		output.WaitBytes(offset + FEED_SIZE);
	}
	output.ExpectBytes(expected);
	for (std::size_t i = 0; i < output.Size(); ++i)
	{
		zassert_true(output.At(i).Length <= DELIVERY_SIZES[1]);
	}
}

ZTEST(serial, recovers_after_repeated_enable_failures)
{
	auto& output = harness->Recorders[0];
	const auto* dev = SerialTestDevice(0);
	std::size_t received = 0;
	for (const int error : {-EINVAL, -EFAULT, -EAGAIN, -EBUSY})
	{
		SerialTestResetSupplied(dev);
		const auto before = SerialTestEnableCount(dev);
		SerialTestFaults faults{};
		faults.EnableError = error;
		faults.EnableFailures = 2;
		SerialTestSetFaults(dev, faults);
		SerialTestStop(dev, UART_ERROR_PARITY);
		zassert_ok(SerialTestWaitSupplied(dev));
		zassert_equal(SerialTestEnableCount(dev) - before, 3);
		const std::uint8_t byte = 12;
		SerialTestFeed(dev, &byte, 1, 0);
		output.WaitBytes(++received);
	}
}

ZTEST(serial, request_during_busy_response_survives)
{
	const auto* dev = SerialTestDevice(0);
	SerialTestFaults faults{};
	faults.BufferAction = SerialTestRequestBeforeBusy;
	SerialTestSetFaults(dev, faults);
	SerialTestRotate(dev);
	zassert_ok(SerialTestWaitSupplied(dev));
}

ZTEST(serial, continuous_receive_across_buffer_rotations)
{
	const auto* dev = SerialTestDevice(0);
	const auto dropped = harness->First.DroppedBytes();
	const auto enables = SerialTestEnableCount(dev);
	std::array<std::uint8_t, 128> bytes{};
	for (unsigned int round = 0; round < 64; ++round)
	{
		std::iota(bytes.begin(), bytes.end(), round);
		for (std::size_t offset = 0; offset < bytes.size(); offset += 16)
		{
			SerialTestFeed(dev, bytes.data() + offset, 16, 0);
			SerialTestRotate(dev);
		}
		harness->Recorders[0].ExpectBytes(bytes);
		harness->Recorders[0].Reset();
	}
	zassert_equal(harness->First.DroppedBytes(), dropped);
	zassert_equal(SerialTestEnableCount(dev), enables);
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

ZTEST(serial, late_buffer_response_waits_for_disable)
{
	auto& output = harness->Recorders[0];
	SerialTestFaults faults{};
	faults.BufferAction = SerialTestDisableBeforeReject;
	SerialTestSetFaults(SerialTestDevice(0), faults);
	SerialTestRotate(SerialTestDevice(0));
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(0)));
	const std::uint8_t byte = 14;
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
	constexpr std::size_t FIFO_PAYLOAD_SIZE = 200;
	std::array<std::uint8_t, FIFO_PAYLOAD_SIZE> bytes{};
	std::iota(bytes.begin(), bytes.end(), std::uint8_t{1});
	SerialTestFifoFeed(SerialTestDevice(3), bytes.data(), bytes.size(), true);
	harness->Extra.ExpectBytes(bytes);
	zassert_false(harness->Extra.At(0).InIsr);
	const std::uint8_t marker = 10;
	SerialTestFeed(SerialTestDevice(0), &marker, 1, 0);
	harness->Recorders[0].Wait(1);
	zassert_equal(harness->Extra.At(0).Thread, harness->Recorders[0].At(0).Thread);
	harness->Extra.Reset();
	constexpr std::size_t EXACT_BLOCKS = 128;
	SerialTestFifoFeed(SerialTestDevice(3), bytes.data(), EXACT_BLOCKS, false);
	harness->Extra.ExpectBytes({bytes.data(), EXACT_BLOCKS});
}

ZTEST(serial, irq_edge_triggered_ready_drains_the_entire_fifo)
{
	constexpr std::size_t FIFO_PAYLOAD_SIZE = 200;
	const auto* dev = SerialTestDevice(3);
	SerialTestFaults faults{};
	faults.EdgeTriggeredReady = true;
	SerialTestSetFaults(dev, faults);
	std::array<std::uint8_t, FIFO_PAYLOAD_SIZE> bytes{};
	std::iota(bytes.begin(), bytes.end(), std::uint8_t{1});
	SerialTestFifoFeed(dev, bytes.data(), bytes.size(), true);
	SerialTestSetFaults(dev, {});
	harness->Extra.ExpectBytes(bytes);
}

ZTEST(serial, released_buffer_satisfies_a_pending_request)
{
	const auto* dev = SerialTestDevice(0);
	SerialTestFaults faults{};
	faults.RequestBeforeRelease = true;
	SerialTestSetFaults(dev, faults);
	SerialTestRotate(dev);
	SerialTestSetFaults(dev, {});
	zassert_ok(SerialTestWaitSupplied(dev));
	const std::uint8_t byte = 42;
	SerialTestFeed(dev, &byte, 1, 0);
	const std::array<std::uint8_t, 1> expected{byte};
	harness->Recorders[0].ExpectBytes(expected);
}

ZTEST(serial, full_poll_batches_do_not_wait_for_interval)
{
	const auto* dev = SerialTestDevice(11);
	static std::uint8_t queue[128]{};
	static Module receiver{
	    *dev, harness->Shared, {.Queue = queue}, {.Mode = ReceiveMode::Polling, .PollIntervalMs = 2000}
	};
	receiver.OutReceive >> harness->Extra.Receive;
	std::array<std::uint8_t, 70> bytes{};
	std::iota(bytes.begin(), bytes.end(), std::uint8_t{1});
	SerialTestFifoFeed(dev, bytes.data(), bytes.size(), false);
	zassert_ok(receiver.Start());
	harness->Extra.ExpectBytes(bytes);
}

ZTEST(serial, irq_error_disables_only_failed_port)
{
	const auto* dev = SerialTestDevice(12);
	static std::uint8_t queue[32]{};
	static Module receiver{*dev, harness->Shared, {.Queue = queue}, {.Mode = ReceiveMode::Interrupt}};
	zassert_ok(receiver.Start());
	SerialTestSetFaults(dev, {.FifoReadError = -EIO});
	const std::uint8_t byte = 1;
	SerialTestFifoFeed(dev, &byte, 1, true);
	zassert_equal(receiver.Error(), -EIO);
	zassert_false(SerialTestIrqEnabled(dev));
	zassert_true(SerialTestIrqEnabled(SerialTestDevice(3)));
}

ZTEST(serial, rejected_dma_memory_stops_without_restart)
{
	const auto* dev = SerialTestDevice(15);
	static std::uint8_t input[2][16]{}, queue[32]{};
	static Module receiver{*dev, harness->Shared, {input[0], input[1], queue}};
	zassert_ok(receiver.Start());
	SerialTestSetFaults(dev, {.BufferError = -EFAULT});
	SerialTestRotate(dev);
	k_sleep(K_MSEC(10));
	zassert_equal(receiver.Error(), -EFAULT);
	zassert_equal(SerialTestDisableCount(dev), 1);
	zassert_equal(SerialTestEnableCount(dev), 1);
}

ZTEST(serial, persistent_dma_enable_error_stops_retries)
{
	const auto* dev = SerialTestDevice(16);
	static std::uint8_t input[32]{}, queue[32]{};
	static Module receiver{*dev, harness->Shared, {input, {}, queue}, {.RxRetryIntervalMs = 5}};
	zassert_ok(receiver.Start());
	SerialTestSetFaults(dev, {.EnableError = -EINVAL, .EnableFailures = 4});
	SerialTestDisable(dev);
	k_sleep(K_MSEC(100));
	zassert_equal(receiver.Error(), -EINVAL);
	zassert_equal(SerialTestEnableCount(dev), 4);
}

ZTEST(serial, polling_retries_after_runtime_error)
{
	const auto* dev = SerialTestDevice(4);
	SerialTestFaults faults{};
	faults.PollError = -EBUSY;
	SerialTestSetFaults(dev, faults);
	const std::array<std::uint8_t, 2> bytes{1, 2};
	SerialTestFifoFeed(dev, bytes.data(), bytes.size(), false);
	harness->Extra.ExpectBytes(bytes);
}

ZTEST(serial, polling_reads_and_splits_available_bytes)
{
	constexpr std::size_t POLL_PAYLOAD_SIZE = 70;
	std::array<std::uint8_t, POLL_PAYLOAD_SIZE> bytes{};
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
	constexpr std::size_t DMA_SIZE = 64, CHUNK_SIZE = 2;
	const auto* dev = SerialTestDevice(5);
	const std::array<std::uint8_t, 6> bytes{61, 62, 63, 64, 65, 66};
	SerialTestFeed(dev, bytes.data(), CHUNK_SIZE, DMA_SIZE - 2 * CHUNK_SIZE);
	SerialTestFeed(dev, bytes.data() + CHUNK_SIZE, CHUNK_SIZE, DMA_SIZE - CHUNK_SIZE);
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

ZTEST(serial, double_buffer_receives_across_rotations)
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

ZTEST(serial, startup_returns_errors_releases_buffers_and_does_not_retry)
{
	constexpr std::size_t RETRY_UART = 9;
	static std::uint8_t input[2][32]{}, queue[128]{};

	const auto* dev = SerialTestDevice(RETRY_UART);
	static Module receiver{
	    *SerialTestDevice(RETRY_UART),
	    harness->Shared,
	    {input[0], input[1], queue},
	    {.DeliverySize = 16, .RxRetryIntervalMs = RETRY_INTERVAL_MS}
	};
	receiver.OutReceive >> harness->Extra.Receive;
	SerialTestFaults faults{};
	faults.CallbackError = -ENOTSUP;
	SerialTestSetFaults(dev, faults);
	zassert_equal(receiver.Start(), -ENOTSUP);
	zassert_false(SerialTestCallbackRegistered(dev));
	zassert_equal(SerialTestEnableCount(dev), 0);
	faults = {};
	faults.EnableError = -EFAULT;
	faults.EnableFailures = 1;
	SerialTestSetFaults(dev, faults);
	zassert_equal(receiver.Start(), -EFAULT);
	zassert_true(SerialTestCallbackRegistered(dev));

	k_sleep(K_MSEC(4 * RETRY_INTERVAL_MS));
	zassert_equal(SerialTestEnableCount(dev), 1);
	SerialTestSetFaults(dev, {});
	zassert_ok(receiver.Start());
	zassert_true(SerialTestCallbackRegistered(dev));
	const std::uint8_t byte = 9;
	SerialTestFeed(dev, &byte, 1, 0);
	harness->Extra.ExpectBytes({&byte, 1});
}

ZTEST(serial, unsupported_receive_modes_return_the_driver_error)
{
	constexpr std::size_t UNSUPPORTED_UART = 14;
	static std::uint8_t asyncInput[32]{}, asyncRing[64]{}, irqRing[64]{};

	static Module async{*SerialTestDevice(UNSUPPORTED_UART), harness->Shared, {asyncInput, {}, asyncRing}};
	static Module irq{
	    *SerialTestDevice(UNSUPPORTED_UART), harness->Shared, {.Queue = irqRing}, {.Mode = ReceiveMode::Interrupt}
	};
	zassert_equal(async.Start(), -ENOSYS);
	zassert_equal(irq.Start(), -ENOSYS);
	zassert_false(SerialTestCallbackRegistered(SerialTestDevice(UNSUPPORTED_UART)));
	zassert_false(SerialTestIrqEnabled(SerialTestDevice(UNSUPPORTED_UART)));
}

ZTEST(serial, rejects_invalid_storage_and_unstarted_queue)
{
	k_work_q idle{};
	std::uint8_t input[32]{}, queue[32]{};
	const auto& uart = *SerialTestDevice(10);
	Module unstarted{uart, idle, {input, {}, queue}};
	zassert_equal(unstarted.Start(), -EINVAL);
	std::uint8_t small[16]{};
	for (auto storage :
	     {Storage{{}, {}, queue}, Storage{input, small, queue}, Storage{input, input, queue}, Storage{input, {}, small},
	      Storage{input, {}, input}})
	{
		Module invalid{uart, harness->Shared, storage};
		zassert_equal(invalid.Start(), -EINVAL);
	}
}

ZTEST(serial, unready_device_is_a_start_error_without_side_effects)
{
	constexpr std::size_t UNREADY_UART = 10;
	static std::uint8_t input[32]{}, queue[64]{};

	static Module receiver{*SerialTestDevice(UNREADY_UART), harness->Shared, {input, {}, queue}};
	zassert_equal(receiver.Start(), -ENODEV);
	zassert_false(SerialTestCallbackRegistered(SerialTestDevice(UNREADY_UART)));
	zassert_equal(SerialTestEnableCount(SerialTestDevice(UNREADY_UART)), 0);
}

ZTEST(serial, polling_start_preserves_prefix_and_returns_native_error)
{
	constexpr std::size_t POLL_FAULT_UART = 13;
	static std::uint8_t queue[64]{};

	const auto* dev = SerialTestDevice(POLL_FAULT_UART);
	static Module receiver{
	    *SerialTestDevice(POLL_FAULT_UART),
	    harness->Shared,
	    {.Queue = queue},
	    {.Mode = ReceiveMode::Polling, .DeliverySize = 8, .PollIntervalMs = 1}
	};
	receiver.OutReceive >> harness->Extra.Receive;
	SerialTestFaults faults{};
	faults.PollError = -ENOSYS;
	SerialTestSetFaults(dev, faults);
	zassert_equal(receiver.Start(), -ENOSYS);
	faults.PollError = -EBUSY;
	faults.PollBeforeError = 1;
	SerialTestSetFaults(dev, faults);
	const std::array<std::uint8_t, 2> first{1, 2};
	SerialTestFifoFeed(dev, first.data(), first.size(), false);
	zassert_equal(receiver.Start(), -EBUSY);

	k_sleep(K_MSEC(20));
	zassert_equal(harness->Extra.Bytes(), 1);
	SerialTestSetFaults(dev, {});
	zassert_ok(receiver.Start());
	harness->Extra.WaitBytes(2);
	const std::array<std::uint8_t, 2> expected{1, 2};
	harness->Extra.ExpectBytes(expected);
}

ZTEST(serial, stopped_tail_data_is_preserved_across_recovery)
{
	const auto* dev = SerialTestDevice(0);
	const std::array<std::uint8_t, 2> prefix{1, 2};
	SerialTestFeed(dev, prefix.data(), prefix.size(), 0);
	harness->Recorders[0].WaitBytes(2);
	SerialTestFaults faults{};
	faults.OnDisable = [](const device* uart) {
		SerialTestSetFaults(uart, {});
		const std::array<std::uint8_t, 2> tail{3, 4};
		SerialTestFeed(uart, tail.data(), tail.size(), 0);
	};
	SerialTestSetFaults(dev, faults);
	SerialTestStop(dev, UART_ERROR_OVERRUN);

	zassert_ok(SerialTestWaitSupplied(dev));
	const std::uint8_t later = 5;
	SerialTestFeed(dev, &later, 1, 0);
	const std::array<std::uint8_t, 5> expected{1, 2, 3, 4, 5};
	harness->Recorders[0].ExpectBytes(expected);
}

ZTEST(serial, repeated_disables_recover_after_a_rejected_response)
{
	const auto* dev = SerialTestDevice(0);
	SerialTestFaults faults{};
	faults.BufferAction = SerialTestDisableBeforeReject;
	SerialTestSetFaults(dev, faults);
	SerialTestRotate(dev);

	zassert_ok(SerialTestWaitSupplied(dev));
	SerialTestDisable(dev);

	zassert_ok(SerialTestWaitSupplied(dev));
}

ZTEST(serial, duplicate_requests_do_not_stop_rx)
{
	const auto* dev = SerialTestDevice(7);
	const auto responses = SerialTestResponseCount(dev);
	const auto enables = SerialTestEnableCount(dev);
	const auto disables = SerialTestDisableCount(dev);
	const auto dropped = harness->Dual.DroppedBytes();
	const std::uint8_t byte = 44;
	auto& gate = harness->Recorders[0];
	gate.Block();
	SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	zassert_ok(k_sem_take(&gate.Blocked, K_SECONDS(1)));
	for (int i = 0; i < 8; ++i)
	{
		SerialTestRequestBuffer(dev);
	}
	zassert_equal(SerialTestResponseCount(dev), responses);
	SerialTestFeed(dev, &byte, 1, 0);
	k_sem_give(&gate.Release);
	harness->Extra.ExpectBytes({&byte, 1});
	zassert_equal(harness->Dual.DroppedBytes(), dropped);
	zassert_equal(SerialTestEnableCount(dev), enables);
	zassert_equal(SerialTestDisableCount(dev), disables);
	SerialTestRotate(dev);
	zassert_ok(SerialTestWaitSupplied(dev));
}

ZTEST(serial, disabled_return_waits_for_dma_release_before_reenable)
{
	const auto* dev = SerialTestDevice(0);
	const auto enables = SerialTestEnableCount(dev);
	SerialTestFaults faults{};
	faults.DisableError = -EFAULT;
	faults.DisableFailures = 1;
	SerialTestSetFaults(dev, faults);
	const auto disables = SerialTestDisableCount(dev);
	SerialTestStop(dev, UART_ERROR_PARITY);
	k_sleep(K_MSEC(2 * RETRY_INTERVAL_MS));
	zassert_equal(SerialTestDisableCount(dev), disables + 1);
	zassert_equal(SerialTestEnableCount(dev), enables);
	// Returning EFAULT cannot reclaim buffers: the subsequent RELEASED events do.
	SerialTestDisable(dev);
	zassert_ok(SerialTestWaitSupplied(dev));
	const std::uint8_t byte = 55;
	SerialTestFeed(dev, &byte, 1, 0);
	harness->Recorders[0].ExpectBytes({&byte, 1});
}

ZTEST(serial, stopped_hardware_error_delays_reenable)
{
	const auto* dev = SerialTestDevice(0);
	const auto start = k_uptime_ticks();
	SerialTestStop(dev, UART_ERROR_OVERRUN);
	zassert_ok(SerialTestWaitSupplied(dev));
	zassert_true(k_uptime_ticks() - start >= static_cast<std::int64_t>(k_ms_to_ticks_ceil64(RETRY_INTERVAL_MS)));
}

ZTEST(serial, irq_and_polling_copy_wraps_as_whole_batches)
{
	constexpr std::size_t FEED_SIZE = 29, BATCHES = 20;
	std::array<std::uint8_t, FEED_SIZE * BATCHES> expected{};
	std::iota(expected.begin(), expected.end(), std::uint8_t{1});
	for (const auto index : {3U, 4U})
	{
		harness->Extra.Reset();
		for (std::size_t offset = 0; offset < expected.size(); offset += FEED_SIZE)
		{
			SerialTestFifoFeed(SerialTestDevice(index), expected.data() + offset, FEED_SIZE, index == 3);
			harness->Extra.WaitBytes(offset + FEED_SIZE);
		}
		harness->Extra.ExpectBytes(expected);
	}
}

// NOLINTBEGIN(bugprone-branch-clone): Zephyr stack alignment expands to MAX(x, x) on this board.
K_THREAD_STACK_DEFINE(producerStackA, 2048);
K_THREAD_STACK_DEFINE(producerStackB, 2048);
// NOLINTEND(bugprone-branch-clone)
k_thread producerA{}, producerB{};
k_sem producerGate{};
struct ProducerArgs
{
	bool InIsr;
	std::size_t Offset;
	std::uint8_t Tag;
};

void Produce(void* value, void*, void*)
{
	const auto& args = *static_cast<ProducerArgs*>(value);
	k_sem_take(&producerGate, K_FOREVER);
	for (std::uint8_t sequence = 0; sequence < 8; ++sequence)
	{
		const std::array<std::uint8_t, 8> bytes{args.Tag, sequence, args.Tag, args.Tag,
		                                        args.Tag, args.Tag, args.Tag, args.Tag};
		const auto feed = args.InIsr ? SerialTestFeed : SerialTestFeedThread;
		feed(SerialTestDevice(0), bytes.data(), bytes.size(), args.Offset);
		k_yield();
	}
}

ZTEST(serial, serializes_thread_and_isr_producers_without_byte_interleaving)
{
	k_sem_init(&producerGate, 0, 2);
	ProducerArgs first{true, 0, 1}, second{false, 64, 2};
	const auto before = harness->First.DroppedBytes();
	k_thread_create(
	    &producerA, producerStackA, K_THREAD_STACK_SIZEOF(producerStackA), Produce, &first, nullptr, nullptr, 1, 0,
	    K_NO_WAIT
	);
	k_thread_create(
	    &producerB, producerStackB, K_THREAD_STACK_SIZEOF(producerStackB), Produce, &second, nullptr, nullptr, 1, 0,
	    K_NO_WAIT
	);
	k_sem_give(&producerGate);
	k_sem_give(&producerGate);
	zassert_ok(k_thread_join(&producerA, K_SECONDS(1)));
	zassert_ok(k_thread_join(&producerB, K_SECONDS(1)));
	auto& output = harness->Recorders[0];
	output.WaitBytes(128);
	std::array<std::uint8_t, 2> sequences{};
	K_SPINLOCK(&output.Lock)
	{
		for (std::size_t offset = 0; offset < 128; offset += 8)
		{
			const auto tag = output.Stream[offset];
			zassert_true(tag == 1 || tag == 2);
			zassert_equal(output.Stream[offset + 1], sequences[tag - 1]++);
			for (std::size_t i = 2; i < 8; ++i)
			{
				zassert_equal(output.Stream[offset + i], tag);
			}
		}
	}
	zassert_equal(sequences[0], 8);
	zassert_equal(sequences[1], 8);
	zassert_equal(harness->First.DroppedBytes(), before);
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
