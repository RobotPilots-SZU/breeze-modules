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
using breeze::serial::Direction;
using breeze::serial::Mode;
using breeze::serial::Module;
using breeze::serial::Worker;
using breeze::serial::Workers;

Worker<> testRx{"test_rx"}, testTx{"test_tx"};
const Workers testWorkers{.Rx = testRx, .Tx = testTx};

static_assert(Config{}.Dir == Direction::None && Config{}.RxMode == Mode::None && Config{}.TxMode == Mode::None);
using RxOnly = Module<{.Dir = Direction::Rx, .RxMode = Mode::Async}>;
static_assert(!std::is_constructible_v<RxOnly, const device&>);
static_assert(!std::is_copy_constructible_v<RxOnly> && !std::is_move_constructible_v<RxOnly>);
template <typename T>
concept HasSend = requires(T& port, etl::span<const std::uint8_t> bytes) { port.InSend(bytes); };
template <typename T>
concept HasReceive = requires(T& port, ramen::Pushable<etl::span<const std::uint8_t>>& sink) {
	port.OutReceive >> sink;
	port.Start();
};

using TxOnly = Module<{.Dir = Direction::Tx, .TxMode = Mode::Polling}>;
using Duplex = Module<{.Dir = Direction::TxRx, .RxMode = Mode::Async, .TxMode = Mode::Async}>;
static_assert(HasReceive<RxOnly> && !HasSend<RxOnly>);
static_assert(requires(TxOnly& port) { port.Start(); });
static_assert(HasSend<TxOnly> && !HasReceive<TxOnly>);
static_assert(HasSend<Duplex> && HasReceive<Duplex>);
static_assert(!std::is_copy_constructible_v<TxOnly> && !std::is_move_constructible_v<TxOnly>);
static_assert(
    sizeof(TxOnly) ==
    sizeof(Module<{.Dir = Direction::Tx, .TxMode = Mode::Polling, .RxQueueSize = 0, .RxBufferSize = 0}>)
);
static_assert(sizeof(RxOnly) == sizeof(Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .TxQueueSize = 0}>));
static_assert(sizeof(Duplex) >= sizeof(RxOnly) + 512);

// NOLINTBEGIN(bugprone-branch-clone): Zephyr stack alignment expands to MAX(x, x) on this board.
K_THREAD_STACK_DEFINE(responseStack, 2048);
// NOLINTEND(bugprone-branch-clone)
k_thread responseThread{};
constexpr std::uint32_t RETRY_INTERVAL_MS = 5;
constexpr std::array<std::size_t, 3> BUFFER_SIZES{256, 65, 2048};
constexpr std::array<std::size_t, 3> RING_SIZES{256, 65, 2048};
constexpr std::size_t POLL_QUEUE_SIZE = 256;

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

template <std::size_t EntriesCount, std::size_t Capacity>
struct SerialRecorder
{
	k_spinlock Lock{};
	k_sem Changed{};
	k_sem Blocked{};
	k_sem Release{};
	std::array<Entry, EntriesCount> Entries{};
	std::array<std::uint8_t, Capacity> Stream{};
	std::size_t ByteCount = 0;
	std::size_t Count = 0;
	bool BlockNext = false;
	SerialRecorder* Peer = nullptr;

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

	SerialRecorder()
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

using Recorder = SerialRecorder<128, 4096>;
using WorkerRecorder = SerialRecorder<4, 4>;

struct Harness
{
	template <std::size_t I>
	using Async = Module<{
	    .Dir = I == 0 ? Direction::TxRx : Direction::Rx,
	    .RxMode = Mode::Async,
	    .TxMode = I == 0 ? Mode::Async : Mode::None,
	    .RxQueueSize = RING_SIZES[I],
	    .TxQueueSize = 40,
	    .RxRetryIntervalMs = RETRY_INTERVAL_MS,
	    .RxBufferSize = BUFFER_SIZES[I]
	}>;
	Async<0> First{*SerialTestDevice(0), testWorkers};
	Async<1> Second{*SerialTestDevice(1), testRx};
	Async<2> Third{*SerialTestDevice(2), testRx};
	std::array<Recorder, 3> Recorders{};
	Module<{.Dir = Direction::TxRx, .RxMode = Mode::Interrupt, .TxMode = Mode::Interrupt}> Irq{
	    *SerialTestDevice(3), testWorkers
	};
	Module<{
	    .Dir = Direction::TxRx,
	    .RxMode = Mode::Polling,
	    .TxMode = Mode::Polling,
	    .RxQueueSize = POLL_QUEUE_SIZE,
	    .RxRetryIntervalMs = RETRY_INTERVAL_MS
	}>
	    Poll{*SerialTestDevice(4), testWorkers};
	using SingleBuffer = Module<{
	    .Dir = Direction::Rx,
	    .RxMode = Mode::Async,
	    .RxRetryIntervalMs = RETRY_INTERVAL_MS,
	    .RxBufferSize = 64,
	    .DoubleBuffer = false
	}>;
	SingleBuffer Cyclic{*SerialTestDevice(5), testRx};
	SingleBuffer Single{*SerialTestDevice(6), testRx};
	Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .RxRetryIntervalMs = RETRY_INTERVAL_MS, .RxBufferSize = 64}>
	    Dual{*SerialTestDevice(7), testRx};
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
		First.Start();
		Second.Start();
		Third.Start();
		Irq.Start();
		Poll.Start();
		Cyclic.Start();
		Single.Start();
		Dual.Start();
	}
};

Harness* harness = nullptr;

void* Setup()
{
	testRx.Start();
	testTx.Start();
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

ZTEST(serial, tx_only_ignores_data_before_start)
{
	const auto* dev = SerialTestDevice(23);
	static TxOnly tx{*dev, testTx};
	const std::uint8_t data[] = {1, 2};
	tx.InSend({data, 1});
	tx.Start();
	tx.InSend({data + 1, 1});
	k_sleep(K_MSEC(10));
	std::uint8_t byte{};
	zassert_ok(uart_poll_in(dev, &byte));
	zassert_equal(byte, 2);
	zassert_equal(uart_poll_in(dev, &byte), -1);
}

ZTEST(serial, shared_irq_respects_start_and_rx_failure)
{
	const auto* dev = SerialTestDevice(24);
	static Module<{.Dir = Direction::TxRx, .RxMode = Mode::Interrupt, .TxMode = Mode::Interrupt}> port{
	    *dev, testWorkers
	};
	auto& output = harness->Extra;
	port.OutReceive >> output.Receive;
	const std::uint8_t bytes[] = {1, 2, 3};
	SerialTestFifoFeed(dev, bytes, 1, false);
	port.InSend(bytes);
	k_sleep(K_MSEC(10));
	zassert_equal(output.Bytes(), 0);
	zassert_false(SerialTestIrqEnabled(dev));
	port.Start();
	output.ExpectBytes({bytes, 1});

	SerialTestSetFaults(dev, {.ReadyError = -EIO});
	SerialTestFifoFeed(dev, bytes + 1, 1, true);
	zassert_false(SerialTestIrqEnabled(dev));
	port.InSend({bytes + 2, 1});
	k_sleep(K_MSEC(10));
	output.ExpectBytes({bytes, 1});
	// 接收停用后，发送中断不能消费 RX FIFO。回环的发送字节也应保留。
	std::uint8_t byte{};
	zassert_ok(uart_poll_in(dev, &byte));
	zassert_equal(byte, 2);
	zassert_ok(uart_poll_in(dev, &byte));
	zassert_equal(byte, 3);
}

ZTEST(serial, polling_waits_for_space_in_small_queue)
{
	const auto* dev = SerialTestDevice(25);
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Polling, .RxQueueSize = 32, .PollIntervalMs = 2000}> port{
	    *dev, testRx
	};
	std::array<std::uint8_t, 128> bytes{};
	std::iota(bytes.begin(), bytes.end(), 0);
	port.OutReceive >> harness->Extra.Receive;
	SerialTestFifoFeed(dev, bytes.data(), bytes.size(), false);
	port.Start();
	harness->Extra.ExpectBytes(bytes);
}

ZTEST(serial, prolonged_tx_busy_recovers_without_blocking_another_port)
{
	const std::uint8_t data[] = {9, 8, 7};
	SerialTestSetFaults(SerialTestDevice(0), {.TxBusy = 5});
	harness->First.InSend(data);
	harness->Irq.InSend(data);
	harness->Extra.ExpectBytes(data);
	zassert_equal(harness->Recorders[0].Bytes(), 0);
	harness->Recorders[0].ExpectBytes(data);
}

ZTEST(serial, tx_preserves_order_and_copies_before_return)
{
	auto& tx = harness->First;
	std::array<std::uint8_t, 44> expected{};
	std::iota(expected.begin(), expected.end(), 1);
	auto source = expected;
	k_sched_lock();
	tx.InSend({});
	tx.InSend({source.data(), 41}); // 超出容量
	tx.InSend({source.data(), 20});
	tx.InSend({source.data(), 21}); // 剩余空间不足
	tx.InSend({source.data() + 20, 20});
	source.fill(0);
	k_sched_unlock();
	harness->Recorders[0].ExpectBytes({expected.data(), 40});
	tx.InSend({expected.data() + 40, 4}); // 回绕
	harness->Recorders[0].ExpectBytes(expected);
}

ZTEST(serial, async_tx_waits_for_completion)
{
	const auto* dev = SerialTestDevice(0);
	SerialTestSetFaults(dev, {.DeferTx = true});
	const std::uint8_t bytes[] = {1, 2, 3, 4};
	auto& output = harness->Recorders[0];
	harness->First.InSend({bytes, 2});
	output.WaitBytes(2);
	harness->First.InSend({bytes + 2, 2});
	k_sleep(K_MSEC(2));
	zassert_equal(output.Bytes(), 2);
	SerialTestCompleteTx(dev);
	output.ExpectBytes(bytes);
	zassert_equal(SerialTestCallbackCount(dev), 1);
}

template <Mode Rx, Mode Tx>
void MixedLoopback(unsigned index)
{
	static Module<{.Dir = Direction::TxRx, .RxMode = Rx, .TxMode = Tx}> port{*SerialTestDevice(index), testWorkers};
	auto& output = harness->Extra;
	output.Reset();
	port.OutReceive >> output.Receive;
	port.Start();
	zassert_equal(SerialTestCallbackCount(SerialTestDevice(index)), 1);
	std::array<std::uint8_t, 75> bytes{};
	std::iota(bytes.begin(), bytes.end(), 1);
	port.InSend(bytes);
	output.ExpectBytes(bytes);
}

ZTEST(serial, polling_can_mix_with_callback_modes)
{
	MixedLoopback<Mode::Polling, Mode::Async>(19);
	MixedLoopback<Mode::Polling, Mode::Interrupt>(20);
	MixedLoopback<Mode::Async, Mode::Polling>(21);
	MixedLoopback<Mode::Interrupt, Mode::Polling>(22);
}

ZTEST(serial, async_tx_retries_busy_and_resumes_aborted_suffix)
{
	const std::uint8_t bytes[] = {1, 2, 3, 4, 5};
	SerialTestSetFaults(SerialTestDevice(0), {.TxBusy = 1, .TxAbort = true});
	harness->First.InSend(bytes);
	harness->Recorders[0].ExpectBytes(bytes);
}

ZTEST(serial, tx_coexists_with_irq_and_polling)
{
	auto& irq = harness->Irq;
	auto& poll = harness->Poll;
	const std::uint8_t first[] = {3, 4, 5};
	const std::uint8_t second[] = {6, 7};
	static ramen::Pusher<etl::span<const std::uint8_t>> source{};
	source >> irq.InSend;
	source(first);
	harness->Extra.ExpectBytes(first);
	harness->Extra.Reset();
	poll.InSend(second);
	harness->Extra.ExpectBytes(second);
	zassert_equal(SerialTestCallbackCount(SerialTestDevice(3)), 1);
	zassert_equal(SerialTestCallbackCount(SerialTestDevice(4)), 0);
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

ZTEST(serial, empty_ready_does_not_emit_data)
{
	const std::uint8_t byte = 1;
	SerialTestFeed(SerialTestDevice(0), &byte, 0, 0);
	k_sleep(K_MSEC(1));
	zassert_equal(harness->Recorders[0].Bytes(), 0);
}

ZTEST(serial, delivers_during_start_and_recovers_an_early_disable)
{

	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .RxQueueSize = 32, .RxBufferSize = 16}> receiver{
	    *SerialTestDevice(8), testRx
	};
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
	receiver.Start();
	zassert_ok(SerialTestWaitSupplied(SerialTestDevice(8)));
	zassert_equal(SerialTestEnableCount(SerialTestDevice(8)), 2);
	const std::array<std::uint8_t, 1> expected{42};
	harness->Extra.ExpectBytes(expected);
}

ZTEST(serial, callbacks_borrow_the_instance_ring)
{
	auto& output = harness->Recorders[0];
	const std::array<std::uint8_t, 3> bytes{1, 2, 3};
	SerialTestFeed(SerialTestDevice(0), bytes.data(), bytes.size(), 0);
	output.ExpectBytes(bytes);
	const auto begin = reinterpret_cast<std::uintptr_t>(&harness->First);
	const auto data = reinterpret_cast<std::uintptr_t>(output.At(0).Data);
	zassert_true(data >= begin && data + bytes.size() <= begin + sizeof(harness->First));
}

ZTEST(serial, outputs_share_one_dedicated_worker)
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
	zassert_equal(harness->Recorders[0].At(0).Thread, harness->Recorders[2].At(0).Thread);
	zassert_not_equal(harness->Recorders[0].At(0).Thread, k_work_queue_thread_get(&k_sys_work_q));
	zassert_equal(k_thread_priority_get(harness->Recorders[0].At(0).Thread), CONFIG_SERIAL_THREAD_PRIORITY);
}

ZTEST(serial, overflow_drops_the_whole_batch)
{
	static std::array<std::uint8_t, 2048> payload{};
	std::iota(payload.begin(), payload.end(), std::uint8_t{0});
	for (std::size_t port = 0; port < RING_SIZES.size(); ++port)
	{
		auto& output = harness->Recorders[port];
		const auto* dev = SerialTestDevice(port);
		output.Block();
		SerialTestFeed(dev, payload.data(), 1, 0);
		zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
		SerialTestFeed(dev, payload.data() + 1, RING_SIZES[port] - 1, 0);
		const std::array<std::uint8_t, 3> incoming{9, 8, 7};
		SerialTestFeed(dev, incoming.data(), incoming.size(), 0);
		k_sem_give(&output.Release);
		output.ExpectBytes({payload.data(), RING_SIZES[port]});
	}
}

ZTEST(serial, work_byte_budget_yields_to_another_uart)
{
	auto& output = harness->Recorders[0];
	std::array<std::uint8_t, RING_SIZES[0]> payload{};
	std::iota(payload.begin(), payload.end(), std::uint8_t{64});
	output.Block();
	SerialTestFeed(SerialTestDevice(0), payload.data(), payload.size(), 0);
	zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
	const std::uint8_t marker = 42;
	SerialTestFeed(SerialTestDevice(1), &marker, 1, 0);
	k_sem_give(&output.Release);
	harness->Recorders[1].Wait(1);
	output.ExpectBytes(payload);
	zassert_true(output.At(0).Length <= RING_SIZES[0] / 2);
	zassert_equal(harness->Recorders[1].At(0).PeerBytes, output.At(0).Length);
}

ZTEST(serial, overflow_does_not_block_later_accepted_batches)
{
	auto& output = harness->Recorders[0];
	const auto* dev = SerialTestDevice(0);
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

	zassert_equal(output.Stream[bytes.size()], later);
}

ZTEST(serial, overflow_does_not_affect_another_port)
{
	for (std::size_t port = 0; port < 2; ++port)
	{
		auto& output = harness->Recorders[port];
		const auto* dev = SerialTestDevice(port);
		std::array<std::uint8_t, RING_SIZES[0]> queued{};
		output.Block();
		SerialTestFeed(dev, queued.data(), 1, 0);
		zassert_ok(k_sem_take(&output.Blocked, K_SECONDS(1)));
		SerialTestFeed(dev, queued.data(), RING_SIZES[port] - 1, 0);
		const std::array<std::uint8_t, 3> incoming{3, 4, 5};
		SerialTestFeed(dev, incoming.data(), incoming.size(), 0);
		const std::array<std::uint8_t, 4> next{6, 7, 8, 9};
		SerialTestFeed(dev, next.data(), next.size(), 0);
		SerialTestFeed(SerialTestDevice(1 - port), next.data(), next.size(), 0);
		k_sem_give(&output.Release);
		output.ExpectBytes({queued.data(), RING_SIZES[port]});
		harness->Recorders[1 - port].ExpectBytes(next);
		output.Reset();
		harness->Recorders[1 - port].Reset();
	}
}

ZTEST(serial, delivery_is_limited_to_half_the_queue)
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
			zassert_true(harness->Recorders[port].At(i).Length <= RING_SIZES[port] / 2);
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
	// DMA 已切到第二块，但首块仍占满队列，下一字节也无法入队。
	SerialTestRotate(dev);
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
		zassert_true(output.At(i).Length <= RING_SIZES[1] / 2);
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
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Polling, .RxQueueSize = 128, .PollIntervalMs = 2000}> receiver{
	    *dev, testRx
	};
	receiver.OutReceive >> harness->Extra.Receive;
	std::array<std::uint8_t, 70> bytes{};
	std::iota(bytes.begin(), bytes.end(), std::uint8_t{1});
	SerialTestFifoFeed(dev, bytes.data(), bytes.size(), false);
	receiver.Start();
	harness->Extra.ExpectBytes(bytes);
}

ZTEST(serial, irq_error_disables_only_failed_port)
{
	const auto* dev = SerialTestDevice(12);
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Interrupt, .RxQueueSize = 32}> receiver{*dev, testRx};
	receiver.Start();
	SerialTestSetFaults(dev, {.FifoReadError = -EIO});
	const std::uint8_t byte = 1;
	SerialTestFifoFeed(dev, &byte, 1, true);
	zassert_false(SerialTestIrqEnabled(dev));
	zassert_true(SerialTestIrqEnabled(SerialTestDevice(3)));
}

ZTEST(serial, rejected_dma_memory_stops_without_restart)
{
	const auto* dev = SerialTestDevice(15);
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .RxQueueSize = 32, .RxBufferSize = 16}> receiver{
	    *dev, testRx
	};
	receiver.Start();
	SerialTestSetFaults(dev, {.BufferError = -EFAULT});
	SerialTestRotate(dev);
	k_sleep(K_MSEC(10));
	zassert_equal(SerialTestDisableCount(dev), 1);
	zassert_equal(SerialTestEnableCount(dev), 1);
}

ZTEST(serial, persistent_dma_enable_error_stops_retries)
{
	const auto* dev = SerialTestDevice(16);
	static Module<{
	    .Dir = Direction::Rx,
	    .RxMode = Mode::Async,
	    .RxQueueSize = 32,
	    .RxRetryIntervalMs = 5,
	    .RxBufferSize = 32,
	    .DoubleBuffer = false
	}>
	    receiver{*dev, testRx};
	receiver.Start();
	SerialTestSetFaults(dev, {.EnableError = -EINVAL, .EnableFailures = 4});
	SerialTestDisable(dev);
	k_sleep(K_MSEC(100));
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
		zassert_true(harness->Extra.At(i).Length <= POLL_QUEUE_SIZE / 2);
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

ZTEST(serial, startup_recovers_from_dma_enable_failure)
{
	constexpr std::size_t RETRY_UART = 9;

	const auto* dev = SerialTestDevice(RETRY_UART);
	static Module<{
	    .Dir = Direction::Rx,
	    .RxMode = Mode::Async,
	    .RxQueueSize = 128,
	    .RxRetryIntervalMs = RETRY_INTERVAL_MS,
	    .RxBufferSize = 32
	}>
	    receiver{*dev, testRx};
	receiver.OutReceive >> harness->Extra.Receive;
	SerialTestFaults faults{};
	faults.EnableError = -EFAULT;
	faults.EnableFailures = 1;
	SerialTestSetFaults(dev, faults);
	receiver.Start();
	zassert_true(SerialTestCallbackRegistered(dev));
	zassert_ok(SerialTestWaitSupplied(dev));
	zassert_equal(SerialTestEnableCount(dev), 2);
	const std::uint8_t byte = 9;
	SerialTestFeed(dev, &byte, 1, 0);
	harness->Extra.ExpectBytes({&byte, 1});
}

ZTEST(serial, startup_retries_busy_callback_registration)
{
	const auto* dev = SerialTestDevice(18);
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Async}> receiver{*dev, testRx};
	SerialTestSetFaults(dev, {.CallbackError = -EBUSY, .CallbackFailures = 2});
	receiver.Start();
	zassert_equal(SerialTestCallbackCount(dev), 3);
	zassert_true(SerialTestCallbackRegistered(dev));
	zassert_equal(SerialTestEnableCount(dev), 1);
}

ZTEST(serial, failed_async_rx_registration_keeps_polling_tx)
{
	const auto* dev = SerialTestDevice(27);
	static Module<{.Dir = Direction::TxRx, .RxMode = Mode::Async, .TxMode = Mode::Polling}> port{*dev, testWorkers};
	SerialTestSetFaults(dev, {.CallbackError = -EAGAIN, .CallbackFailures = 4});
	port.Start();
	zassert_equal(SerialTestCallbackCount(dev), 3);
	zassert_equal(SerialTestEnableCount(dev), 0);
	const std::uint8_t bytes[] = {42};
	port.InSend(bytes);
	k_sleep(K_MSEC(10));
	std::uint8_t byte{};
	zassert_ok(uart_poll_in(dev, &byte));
	zassert_equal(byte, 42);
}

ZTEST(serial, permanent_tx_registration_error_keeps_polling_rx)
{
	const auto* dev = SerialTestDevice(28);
	static Module<{.Dir = Direction::TxRx, .RxMode = Mode::Polling, .TxMode = Mode::Async}> port{*dev, testWorkers};
	port.OutReceive >> harness->Extra.Receive;
	SerialTestSetFaults(dev, {.CallbackError = -ENOTSUP, .CallbackFailures = 1});
	port.Start();
	zassert_equal(SerialTestCallbackCount(dev), 1);
	const std::uint8_t bytes[] = {42};
	port.InSend(bytes);
	SerialTestFifoFeed(dev, bytes, 1, false);
	harness->Extra.ExpectBytes(bytes);
	zassert_equal(SerialTestCallbackCount(dev), 1);
}

ZTEST(serial, tx_only_registers_at_start)
{
	const auto* dev = SerialTestDevice(29);
	static Module<{.Dir = Direction::Tx, .TxMode = Mode::Async}> port{*dev, testTx};
	zassert_equal(SerialTestCallbackCount(dev), 0);
	port.Start();
	zassert_equal(SerialTestCallbackCount(dev), 1);
	const std::uint8_t bytes[] = {42};
	port.InSend(bytes);
	k_sleep(K_MSEC(10));
	zassert_equal(SerialTestCallbackCount(dev), 1);
}

ZTEST(serial, unsupported_modes_leave_reception_disabled)
{
	constexpr std::size_t UNSUPPORTED_UART = 14;

	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .RxBufferSize = 32}> async{
	    *SerialTestDevice(UNSUPPORTED_UART), testRx
	};
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Interrupt}> irq{*SerialTestDevice(UNSUPPORTED_UART), testRx};
	async.Start();
	irq.Start();
	zassert_false(SerialTestCallbackRegistered(SerialTestDevice(UNSUPPORTED_UART)));
	zassert_false(SerialTestIrqEnabled(SerialTestDevice(UNSUPPORTED_UART)));
}

ZTEST(serial, incomplete_rx_api_is_rejected_before_callback_registration)
{
	const auto* dev = SerialTestDevice(26);
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Interrupt}> irq{*dev, testRx};
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Async}> async{*dev, testRx};
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Polling}> poll{*dev, testRx};

	irq.Start();
	zassert_false(SerialTestCallbackRegistered(dev));
	poll.Start();
	async.Start();
	zassert_false(SerialTestCallbackRegistered(dev));
	zassert_equal(SerialTestEnableCount(dev), 0);

	// 单缓冲不需要 rx_buf_rsp。
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .DoubleBuffer = false}> single{*dev, testRx};
	single.Start();
	zassert_true(SerialTestCallbackRegistered(dev));
	zassert_equal(SerialTestEnableCount(dev), 1);
}

ZTEST(serial, default_storage_uses_config_lengths)
{
	static_assert(Config{}.RxQueueSize == 512 && Config{}.RxBufferSize == 512);
	const auto* dev = SerialTestDevice(17);
	static RxOnly receiver{*dev, testRx};
	receiver.Start();
	zassert_equal(SerialTestBufferSize(dev), Config{}.RxBufferSize);
	zassert_ok(SerialTestWaitSupplied(dev));
}

ZTEST(serial, only_async_allocates_dma_blocks)
{
	using Irq = Module<{.Dir = Direction::Rx, .RxMode = Mode::Interrupt}>;
	using Poll = Module<{.Dir = Direction::Rx, .RxMode = Mode::Polling}>;
	using Single = Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .RxBufferSize = 64, .DoubleBuffer = false}>;
	using Dual = Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .RxBufferSize = 64}>;
	static_assert(sizeof(Irq) == sizeof(Poll));
	static_assert(
	    sizeof(Irq) == sizeof(Module<{.Dir = Direction::Rx, .RxMode = Mode::Interrupt, .RxBufferSize = 4096}>)
	);
	static_assert(sizeof(Dual) >= sizeof(Single) + 64);
	zassert_true(sizeof(Dual) >= sizeof(Irq) + 128);
}

ZTEST(serial, unready_device_stays_disabled)
{
	constexpr std::size_t UNREADY_UART = 10;

	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Async, .RxBufferSize = 32}> receiver{
	    *SerialTestDevice(UNREADY_UART), testRx
	};
	receiver.Start();
	zassert_false(SerialTestCallbackRegistered(SerialTestDevice(UNREADY_UART)));
	zassert_equal(SerialTestEnableCount(SerialTestDevice(UNREADY_UART)), 0);
}

ZTEST(serial, polling_start_preserves_prefix_and_retries)
{
	constexpr std::size_t POLL_FAULT_UART = 13;

	const auto* dev = SerialTestDevice(POLL_FAULT_UART);
	static Module<{.Dir = Direction::Rx, .RxMode = Mode::Polling, .RxQueueSize = 64}> receiver{*dev, testRx};
	receiver.OutReceive >> harness->Extra.Receive;
	SerialTestFaults faults{};
	faults.PollError = -EBUSY;
	faults.PollBeforeError = 1;
	SerialTestSetFaults(dev, faults);
	const std::array<std::uint8_t, 2> first{1, 2};
	SerialTestFifoFeed(dev, first.data(), first.size(), false);
	receiver.Start();

	k_sleep(K_MSEC(20));
	zassert_equal(harness->Extra.Bytes(), 1);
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
		harness->Recorders[0].WaitBytes(offset);
	}
	breeze::models::messages::GameState state{};
	harness->Referee.Out.GameState(state);
	zassert_equal(state.Mode, breeze::models::GameMode::UC);
	zassert_equal(state.Stage, breeze::models::GameStage::InMatch);
	zassert_equal(state.Remain.Value, REMAINING_SECONDS);
}
#endif

static_assert(!std::is_constructible_v<TxOnly, const device&>);
static_assert(!std::is_constructible_v<Duplex, const device&>);
static_assert(std::is_constructible_v<RxOnly, const device&, k_work_q&>);
static_assert(!std::is_copy_constructible_v<Worker<>> && !std::is_move_constructible_v<Worker<>>);
static_assert(std::is_nothrow_convertible_v<Worker<2048>&, k_work_q&>);
static_assert(!std::is_convertible_v<const Worker<>&, k_work_q&>);
static_assert(!std::is_constructible_v<RxOnly, const device&, Worker<>&&>);
template <typename T>
concept PartialRx = requires(T& worker) { Workers{.Rx = worker}; };
template <typename T>
concept PartialTx = requires(T& worker) { Workers{.Tx = worker}; };
static_assert(!PartialRx<Worker<>> && !PartialTx<Worker<>>);

ZTEST(serial, worker_explicit_start)
{
	static Worker<2048> worker{"explicit", 3};
	k_work_q& queue = worker;
	zassert_is_null(k_work_queue_thread_get(&queue));
	worker.Start();
	const auto thread = k_work_queue_thread_get(&queue);
	zassert_not_null(thread);
	zassert_equal(k_thread_priority_get(thread), 3);
#if !CONFIG_ASSERT_MODULE_DEFAULT_LEVEL
	worker.Start();
	zassert_equal(k_work_queue_thread_get(&queue), thread);
#endif
}

ZTEST(serial, worker_bindings)
{
	using Port = Module<{.Dir = Direction::TxRx, .RxMode = Mode::Async, .TxMode = Mode::Polling}>;
	static Worker<> fast{"fast", 2};
	static Worker<4096> slow{"slow", 4};
	static Port first{*SerialTestDevice(30), {.Rx = fast, .Tx = fast}};
	static Port second{*SerialTestDevice(31), {.Rx = fast, .Tx = slow}};
	static Port third{*SerialTestDevice(32), {.Rx = slow, .Tx = testTx}};
	static Port fourth{*SerialTestDevice(33), {.Rx = testRx, .Tx = slow}};
	static Port fifth{*SerialTestDevice(34), testWorkers};
	fast.Start();
	slow.Start();
	static std::array<WorkerRecorder, 5> rx{};
	static std::array<WorkerRecorder, 5> tx{};
	const std::array ports{&first, &second, &third, &fourth, &fifth};
	SerialTestFaults faults{};
	// 字节值标识端口，在驱动入口记录工作线程，避免把 ISR 当作发送线程。
	faults.OnPollOut = [](unsigned char byte) {
		zassert_true(byte < tx.size());
		tx[byte].Receive({&byte, 1});
	};
	for (std::uint8_t i = 0; i < ports.size(); ++i)
	{
		SerialTestSetFaults(SerialTestDevice(30 + i), faults);
		ports[i]->OutReceive >> rx[i].Receive;
		ports[i]->Start();
		ports[i]->InSend({&i, 1});
		rx[i].Wait(1);
	}
	const auto fastThread = rx[0].At(0).Thread;
	const auto slowThread = rx[2].At(0).Thread;
	zassert_equal(k_thread_priority_get(fastThread), 2);
	zassert_equal(k_thread_priority_get(slowThread), 4);
	zassert_not_equal(fastThread, slowThread);
	zassert_equal(tx[0].At(0).Thread, fastThread);
	zassert_equal(rx[1].At(0).Thread, fastThread);
	zassert_equal(tx[1].At(0).Thread, slowThread);
	zassert_equal(tx[3].At(0).Thread, slowThread);
	zassert_equal(rx[3].At(0).Thread, rx[4].At(0).Thread);
	zassert_equal(tx[2].At(0).Thread, tx[4].At(0).Thread);
	zassert_not_equal(tx[4].At(0).Thread, rx[4].At(0).Thread);
}

ZTEST(serial, rx_worker_isolation)
{
	static Worker<> isolated{"isolated_rx"};
	static RxOnly port{*SerialTestDevice(38), isolated};
	static WorkerRecorder output;
	port.OutReceive >> output.Receive;
	isolated.Start();
	port.Start();

	auto& blocked = harness->Recorders[0];
	blocked.Block();
	const std::uint8_t byte = 1;
	SerialTestFeed(SerialTestDevice(0), &byte, 1, 0);
	const int entered = k_sem_take(&blocked.Blocked, K_SECONDS(1));
	SerialTestFeed(SerialTestDevice(1), &byte, 1, 0);
	SerialTestFeed(SerialTestDevice(38), &byte, 1, 0);
	const int delivered = k_sem_take(&output.Changed, K_SECONDS(1));
	const auto queued = harness->Recorders[1].Size();
	k_sem_give(&blocked.Release);
	zassert_ok(entered);
	zassert_ok(delivered);
	zassert_equal(queued, 0);
	harness->Recorders[1].Wait(1);
}

ZTEST(serial, tx_worker_isolation)
{
	static Worker<> isolated{"isolated_tx"};
	static TxOnly port{*SerialTestDevice(39), isolated};
	static WorkerRecorder blocked;
	SerialTestFaults faults{};
	faults.OnPollOut = [](unsigned char byte) { blocked.Receive({&byte, 1}); };
	SerialTestSetFaults(SerialTestDevice(39), faults);
	isolated.Start();
	port.Start();
	const std::uint8_t byte = 1;
	blocked.Block();
	port.InSend({&byte, 1});
	const int entered = k_sem_take(&blocked.Blocked, K_SECONDS(1));
	harness->First.InSend({&byte, 1});
	const int delivered = k_sem_take(&harness->Recorders[0].Changed, K_SECONDS(1));
	k_sem_give(&blocked.Release);
	zassert_ok(entered);
	zassert_ok(delivered);
}

ZTEST(serial, invalid_workers_prevent_uart_registration)
{
	static Worker<> missingName{nullptr};
	static Worker<> negative{"negative", -1};
	static Worker<> tooHigh{"invalid", CONFIG_NUM_PREEMPT_PRIORITIES};
	static RxOnly a{*SerialTestDevice(35), missingName};
	static RxOnly b{*SerialTestDevice(36), negative};
	static Duplex c{*SerialTestDevice(37), {.Rx = testRx, .Tx = tooHigh}};
	missingName.Start();
	negative.Start();
	tooHigh.Start();
	a.Start();
	b.Start();
	c.Start();
	for (unsigned i = 35; i <= 37; ++i)
	{
		zassert_equal(SerialTestCallbackCount(SerialTestDevice(i)), 0);
	}
}

ZTEST(serial, unstarted_worker_prevents_start)
{
	static Worker<> worker{"unstarted"};
	static RxOnly port{*SerialTestDevice(41), worker};
	port.Start();
	zassert_equal(SerialTestCallbackCount(SerialTestDevice(41)), 0);
}

ZTEST(serial, accepts_raw_work_queue)
{
	static RxOnly port{*SerialTestDevice(42), k_sys_work_q};
	static WorkerRecorder output;
	port.OutReceive >> output.Receive;
	port.Start();
	const std::uint8_t byte = 1;
	SerialTestFeed(SerialTestDevice(42), &byte, 1, 0);
	output.Wait(1);
	zassert_equal(output.At(0).Thread, k_work_queue_thread_get(&k_sys_work_q));
}

ZTEST(serial, retries_use_bound_workers)
{
	static Worker<> rx{"retry_rx", 3}, tx{"retry_tx", 4};
	static Module<{
	    .Dir = Direction::TxRx, .RxMode = Mode::Async, .TxMode = Mode::Async, .RxRetryIntervalMs = RETRY_INTERVAL_MS
	}>
	    port{*SerialTestDevice(40), {.Rx = rx, .Tx = tx}};
	static WorkerRecorder enabled, sent, received;
	SerialTestFaults faults{};
	faults.EnableError = -EFAULT;
	faults.EnableFailures = 1;
	faults.TxBusy = 1;
	faults.OnEnable = [](const device*) {
		const std::uint8_t marker = 1;
		enabled.Receive({&marker, 1});
	};
	faults.OnAsyncTx = [] {
		const std::uint8_t marker = 2;
		sent.Receive({&marker, 1});
	};
	SerialTestSetFaults(SerialTestDevice(40), faults);
	port.OutReceive >> received.Receive;
	rx.Start();
	tx.Start();
	port.Start();
	enabled.Wait(1);
	const std::uint8_t byte = 3;
	port.InSend({&byte, 1});
	received.Wait(1);
	zassert_equal(enabled.At(0).Thread, received.At(0).Thread);
	zassert_equal(k_thread_priority_get(enabled.At(0).Thread), 3);
	zassert_equal(sent.Size(), 2);
	zassert_equal(sent.At(0).Thread, sent.At(1).Thread);
	zassert_equal(k_thread_priority_get(sent.At(1).Thread), 4);
}

ZTEST_SUITE(serial, nullptr, Setup, Before, nullptr, nullptr);

} // namespace
