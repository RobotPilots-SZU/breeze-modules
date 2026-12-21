/**
 * @file module.hpp
 * @brief UART 字节流收发接口。
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-18
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <breeze/serial/config.hpp>
#include <breeze/serial/detail/receiver.hpp>
#include <breeze/serial/detail/transmitter.hpp>
#include <breeze/serial/worker.hpp>
#include <etl/span.h>
#include <ramen.hpp>
#include <zephyr/linker/section_tags.h>

namespace breeze::serial
{
namespace detail
{
using Input = ramen::Pushable<etl::span<const std::uint8_t>>;
Input MakeInput(TxWork& transmitter);
void StartModule(Callbacks& callbacks, const Config& config, Receiver& receiver);
void StartModule(Callbacks& callbacks, const Config& config, TxWork& transmitter);
void StartModule(Callbacks& callbacks, const Config& config, Receiver& receiver, TxWork& transmitter);
} // namespace detail

/// 每个 UART 绑定一个常驻 Module，按方向指定收发模式。Async 和 Interrupt 不能混用。
/// 单向传入一个队列，双向指定 Rx 和 Tx。连接端口后，在同一线程依次启动各队列和各 Module，每个实例仅启动一次。
/// 注册回调遇忙时最多尝试 3 次，间隔 10 ms。注册失败不影响独立的 Polling 方向。
/// 不同队列可并发调用下游。每个 InSend 只允许一个生产者线程，启动前提交的数据会被丢弃。
/// 接收回调应短小且不阻塞，避免等待同一队列上的其他工作。
/// Async 缓冲区须能被 DMA 访问。STM32H7 开启 D-cache 时可将 Module 放入 __nocache 区。
/// @code
/// constexpr Config config{.Dir = Direction::TxRx, .RxMode = Mode::Interrupt, .TxMode = Mode::Interrupt};
/// static Worker<> rx{"rx"}, tx{"tx"};
/// static Module<config> port{uart, {.Rx = rx, .Tx = tx}};
/// port.OutReceive >> sink;
/// rx.Start();
/// tx.Start();
/// port.Start();
/// port.InSend(bytes);
/// @endcode
template <Config C>
class Module
{
	static_assert(
	    C.Dir == Direction::Rx || C.Dir == Direction::Tx || C.Dir == Direction::TxRx,
	    "Set Config.Dir to Direction::Rx, Tx or TxRx"
	);
};

/**
 * @brief RX
 *
 * @tparam C
 */
template <Config C>
    requires(C.Dir == Direction::Rx)
class Module<C>
{
public:
	/// 接收队列同步交付，单次最多 RxQueueSize / 2 字节。数据仅在回调内有效，可能拆帧或合帧。
	ramen::Pusher<etl::span<const std::uint8_t>> OutReceive{};

	explicit Module(const device& uart, k_work_q& worker)
	    : _callbacks{uart},
	      _receiver(uart, OutReceive, _storage, _callbacks, worker)
	{}

	/// 首次使能或轮询在调用线程执行，后续轮询和恢复在接收工作队列执行。
	void Start() { detail::StartModule(_callbacks, C, _receiver); }

private:
	detail::Callbacks _callbacks;
	detail::Storage<C> _storage{};
	detail::Receiver _receiver;
};

/**
 * @brief TX
 *
 * @tparam C
 */
template <Config C>
    requires(C.Dir == Direction::Tx)
class Module<C>
{
public:
	explicit Module(const device& uart, k_work_q& worker)
	    : _callbacks{uart},
	      _transmitter(uart, _callbacks, worker),
	      InSend(detail::MakeInput(_transmitter.Work()))
	{}

	void Start() { detail::StartModule(_callbacks, C, _transmitter.Work()); }

private:
	detail::Callbacks _callbacks;
	detail::Transmitter<C> _transmitter;

public:
	/// 单线程提交，返回后可复用原数据。空间不足时整批丢弃。
	detail::Input InSend;
};

/**
 * @brief RXTX
 *
 * @tparam C
 */

template <Config C>
    requires(C.Dir == Direction::TxRx)
class Module<C>
{
	static_assert(
	    C.RxMode == C.TxMode || C.RxMode == Mode::Polling || C.TxMode == Mode::Polling,
	    "Cannot mix Async and Interrupt on one UART"
	);

public:
	/// 接收队列同步交付，单次最多 RxQueueSize / 2 字节。数据仅在回调内有效，可能拆帧或合帧。
	ramen::Pusher<etl::span<const std::uint8_t>> OutReceive{};

	explicit Module(const device& uart, Workers workers)
	    : _callbacks{uart},
	      _receiver(uart, OutReceive, _storage, _callbacks, workers.Rx),
	      _transmitter(uart, _callbacks, workers.Tx),
	      InSend(detail::MakeInput(_transmitter.Work()))
	{}

	void Start() { detail::StartModule(_callbacks, C, _receiver, _transmitter.Work()); }

private:
	detail::Callbacks _callbacks;
	detail::Storage<C> _storage{};
	detail::Receiver _receiver;
	detail::Transmitter<C> _transmitter;

public:
	/// 单线程提交，返回后可复用原数据。空间不足时整批丢弃。
	detail::Input InSend;
};
} // namespace breeze::serial
