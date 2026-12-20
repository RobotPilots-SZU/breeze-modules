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
#include <etl/span.h>
#include <ramen.hpp>
#include <zephyr/linker/section_tags.h>

namespace breeze::serial
{
/// 每个 UART 使用一个常驻实例。按方向指定 RxMode 和 TxMode。
/// 所有模式均须在应用线程连接端口后调用一次 Start()。启动前提交的数据直接丢弃。
/// 回调注册遇忙最多尝试 3 次，间隔 10 ms。失败不影响独立的 Polling 方向。
/// 同一设备不能混用 Async 和 Interrupt。Polling 可与任一模式搭配。
/// Async 收发须使用 DMA 可达内存，STM32H7 开启 D-cache 时可用 static __nocache。
/// @code
/// constexpr Config config{.Dir = Direction::TxRx, .RxMode = Mode::Interrupt, .TxMode = Mode::Interrupt};
/// Module<config> port{uart};
/// port.OutReceive >> sink;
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
 * @brief 接收模式
 *
 * @tparam C
 */
template <Config C>
    requires(C.Dir == Direction::Rx)
class Module<C>
{
public:
	/// 接收线程同步交付，每次最多 RxQueueSize / 2 字节，可能拆帧或合帧。
	/// 数据仅在回调内有效，回调须短小且不阻塞。
	ramen::Pusher<etl::span<const std::uint8_t>> OutReceive{};

	explicit Module(const device& uart)
	    : _callbacks{uart},
	      _receiver(uart, OutReceive, _storage, _callbacks)
	{}

	/// 连接输出后在应用线程调用一次。可恢复故障自动重试，永久故障记录日志并停收。
	void Start()
	{
		if (_callbacks.Start(C).Rx)
		{
			_receiver.Start();
		}
	}

private:
	detail::Callbacks _callbacks;
	detail::Storage<C> _storage{};
	detail::Receiver _receiver;
};

/**
 * @brief 发送模式
 *
 * @tparam C
 */
template <Config C>
    requires(C.Dir == Direction::Tx)
class Module<C>
{
public:
	/// 仅由一个线程提交，返回后可复用原数据。空间不足时整批丢弃并限频告警。
	ramen::Pushable<etl::span<const std::uint8_t>> InSend{[this](const auto& bytes) { _transmitter.Send(bytes); }};

	explicit Module(const device& uart)
	    : _callbacks{uart},
	      _transmitter(uart, _callbacks)
	{}

	void Start()
	{
		if (_callbacks.Start(C).Tx)
		{
			_transmitter.Start();
		}
	}

private:
	detail::Callbacks _callbacks;
	detail::Transmitter<C> _transmitter;
};

/**
 * @brief 发送接收模式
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
	/// 接收数据仅在同步回调内有效，回调不可阻塞。
	ramen::Pusher<etl::span<const std::uint8_t>> OutReceive{};
	/// 单线程提交，返回后可复用原数据。空间不足时整批丢弃。
	ramen::Pushable<etl::span<const std::uint8_t>> InSend{[this](const auto& bytes) { _transmitter.Send(bytes); }};

	explicit Module(const device& uart)
	    : _callbacks{uart},
	      _receiver(uart, OutReceive, _storage, _callbacks),
	      _transmitter(uart, _callbacks)
	{}

	void Start()
	{
		const auto ready = _callbacks.Start(C);
		if (ready.Tx)
		{
			_transmitter.Start();
		}
		if (ready.Rx)
		{
			_receiver.Start();
		}
	}

private:
	detail::Callbacks _callbacks;
	detail::Storage<C> _storage{};
	detail::Receiver _receiver;
	detail::Transmitter<C> _transmitter;
};
} // namespace breeze::serial
