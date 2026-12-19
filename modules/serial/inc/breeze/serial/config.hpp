/**
 * @file config.hpp
 * @brief
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-19
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <cstddef>
#include <cstdint>

namespace breeze::serial
{
enum class Direction : std::uint8_t
{
	None,
	Rx,
	Tx,
	TxRx,
};

enum class Mode : std::uint8_t
{
	None,
	Async,     ///< UART Async API；DMA 普通/循环模式由设备树和驱动决定。
	Interrupt, ///< IRQ/FIFO API，适用于普通 UART 和 USB CDC。
	Polling,   ///< 工作线程轮询收发。
};

// NOLINTBEGIN(readability-magic-numbers)
/// 编译期配置。收发模式和缓冲区大小决定每个实例的内存占用。
struct Config
{
	/// 必须显式指定 Rx、Tx 或 TxRx。
	Direction Dir = Direction::None;
	/// Rx 和 TxRx 必须显式指定接收方式。
	Mode RxMode = Mode::None;
	/// Tx 和 TxRx 必须显式指定发送方式。
	Mode TxMode = Mode::None;
	/// 每个实例独占的字节队列，空间不足时整批丢弃。连续接收可预留多个 DMA 块的容量。
	std::size_t RxQueueSize = 512;
	/// 单线程提交，发送队列空间不足时整批丢弃。
	std::size_t TxQueueSize = 512;
	/// 回调注册或接收故障后的重试间隔，单位 ms。
	std::uint32_t RxRetryIntervalMs = 100;

	// Async
	/// 单个 DMA 块的字节数，不能超过 RxQueueSize。
	std::size_t RxBufferSize = 512;
	/// 接收超时，单位 μs，具体行为由驱动决定。
	std::int32_t RxTimeoutUs = 1000;
	/// 普通 DMA 使用双缓冲，循环 DMA 可设为 false。
	bool DoubleBuffer = true;

	// Polling
	/// 未读满一批时的轮询周期，单位 ms。
	std::uint32_t PollIntervalMs = 5;
};
// NOLINTEND(readability-magic-numbers)

} // namespace breeze::serial
