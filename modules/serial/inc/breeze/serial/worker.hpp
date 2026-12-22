// Copyright (c) 2026 RobotPilots-SZU
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <zephyr/kernel.h>

namespace breeze::serial
{
namespace detail
{
void StartWorker(k_work_q& queue, k_thread_stack_t* stack, std::size_t stackSize, const char* name, int priority);
bool QueueReady(k_work_q& queue);
} // namespace detail

/// Serial 工作线程。共享同一个 Worker 的工作项串行执行。
/// @tparam StackSize 线程栈字节数，须包含同步接收回调的栈开销。
/// @warning 实例和名称必须常驻。先构造 Worker 和 Module，再依次启动 Worker 和 Module。
template <std::size_t StackSize = CONFIG_SERIAL_STACK_SIZE>
class Worker
{
	static_assert(StackSize >= 0 && StackSize <= 65535);

public:
	/// name 不可为空指针，priority 使用 Zephyr 抢占式优先级。
	explicit Worker(const char* name, int priority = CONFIG_SERIAL_THREAD_PRIORITY)
	    : _name(name),
	      _priority(priority)
	{}

	Worker(const Worker&) = delete;
	Worker& operator=(const Worker&) = delete;
	Worker(Worker&&) = delete;
	Worker& operator=(Worker&&) = delete;

	/// 在应用初始化线程中调用一次，不支持并发启动。
	void Start() { detail::StartWorker(_queue, _stack, K_KERNEL_STACK_SIZEOF(_stack), _name, _priority); }

	/// 仅允许绑定左值，避免临时 Worker 在构造 Module 后失效。
	operator k_work_q&() & noexcept { return _queue; }

private:
	// NOLINTNEXTLINE(bugprone-branch-clone): Zephyr 的栈对齐宏在部分平台上比较相同的常量。
	K_KERNEL_STACK_MEMBER(_stack, StackSize) {};
	k_work_q _queue{};
	const char* _name;
	int _priority;
};

/// 双向串口须分别指定收发队列，可共用同一实例。原生队列在使用期间须保持运行并可接受提交。
struct Workers
{
	k_work_q& Rx;
	k_work_q& Tx;
};
} // namespace breeze::serial
