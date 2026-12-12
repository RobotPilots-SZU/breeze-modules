/**
 * @file executor.cpp
 * @brief 初始化和启动串口工作队列。
 * @version 0.1
 *
 * @author GPT-6.1 Sol
 * @date 2026-12-08
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#include <breeze/serial/executor.hpp>

#include <memory>
#include <zephyr/kernel.h>
#include <zephyr/sys/__assert.h>

namespace breeze::serial
{

struct Executor::Impl
{
	const ExecutorConfig config;
	k_work_q WorkQueue{};

	explicit Impl(ExecutorConfig settings)
	    : config(settings)
	{
		__ASSERT(config.Stack != nullptr, "Serial: Executor stack is required");
		__ASSERT(config.StackSize > 0, "Serial: Executor stack size must be positive");
		__ASSERT(config.Priority >= -CONFIG_NUM_COOP_PRIORITIES, "Serial: Executor priority is below Zephyr range");
		__ASSERT(config.Priority < CONFIG_NUM_PREEMPT_PRIORITIES, "Serial: Executor priority exceeds Zephyr range");
		k_work_queue_init(&WorkQueue);
	}
};

Executor::Executor(ExecutorConfig config)
    : _impl(*std::construct_at(reinterpret_cast<Impl*>(_storage), config))
{
	static_assert(sizeof(Impl) <= IMPL_SIZE, "Executor Impl exceeds Fast PIMPL storage");
	static_assert(alignof(Impl) <= alignof(Executor), "Executor Impl alignment exceeds storage alignment");
}

Executor::~Executor() { std::destroy_at(&_impl); }

void Executor::Start()
{
	__ASSERT(!k_is_in_isr(), "Serial: Executor Start must run in thread context");
	k_work_queue_config config{};
	config.name = _impl.config.Name;
	k_work_queue_start(&_impl.WorkQueue, _impl.config.Stack, _impl.config.StackSize, _impl.config.Priority, &config);
}

k_work_q& Executor::Queue() { return _impl.WorkQueue; }

} // namespace breeze::serial
