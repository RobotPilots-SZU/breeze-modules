/**
 * @file executor.cpp
 * @brief
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
 * @date 2026-12-08
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#include <breeze/serial/executor.hpp>

#include <cassert>
#include <memory>
#include <zephyr/kernel.h>

namespace breeze::serial
{

struct Executor::Impl
{
	ExecutorConfig Config;
	k_work_q WorkQueue{};
	bool Started = false;

	explicit Impl(ExecutorConfig config)
	    : Config(config)
	{
		assert(Config.Stack != nullptr);
		assert(Config.StackSize > 0);
		assert(Config.Priority >= -CONFIG_NUM_COOP_PRIORITIES);
		assert(Config.Priority < CONFIG_NUM_PREEMPT_PRIORITIES);
		k_work_queue_init(&WorkQueue);
	}
};

Executor::Executor(ExecutorConfig config)
    : _impl(*std::construct_at(reinterpret_cast<Impl*>(_storage), config))
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(Executor));
}

Executor::~Executor() { std::destroy_at(&_impl); }

void Executor::Start()
{
	assert(!k_is_in_isr());
	assert(!_impl.Started);
	k_work_queue_config config{};
	config.name = _impl.Config.Name;
	k_work_queue_start(&_impl.WorkQueue, _impl.Config.Stack, _impl.Config.StackSize, _impl.Config.Priority, &config);
	_impl.Started = true;
}

k_work_q& Executor::Queue() { return _impl.WorkQueue; }
bool Executor::IsStarted() const { return _impl.Started; }

} // namespace breeze::serial
