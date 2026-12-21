// Copyright (c) 2026 RobotPilots-SZU
// SPDX-License-Identifier: Apache-2.0
#include <breeze/serial/worker.hpp>
#include <zephyr/logging/log.h>

namespace breeze::serial::detail
{
LOG_MODULE_REGISTER(breeze_serial_worker);

static_assert(CONFIG_SERIAL_THREAD_PRIORITY >= 0 && CONFIG_SERIAL_THREAD_PRIORITY < CONFIG_NUM_PREEMPT_PRIORITIES);

void StartWorker(k_work_q& queue, k_thread_stack_t* stack, std::size_t stackSize, const char* name, int priority)
{
	__ASSERT_NO_MSG(!k_is_in_isr());
	if (name == nullptr || priority < 0 || priority >= CONFIG_NUM_PREEMPT_PRIORITIES)
	{
		LOG_ERR("Invalid serial worker configuration");
		return;
	}
	// 初始化会清空队列，必须先检查。启动由应用层单线程完成。
	if (k_work_queue_thread_get(&queue) != nullptr)
	{
		__ASSERT(false, "Serial worker started twice");
		return;
	}

	k_work_queue_init(&queue);
	k_work_queue_config config{};
	config.name = name;
	k_work_queue_start(&queue, stack, stackSize, priority, &config);
}

// 仅检查是否已关联线程。原生队列的运行和可提交状态由应用层保证。
bool QueueReady(k_work_q& queue)
{
	if (k_work_queue_thread_get(&queue) == nullptr)
	{
		LOG_ERR("Start the work queue before the serial module");
		return false;
	}
	return true;
}
} // namespace breeze::serial::detail
