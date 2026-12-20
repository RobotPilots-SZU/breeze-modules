/**
 * @file worker.hpp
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
#include <zephyr/kernel.h>

namespace breeze::serial::detail
{
inline int InitWorker(k_work_q& queue, k_thread_stack_t* stack, std::size_t size, const char* name)
{
	static_assert(CONFIG_SERIAL_THREAD_PRIORITY >= 0 && CONFIG_SERIAL_THREAD_PRIORITY < CONFIG_NUM_PREEMPT_PRIORITIES);
	k_work_queue_init(&queue);
	k_work_queue_config config{};
	config.name = name;
	k_work_queue_start(&queue, stack, size, CONFIG_SERIAL_THREAD_PRIORITY, &config);
	return 0;
}
} // namespace breeze::serial::detail
