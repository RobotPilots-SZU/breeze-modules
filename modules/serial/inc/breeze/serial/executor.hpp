/**
 * @file executor.hpp
 * @brief 串口模块的共享执行器接口。
 * @version 0.1
 *
 * @author GPT-6.1 Sol
 * @date 2026-12-08
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <cstddef>

struct z_thread_stack_element;
struct k_work_q;

namespace breeze::serial
{

struct ExecutorConfig
{
	/// 使用 K_THREAD_STACK_DEFINE 分配，生命周期覆盖整个应用。
	z_thread_stack_element* Stack = nullptr;
	/// 使用 K_THREAD_STACK_SIZEOF 获取可用大小，单位 bytes。
	std::size_t StackSize = 0;
	int Priority = 5;
	/// 可选线程名。提供时字符串须有效至 Start 返回。
	const char* Name = nullptr;
};

/**
 * @brief 串口共享执行器，一个实例对应一条专用 work queue 线程。
 * 应用决定各串口绑定哪个执行器，可多口共享，也可单口独占。
 * 构造只初始化队列。启动线程前先连接串口输出。
 * 实例、线程栈和绑定关系在启动前固定，运行期不销毁或迁移。
 */
class Executor
{
public:
	/// 栈指针、大小和优先级合法性在构造时断言。
	explicit Executor(ExecutorConfig config);
	~Executor();
	Executor(const Executor&) = delete;
	Executor(Executor&&) = delete;
	Executor& operator=(const Executor&) = delete;
	Executor& operator=(Executor&&) = delete;

	/// 在启动线程调用一次，应先于该执行器上的 Module::Start。
	void Start();

private:
	friend class Module;
	struct Impl;
	static constexpr std::size_t IMPL_SIZE = 512;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE]{};
	Impl& _impl;

	k_work_q& Queue();
};

} // namespace breeze::serial
