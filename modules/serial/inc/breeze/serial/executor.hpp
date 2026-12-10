/**
 * @file executor.hpp
 * @brief
 * @version 0.1
 *
 * @author X-haito (2565975695@qq.com)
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
	/// 可选线程名；非空时字符串也必须保持有效。
	const char* Name = nullptr;
};

/**
 * @brief 串口共享执行器，一个实例对应一条专用 work queue 线程。
 * 应用决定各串口绑定哪个执行器，可多口共享，也可单口独占。
 * 构造不启动线程；先连接所有输出，再调用 Start，最后启动串口。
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

	/// 仅由启动线程调用一次；重复启动属于调用约束错误。
	void Start();

private:
	friend class Module;
	struct Impl;
	static constexpr std::size_t IMPL_SIZE = 512;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE]{};
	Impl& _impl;

	k_work_q& Queue();
	bool IsStarted() const;
};

} // namespace breeze::serial
