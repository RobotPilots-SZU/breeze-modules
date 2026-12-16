#include "debug.hpp"

#include <cerrno>
#include <cstring>
#include <utility>

namespace breeze::motors::debug
{
namespace
{

K_MUTEX_DEFINE(registryMutex);
Instance* first = nullptr;

// 调用方持有注册表锁。只有 Shell 和实例生命周期操作需要查表。
Instance* Find(const char* name)
{
	for (auto* current = first; current; current = current->Next)
	{
		if (std::strcmp(current->Name, name) == 0)
		{
			return current;
		}
	}
	return nullptr;
}

template <typename Operation>
int WithInstance(const char* name, Operation operation)
{
	Instance* instance;
	{
		Guard registry(registryMutex);
		instance = Find(name);
		if (!instance)
		{
			return -ENOENT;
		}
		// 先取得实例锁再释放注册表锁，保证调用期间实例不会析构。
		k_mutex_lock(&instance->Mutex, K_FOREVER);
	}
	const int result = operation(*instance);
	k_mutex_unlock(&instance->Mutex);
	return result;
}

} // namespace

Instance::Instance(
    const Module::Config& config, const detail::ControlPlan& plan, ControlHandler control, PidHandler setPid
)
    : ReplacePid(std::move(setPid)), _control(std::move(control))
{
	k_mutex_init(&Mutex);
	State.Plan = plan;
	State.AppEnabled = true;
	if (plan.Speed == detail::SpeedMethod::SoftwarePid)
	{
		State.SpeedPid = config.SpeedPid;
	}
	if (plan.Position == detail::PositionMethod::ViaSpeed)
	{
		State.PositionPid = config.PositionPid;
	}
}

int Instance::Dispatch(const models::MotorControl& command, ControlSource source)
{
	if (source == ControlSource::Application && !State.AppEnabled)
	{
		return 0;
	}
	// Shell 可以请求当前电机不支持的模式，不能触发应用入口的断言。
	if (source == ControlSource::Shell && !State.Plan.Supports(command))
	{
		return -ENOTSUP;
	}
	const int result = _control(command);
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
	if (result == 0)
	{
		Sample.Command = command;
		Sample.Source = source;
	}
#endif
	return result;
}

int Register(const char* name, Instance& instance)
{
	Guard registry(registryMutex);
	if (Find(name))
	{
		return -EEXIST;
	}
	instance.Name = name;
	instance.Next = first;
	first = &instance;
	return 0;
}

void Unregister(Instance& instance)
{
	Guard registry(registryMutex);
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
	StopVofa(&instance);
#endif
	// 等待已经离开注册表锁的 Shell 操作结束。
	Guard active(instance.Mutex);
	for (auto** link = &first; *link; link = &(*link)->Next)
	{
		if (*link == &instance)
		{
			*link = instance.Next;
			break;
		}
	}
}

int GetStatus(const char* name, Status& out)
{
	return WithInstance(name, [&](Instance& instance) {
		out = instance.State;
		return 0;
	});
}

int SetPid(const char* name, PidLoop loop, const PidUpdate& update)
{
	return WithInstance(name, [&](Instance& instance) {
		auto& pid = loop == PidLoop::Speed ? instance.State.SpeedPid : instance.State.PositionPid;
		if (!pid)
		{
			return -ENOTSUP;
		}
		pid->Kp = update.Kp.value_or(pid->Kp);
		pid->Ki = update.Ki.value_or(pid->Ki);
		pid->Kd = update.Kd.value_or(pid->Kd);
		pid->IntegralLimit = update.IntegralLimit.value_or(pid->IntegralLimit);
		pid->IntegralSeparation = update.IntegralSeparation.value_or(pid->IntegralSeparation);
		instance.ReplacePid(loop, *pid);
		return 0;
	});
}

int SetAppEnabled(const char* name, bool enabled)
{
	return WithInstance(name, [enabled](Instance& instance) {
		instance.State.AppEnabled = enabled;
		return 0;
	});
}

int Control(const char* name, const models::MotorControl& command)
{
	return WithInstance(name, [&](Instance& instance) {
		return instance.Dispatch(command, ControlSource::Shell);
	});
}

#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
int StartVofa(const char* name)
{
	Guard registry(registryMutex);
	auto* instance = Find(name);
	if (!instance)
	{
		return -ENOENT;
	}
	SelectVofa(*instance);
	return 0;
}
#endif

} // namespace breeze::motors::debug
