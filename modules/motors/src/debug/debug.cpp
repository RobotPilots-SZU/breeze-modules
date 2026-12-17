#include "debug.hpp"

#include <cerrno>
#include <cstring>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(breeze_motors);

namespace breeze::motors::debug
{
namespace
{
K_MUTEX_DEFINE(registryMutex);
Instance* first = nullptr;
} // namespace

// 调用方持有注册表锁。
Instance* Instance::Find(const char* name)
{
	for (auto* current = first; current; current = current->_next)
	{
		if (std::strcmp(current->_name, name) == 0)
		{
			return current;
		}
	}
	return nullptr;
}

Instance::Instance(const char* name, detail::MotorCore& motor) : _motor(motor)
{
	if (!name || !*name)
	{
		return;
	}
	Guard registry(&registryMutex);
	if (Find(name))
	{
		LOG_ERR("Duplicate motor debug name '%s'", name);
		return;
	}
	k_mutex_init(&_mutex);
	_name = name;
	_next = first;
	first = this;
}

Instance::~Instance()
{
	if (!_name)
	{
		return;
	}
	Guard registry(&registryMutex);
	Guard active(&_mutex);
	for (auto** link = &first; *link; link = &(*link)->_next)
	{
		if (*link == this)
		{
			*link = _next;
			break;
		}
	}
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
	StopVofa(this);
#endif
}

template <typename Operation>
int Instance::WithInstance(const char* name, Operation operation)
{
	Instance* instance;
	std::optional<Guard> active;
	{
		Guard registry(&registryMutex);
		instance = Find(name);
		if (!instance)
		{
			return -ENOENT;
		}
		// 释放注册表锁前取得实例锁，析构也按相同顺序等待。
		active.emplace(&instance->_mutex);
	}
	return operation(*instance);
}

int Instance::GetStatus(const char* name, Status& out)
{
	return WithInstance(name, [&](const Instance& instance) {
		const auto& motor = instance._motor;
		out.Plan = motor.Plan();
		out.SpeedPid = motor.GetPid(PidLoop::Speed);
		out.PositionPid = motor.GetPid(PidLoop::Position);
		out.AppEnabled = instance.AppEnabled();
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
		out.VofaEnabled = IsVofaSelected(instance);
#else
		out.VofaEnabled = false;
#endif
		return 0;
	});
}

int Instance::SetPid(const char* name, PidLoop loop, const PidUpdate& update)
{
	return WithInstance(name, [&](Instance& instance) {
		auto pid = instance._motor.GetPid(loop);
		if (!pid)
		{
			return -ENOTSUP;
		}
		pid->Kp = update.Kp.value_or(pid->Kp);
		pid->Ki = update.Ki.value_or(pid->Ki);
		pid->Kd = update.Kd.value_or(pid->Kd);
		pid->IntegralLimit = update.IntegralLimit.value_or(pid->IntegralLimit);
		pid->IntegralSeparation = update.IntegralSeparation.value_or(pid->IntegralSeparation);
		instance._motor.SetPid(loop, *pid);
		return 0;
	});
}

int Instance::SetAppEnabled(const char* name, bool enabled)
{
	return WithInstance(name, [enabled](Instance& instance) {
		instance._appEnabled = enabled;
		return 0;
	});
}

int Instance::Control(const char* name, const models::MotorControl& command)
{
	return WithInstance(name, [&](Instance& instance) {
		// 在 Shell 边界拦截不支持的模式，避免触发应用入口的断言。
		if (!instance._motor.Plan().Supports(command))
		{
			return -ENOTSUP;
		}
		const int rc = instance._motor.OnControl(command);
		instance.RecordControl(command, ControlSource::Shell, rc);
		return rc;
	});
}

#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
int Instance::StartVofa(const char* name)
{
	// 注册表锁保证切换期间实例有效，选择数据源不需要读取控制状态。
	Guard registry(&registryMutex);
	const auto* instance = Find(name);
	if (!instance)
	{
		return -ENOENT;
	}
	SelectVofa(*instance);
	return 0;
}
#endif

} // namespace breeze::motors::debug
