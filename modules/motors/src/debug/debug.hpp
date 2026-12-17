#pragma once

#include "motor_core.hpp"

#include <zephyr/kernel.h>

namespace breeze::motors::debug
{

using detail::PidLoop;

struct PidUpdate
{
	std::optional<float> Kp;
	std::optional<float> Ki;
	std::optional<float> Kd;
	std::optional<float> IntegralLimit;
	std::optional<float> IntegralSeparation;
};

/// 仅供 show 在锁外打印的快照。
struct Status
{
	detail::ControlPlan Plan;
	std::optional<PidConfig> SpeedPid;
	std::optional<PidConfig> PositionPid;
	bool AppEnabled;
	bool VofaEnabled;
};

enum class ControlSource : std::uint8_t
{
	Application,
	Shell
};

class Guard
{
public:
	explicit Guard(k_mutex* mutex) : _mutex(mutex)
	{
		if (_mutex)
		{
			k_mutex_lock(_mutex, K_FOREVER);
		}
	}
	~Guard()
	{
		if (_mutex)
		{
			k_mutex_unlock(_mutex);
		}
	}
	Guard(const Guard&) = delete;
	Guard& operator=(const Guard&) = delete;

private:
	k_mutex* const _mutex;
};

/// 与控制核心同寿命，只有成功登记名称的实例使用互斥锁。
class Instance
{
public:
	Instance(const char* name, detail::MotorCore& motor);
	~Instance();
	Instance(const Instance&) = delete;
	Instance& operator=(const Instance&) = delete;

	k_mutex* Mutex() { return _name ? &_mutex : nullptr; }
	bool AppEnabled() const { return _appEnabled; }

	// 控制和调参只在查找阶段持有注册表锁，实际操作由实例锁保护。
	static int GetStatus(const char* name, Status& out);
	static int SetPid(const char* name, PidLoop loop, const PidUpdate& update);
	static int SetAppEnabled(const char* name, bool enabled);
	static int Control(const char* name, const models::MotorControl& command);

#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
	static int StartVofa(const char* name);
	void RecordControl(const models::MotorControl& command, ControlSource source, int rc);
	void ClearControl() { _command.reset(); }
	void Capture(const detail::StepResult& result);
#else
	void RecordControl(const models::MotorControl&, ControlSource, int) {}
	void ClearControl() {}
	void Capture(const detail::StepResult&) {}
#endif

private:
	static Instance* Find(const char* name);
	template <typename Operation>
	static int WithInstance(const char* name, Operation operation);

	detail::MotorCore& _motor;
	const char* _name = nullptr;
	Instance* _next = nullptr;
	k_mutex _mutex{};
	bool _appEnabled = true;

#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
	std::optional<models::MotorControl> _command;
	ControlSource _source{};
#endif
};

#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
void SelectVofa(const Instance& instance);
bool IsVofaSelected(const Instance& instance);
void StopVofa(const Instance* owner = nullptr);
#endif

} // namespace breeze::motors::debug
