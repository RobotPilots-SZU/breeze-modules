#pragma once

#include "control_plan.hpp"

#include <breeze/motors/module.hpp>
#include <cstdint>
#include <optional>
#include <zephyr/kernel.h>

namespace breeze::motors::debug
{

/// 由 Module::Impl 持有，注册表不取得所有权。
class Instance;

/// 仅登记显式指定的 DebugName，重名时保留原绑定并返回 -EEXIST。
int Register(const char* name, Instance& instance);
void Unregister(Instance& instance);

enum class PidLoop : std::uint8_t
{
	Speed,
	Position
};

/// 同一次 set 提交的字段。未指定的字段保留原值。
struct PidUpdate
{
	std::optional<float> Kp;
	std::optional<float> Ki;
	std::optional<float> Kd;
	std::optional<float> IntegralLimit;
	std::optional<float> IntegralSeparation;
};

struct Status
{
	detail::ControlPlan Plan;
	std::optional<PidConfig> SpeedPid;
	std::optional<PidConfig> PositionPid;
	bool AppEnabled;
	bool VofaEnabled;
};

/// Shell 按名称访问实例。成功返回 0，失败返回负 errno。
int GetStatus(const char* name, Status& out);

/// 仅更新当前控制路径使用的软件环，重置该环历史，保留控制目标。
int SetPid(const char* name, PidLoop loop, const PidUpdate& update);

/// 默认开启。关闭只屏蔽后续应用指令，重新开启时不回放。
int SetAppEnabled(const char* name, bool enabled);

/// 独立于应用 Ramen topic，与应用指令按实例接收顺序进入同一控制路径。
int Control(const char* name, const models::MotorControl& command);

enum class ControlSource : std::uint8_t
{
	Application,
	Shell
};

#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
/// 单次 Tick 的遥测快照。指令类型决定控制模式，各目标的有无决定目标有效位。
struct Telemetry
{
	models::Seconds<float> Timestamp;
	ControlSource Source;
	std::optional<models::MotorControl> Command; ///< 最近接受的外部指令，独立于软件环的 Target
	std::optional<models::Rpm<float>> PositionPidOutput; ///< 限幅后的目标转速
	std::optional<models::NewtonMeter<float>> SpeedPidOutput; ///< 限幅后的目标扭矩
	models::MotorReport Report;
	bool Online;
	std::uint32_t FeedbackValid; ///< MOTOR_REPORT_VALID_* 掩码
};

/// VOFA+ 默认关闭，同一时刻仅观测一个实例。切换或注销时丢弃旧快照。
int StartVofa(const char* name);
void SelectVofa(Instance& instance);
/// Shell 无条件停止，注销时只停止当前实例的遥测。
void StopVofa(const Instance* owner = nullptr);

/// 控制线程在实例锁下提交快照，发送线程在流锁下取出后再编码并写入 RTT。
void PublishTelemetry(const Instance& instance, const Telemetry& sample);
bool TakeTelemetry(Telemetry& out);
#endif

/// 控制回调仅捕获 Impl 指针，不连接应用的 Ramen topic。
class Instance
{
public:
	using ControlHandler = ramen::Function<int(const models::MotorControl&), sizeof(void*)>;
	using PidHandler = ramen::Function<void(PidLoop, const PidConfig&), sizeof(void*)>;

	Instance(const Module::Config& config, const detail::ControlPlan& plan, ControlHandler control, PidHandler setPid);
	Instance(const Instance&) = delete;
	Instance& operator=(const Instance&) = delete;

	/// 调用方持有实例锁，两路指令按取得锁的顺序处理。
	int Dispatch(const models::MotorControl& command, ControlSource source);

	const char* Name = nullptr;
	Instance* Next = nullptr;
	k_mutex Mutex{};
	Status State{};
	PidHandler ReplacePid;
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
	Telemetry Sample{};
	void Capture(const models::MotorReport& report, bool online, std::uint32_t valid);
#endif

private:
	ControlHandler _control;
};

class Guard
{
public:
	explicit Guard(k_mutex& mutex) : Guard(&mutex) {}
	explicit Guard(std::optional<Instance>& instance) : Guard(instance ? &instance->Mutex : nullptr) {}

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
	explicit Guard(k_mutex* mutex) : _mutex(mutex)
	{
		if (_mutex)
		{
			k_mutex_lock(_mutex, K_FOREVER);
		}
	}

	k_mutex* const _mutex;
};

} // namespace breeze::motors::debug
