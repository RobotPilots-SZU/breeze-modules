#pragma once

#include "control_plan.hpp"

#include <breeze/motors/module.hpp>
#include <cstdint>
#include <optional>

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
void StopVofa();

/// 控制线程只提交快照，发送线程取出快照后再编码并写入 RTT。
void PublishTelemetry(const Instance& instance, const Telemetry& sample);
bool TakeTelemetry(Telemetry& out);

} // namespace breeze::motors::debug
