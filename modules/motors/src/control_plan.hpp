#pragma once

#include <breeze/motors/module.hpp>
#include <cstdint>
#include <drivers/bldcm/bldcm.h>

namespace breeze::motors::detail
{

enum class TorqueMethod : std::uint8_t
{
	Unsupported,
	Native,
	MitFeedforward
};
enum class SpeedMethod : std::uint8_t
{
	Unsupported,
	Native,
	MitDamping,
	SoftwarePid
};
enum class PositionMethod : std::uint8_t
{
	Unsupported,
	Native,
	MitImpedance,
	ViaSpeed
};

struct ControlPlan
{
	TorqueMethod Torque = TorqueMethod::Unsupported;
	SpeedMethod Speed = SpeedMethod::Unsupported;
	PositionMethod Position = PositionMethod::Unsupported;

	bool Supports(const models::MotorControl& target) const
	{
		if (target.Torque())
		{
			return Torque != TorqueMethod::Unsupported;
		}
		if (target.Speed())
		{
			return Speed != SpeedMethod::Unsupported;
		}
		if (target.Angle())
		{
			return Position != PositionMethod::Unsupported;
		}
		return false;
	}

	bool NeedsSoftwareTick(const models::MotorControl& target) const
	{
		return ((target.Speed() != nullptr) && Speed == SpeedMethod::SoftwarePid) ||
		       ((target.Angle() != nullptr) && Position == PositionMethod::ViaSpeed);
	}
};

// 只在创建实例时选路。反馈是否有效由 tick 判断，不改变路径。
inline ControlPlan MakeControlPlan(std::uint32_t caps, const motor_config_t* driver, const Module::Config& config)
{
	ControlPlan plan{};
	const bool impedance = (caps & MOTOR_CAP_IMPEDANCE) != 0U;

	if (caps & MOTOR_CAP_TORQUE)
	{
		plan.Torque = TorqueMethod::Native;
	}
	else if (impedance)
	{
		plan.Torque = TorqueMethod::MitFeedforward;
	}

	if (caps & MOTOR_CAP_SPEED)
	{
		plan.Speed = SpeedMethod::Native;
	}
	else if (impedance && config.MitSpeedKd)
	{
		plan.Speed = SpeedMethod::MitDamping;
	}
	else if (config.SpeedPid && plan.Torque != TorqueMethod::Unsupported)
	{
		plan.Speed = SpeedMethod::SoftwarePid;
	}

	if ((caps & MOTOR_CAP_POSITION) && driver && driver->position_command.kind != MOTOR_POSITION_UNAVAILABLE)
	{
		plan.Position = PositionMethod::Native;
	}
	else if (impedance && config.MitPosition && driver && driver->impedance_position.kind != MOTOR_POSITION_UNAVAILABLE)
	{
		plan.Position = PositionMethod::MitImpedance;
	}
	else if (config.PositionPid && plan.Speed != SpeedMethod::Unsupported)
	{
		plan.Position = PositionMethod::ViaSpeed;
	}

	return plan;
}

} // namespace breeze::motors::detail
