#pragma once

#include "control_plan.hpp"

#include <cerrno>
#include <cmath>

namespace breeze::motors::detail
{

inline constexpr float DEG_PER_SEC_PER_RPM = 360.0F / 60.0F;

class MotorOutput
{
public:
	explicit MotorOutput(const device* dev) : _dev(dev) {}

	int Torque(TorqueMethod method, float nm)
	{
		if (method == TorqueMethod::Native)
			return motor_set_torque(_dev, nm);
		if (method == TorqueMethod::MitFeedforward)
		{
			motor_impedance_command_t cmd{};
			cmd.torque_ff = nm;
			return motor_set_impedance(_dev, &cmd);
		}
		return -ENOTSUP;
	}

	int Speed(SpeedMethod method, float rpm, const Module::Config& config)
	{
		const float velocity = rpm * DEG_PER_SEC_PER_RPM;
		if (method == SpeedMethod::Native)
			return motor_set_speed(_dev, velocity);
		if (method == SpeedMethod::MitDamping)
		{
			motor_impedance_command_t cmd{};
			cmd.velocity = velocity;
			cmd.kd = *config.MitSpeedKd;
			return motor_set_impedance(_dev, &cmd);
		}
		return -ENOTSUP;
	}

	int Position(PositionMethod method, float angle, const Module::Config& config, const motor_config_t& limits)
	{
		if (method == PositionMethod::Native)
			return motor_set_position(_dev, CommandAngle(angle, limits.position_command));
		if (method == PositionMethod::MitImpedance)
		{
			const float position = CommandAngle(angle, limits.impedance_position);
			if (position < limits.position_min || position > limits.position_max)
				return -ERANGE;
			motor_impedance_command_t cmd{};
			cmd.position = position;
			cmd.kp = config.MitPosition->Kp;
			cmd.kd = config.MitPosition->Kd;
			return motor_set_impedance(_dev, &cmd);
		}
		return -ENOTSUP;
	}

private:
	static float CommandAngle(float angle, const motor_position_domain_t& domain)
	{
		if (domain.kind != MOTOR_POSITION_PERIODIC)
			return angle;

		const float origin = domain.origin_deg;
		const float period = domain.period_deg;
		const float end = origin + period;
		if (angle >= origin && angle < end)
			return angle;

		const float offset = std::fmod(angle - origin, period);
		const float wrapped = origin + (offset < 0.0F ? offset + period : offset);
		// 浮点舍入可能得到区间右端点，它与起点等价。
		return wrapped < end ? wrapped : origin;
	}

	const device* _dev;
};

} // namespace breeze::motors::detail
