#pragma once

#include "control_plan.hpp"

#include <cerrno>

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

	int Position(PositionMethod method, float angle, const Module::Config& config, const motor_config_t* limits)
	{
		if (method == PositionMethod::Native)
			return motor_set_position(_dev, angle);
		if (method == PositionMethod::MitImpedance)
		{
			if (!limits || limits->angle_reference != MOTOR_ANGLE_DEVICE_ZERO)
				return -ENOTSUP;
			if (limits->position_period == 0.0F && (angle < limits->position_min || angle > limits->position_max))
				return -ERANGE;
			motor_impedance_command_t cmd{};
			cmd.position = angle;
			cmd.kp = config.MitPosition->Kp;
			cmd.kd = config.MitPosition->Kd;
			return motor_set_impedance(_dev, &cmd);
		}
		return -ENOTSUP;
	}

private:
	const device* _dev;
};

} // namespace breeze::motors::detail
