#include "motor_core.hpp"

#include <algorithm>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <breeze/models/tuning.hpp>

LOG_MODULE_REGISTER(breeze_motors);

namespace breeze::motors::detail
{

static robotpilots::algorithm::Pid<float> MakePid(const PidConfig& cfg)
{
	return robotpilots::algorithm::Pid<float>({cfg.Kp, cfg.Ki, cfg.Kd, cfg.IntegralLimit, cfg.IntegralSeparation});
}

MotorCore::MotorCore(const device* dev, const Module::Config& config)
    : _dev(dev),
      _settings(config),
      _limits(motor_get_config(dev)),
      _plan(MakeControlPlan(motor_get_capabilities(dev), _limits, config)),
      _output(dev),
      _speedPid(MakePid(config.SpeedPid.value_or(PidConfig{}))),
      _positionPid(MakePid(config.PositionPid.value_or(PidConfig{})))
{}

std::optional<PidConfig> MotorCore::GetPid(PidLoop loop) const
{
	if (loop == PidLoop::Speed)
	{
		return _plan.Speed == SpeedMethod::SoftwarePid ? _settings.SpeedPid : std::nullopt;
	}
	return _plan.Position == PositionMethod::ViaSpeed ? _settings.PositionPid : std::nullopt;
}

void MotorCore::SetPid(PidLoop loop, const PidConfig& config)
{
	const bool speed = loop == PidLoop::Speed;
	auto& settings = speed ? _settings.SpeedPid : _settings.PositionPid;
	auto& controller = speed ? _speedPid : _positionPid;
	settings = config;
	controller = MakePid(config);
}

void MotorCore::Reset()
{
	_target = models::NewtonMeter<float>{0};
	_speedPid.Reset();
	_positionPid.Reset();
	_lastTick.reset();
}

int MotorCore::CheckWrite(int rc)
{
	if (rc != 0)
	{
		LOG_ERR("%s: control failed (%d)", _dev->name, rc);
		Reset();
	}
	return rc;
}

int MotorCore::OnControl(const models::MotorControl& command)
{
	const bool supported = _plan.Supports(command);
	__ASSERT(supported, "Motor target unsupported by this instance");
	if (!supported)
	{
		return -ENOTSUP;
	}
	if (_plan.NeedsSoftwareTick(command))
	{
		if (_target.index() != command.index())
		{
			Reset();
			_lastTick = k_uptime_ticks();
		}
		_target = command;
		return 0;
	}
	_target = models::NewtonMeter<float>{0};
	if (const auto* torque = command.Torque())
	{
		return CheckWrite(_output.Torque(_plan.Torque, torque->Value));
	}
	if (const auto* speed = command.Speed())
	{
		return CheckWrite(_output.Speed(_plan.Speed, speed->Value, _settings));
	}
	return CheckWrite(_output.Position(_plan.Position, command.Angle()->Value, _settings, *_limits));
}

void MotorCore::RefreshFeedback()
{
	_online = motor_is_online(_dev) > 0;
	motor_report_t raw{};
	if (_online)
	{
		motor_get_report(_dev, &raw);
	}
	_valid = raw.valid_mask;
	_report = {};
	if (_valid & MOTOR_REPORT_VALID_ANGLE)
	{
		_report.Angle.Value = raw.angle;
	}
	if (_valid & MOTOR_REPORT_VALID_SPEED)
	{
		_report.Speed.Value = raw.speed / DEG_PER_SEC_PER_RPM;
	}
	if (_valid & MOTOR_REPORT_VALID_TORQUE)
	{
		_report.Torque.Value = raw.torque;
	}
	if (_valid & MOTOR_REPORT_VALID_TEMPERATURE)
	{
		_report.Temperature.Value = raw.temp;
	}
}

StepResult MotorCore::StepSoftwareControl()
{
	const auto* angle = _target.Angle();
	const bool speedLoop = _plan.Speed == SpeedMethod::SoftwarePid;
	if (!_limits)
	{
		CheckWrite(-ENOTSUP);
		return {.Reset = true};
	}
	if ((angle && !(_valid & MOTOR_REPORT_VALID_ANGLE)) || (speedLoop && !(_valid & MOTOR_REPORT_VALID_SPEED)))
	{
		Reset();
		return {.Reset = true};
	}

	const auto now = k_uptime_ticks();
	const auto elapsed = now - _lastTick.value_or(now);
	_lastTick = now;
	if (elapsed == 0)
	{
		return {};
	}
	const float dt = static_cast<float>(elapsed) / CONFIG_SYS_CLOCK_TICKS_PER_SEC;
	StepResult result{};
	float rpm;
	if (angle)
	{
		rpm = std::clamp(
		    _positionPid.Update(angle->Value - _report.Angle.Value, dt),
		    _limits->speed_min / DEG_PER_SEC_PER_RPM, _limits->speed_max / DEG_PER_SEC_PER_RPM
		);
		result.PositionOutput = models::Rpm<float>{rpm};
	}
	else
	{
		rpm = _target.Speed()->Value;
	}

	int rc;
	if (speedLoop)
	{
		const float nm =
		    std::clamp(_speedPid.Update(rpm - _report.Speed.Value, dt), _limits->torque_min, _limits->torque_max);
		result.SpeedOutput = models::NewtonMeter<float>{nm};
		rc = _output.Torque(_plan.Torque, nm);
	}
	else
	{
		rc = _output.Speed(_plan.Speed, rpm, _settings);
	}
	return CheckWrite(rc) == 0 ? result : StepResult{.Reset = true};
}

StepResult MotorCore::OnTick()
{
	RefreshFeedback();
	return _plan.NeedsSoftwareTick(_target) ? StepSoftwareControl() : StepResult{};
}

} // namespace breeze::motors::detail
