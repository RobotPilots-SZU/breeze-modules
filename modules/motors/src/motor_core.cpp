#include "motor_core.hpp"

#include <algorithm>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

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
	if (_unrecoverable)
	{
		return -ENODEV;
	}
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

/**
 * @brief 主动处理错误状态, 发现不可恢复错误(比如CAN线掉了)
 * 
 */
void MotorCore::HandleFaultState()
{
	if (!_online)
	{
		_angleUnwrapper.Reset();
		if (!_faultActionDone)
		{
			Reset();
			_faultActionDone = true;
		}
		_unrecoverable = true;
		_faultRetryCount = 0;
		_lastRecoveryMs = 0;
		return;
	}

	if (!_fault)
	{
		_unrecoverable = false;
		_faultActionDone = false;
		_faultRetryCount = 0;
		_lastRecoveryMs = 0;
		return;
	}

	if (!_faultActionDone)
	{
		Reset();
	}

	switch (_settings.Fault)
	{
	case FaultPolicy::ResetOnly:
		_faultActionDone = true;
		_unrecoverable = true;
		return;

	case FaultPolicy::ZeroTorque:
		if (!_faultActionDone)
		{
			(void)_output.Torque(_plan.Torque, 0.0F);
			_faultActionDone = true;
		}
		_unrecoverable = true;
		return;

	case FaultPolicy::Disable:
		if (!_faultActionDone)
		{
			(void)motor_disable(_dev);
			_faultActionDone = true;
		}
		_unrecoverable = true;
		return;

	case FaultPolicy::IgnoreAndReenable:
	default:
	{
		constexpr std::uint8_t MAX_FAULT_RETRIES = 3;
		constexpr std::int64_t RECOVERY_INTERVAL_MS = 50;
		_faultActionDone = true;
		if (_unrecoverable)
		{
			return;
		}
		const auto nowMs = k_uptime_get();
		if (_faultRetryCount > 0 && (nowMs - _lastRecoveryMs) < RECOVERY_INTERVAL_MS)
		{
			return;
		}
		if (_faultRetryCount >= MAX_FAULT_RETRIES)
		{
			LOG_ERR("%s: fault 0x%x unrecoverable after %u retries", _dev->name, _faultCode, _faultRetryCount);
			_unrecoverable = true;
			return;
		}
		const int clearRc = motor_clear_error(_dev);
		const int enableRc = motor_enable(_dev);
		_lastRecoveryMs = nowMs;
		++_faultRetryCount;
		if ((clearRc == -ENOSYS || clearRc == -ENOTSUP) && (enableRc == -ENOSYS || enableRc == -ENOTSUP))
		{
			LOG_ERR("%s: fault 0x%x unrecoverable (recovery unsupported)", _dev->name, _faultCode);
			_unrecoverable = true;
		}
		return;
	}
	}
}

void MotorCore::RefreshFeedback()
{
	motor_status_t status{};
	motor_get_status(_dev, &status);
	_online = status.online;
	_fault = status.fault;
	_faultCode = status.fault_code;

	motor_report_t raw{};
	if (_online)
	{
		motor_get_report(_dev, &raw);
	}
	_valid = raw.valid_mask;
	_report = {};

	HandleFaultState();

	if (!_online)
	{
		return;
	}
	if (_valid & MOTOR_REPORT_VALID_ANGLE)
	{
		_report.Angle.Value = raw.angle;
	}
	else if ((_valid & MOTOR_REPORT_VALID_NATIVE_ANGLE) && _limits)
	{
		float unwrapped = 0.0F;
		bool epochReset = false;
		if (_angleUnwrapper.Update(raw.native_angle, _limits->encoder_period_deg, raw.angle_sample, unwrapped,
		                           epochReset))
		{
			_report.Angle.Value = unwrapped;
			_valid |= MOTOR_REPORT_VALID_ANGLE;
			if (epochReset)
			{
				_positionPid.Reset();
				_lastTick.reset();
			}
		}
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
	return (Available() && !_fault && _plan.NeedsSoftwareTick(_target)) ? StepSoftwareControl() : StepResult{};
}

} // namespace breeze::motors::detail
