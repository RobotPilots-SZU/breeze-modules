#include <breeze/motors/module.hpp>

#include "breeze/models/unit.hpp"
#include "motor_output.hpp"

#include <algorithm>
#include <cassert>
#include <new>
#include <robotpilots/algorithm/pid.hpp>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/__assert.h>

namespace breeze::motors
{

LOG_MODULE_REGISTER(breeze_motors);

using Pid = robotpilots::algorithm::Pid<float>;

static Pid MakePid(const std::optional<PidConfig>& settings)
{
	const auto cfg = settings.value_or(PidConfig{});
	return Pid({cfg.Kp, cfg.Ki, cfg.Kd, cfg.IntegralLimit, cfg.IntegralSeparation});
}

struct Module::Impl
{
	// NOLINTBEGIN(readability-identifier-naming)
	const device* Dev;
	const Config Settings;
	const detail::ControlPlan Plan;
	const motor_config_t* Limits;
	// NOLINTEND(readability-identifier-naming)

	/**
	 * @brief 控制目标指令. 借助驱动的保持性质
	 * 
	 */
	models::MotorControl Target= models::NewtonMeter<float>{ 0 };

	models::MotorReport Report{};
	bool Online = false;
	std::uint32_t Valid = 0;
	detail::MotorOutput Output;
	Pid SpeedPid, PositionPid;
	std::optional<int64_t> LastTick;

	Impl(const device* dev, const Config& config, std::uint32_t caps)
	    : Dev(dev),
	      Settings(config),
	      Plan(detail::MakeControlPlan(caps, Settings)),
	      Limits(motor_get_config(dev)),
	      Output(dev),
	      SpeedPid(MakePid(config.SpeedPid)),
	      PositionPid(MakePid(config.PositionPid))
	{}

	void Reset()
	{
		Target = models::NewtonMeter<float>{ 0 };
		SpeedPid.Reset();
		PositionPid.Reset();
		LastTick.reset();
	}

	void CheckWrite(int rc)
	{
		if (rc == 0)
		{
			return;
		}
		LOG_ERR("%s: control failed (%d)", Dev->name, rc);
		Reset();
	}

	void OnControl(const models::MotorControl& command)
	{
		const bool supported = Plan.Supports(command);
		__ASSERT(supported, "Motor target unsupported by this instance");
		if (!supported)
		{
			return;
		}
		if (Plan.NeedsSoftwareTick(command))
		{
			if (Target.index() != command.index())
			{
				Reset();
				LastTick = k_uptime_ticks();
			}
			Target = command;
			return;
		}
		Target = models::NewtonMeter<float>{0};
		if (const auto* torque = command.Torque())
		{
			CheckWrite(Output.Torque(Plan.Torque, torque->Value));
		}
		else if (const auto* speed = command.Speed())
		{
			CheckWrite(Output.Speed(Plan.Speed, speed->Value, Settings));
		}
		else
		{
			CheckWrite(Output.Position(Plan.Position, command.Angle()->Value, Settings, Limits));
		}
	}

	void RefreshFeedback()
	{
		Online = motor_is_online(Dev) > 0;
		motor_report_t raw{};
		if (Online)
		{
			motor_get_report(Dev, &raw);
		}
		Valid = raw.valid_mask;
		Report = {};
		if (Valid & MOTOR_REPORT_VALID_ANGLE)
		{
			Report.Angle.Value = raw.angle;
		}
		if (Valid & MOTOR_REPORT_VALID_SPEED)
		{
			Report.Speed.Value = raw.speed / detail::DEG_PER_SEC_PER_RPM;
		}
		if (Valid & MOTOR_REPORT_VALID_TORQUE)
		{
			Report.Torque.Value = raw.torque;
		}
		if (Valid & MOTOR_REPORT_VALID_TEMPERATURE)
		{
			Report.Temperature.Value = raw.temp;
		}
	}

	void StepSoftwareControl()
	{
		const auto* angle = Target.Angle();
		const bool speedLoop = Plan.Speed == detail::SpeedMethod::SoftwarePid;
		if (!Limits)
		{
			CheckWrite(-ENOTSUP);
			return;
		}
		if ((angle && !(Valid & MOTOR_REPORT_VALID_ANGLE)) || (speedLoop && !(Valid & MOTOR_REPORT_VALID_SPEED)))
		{
			Reset();
			return;
		}

		const auto now = k_uptime_ticks();
		const auto elapsed = now - LastTick.value_or(now);
		LastTick = now;
		if (elapsed == 0)
		{
			return;
		}
		const float dt = static_cast<float>(elapsed) / CONFIG_SYS_CLOCK_TICKS_PER_SEC;
		float error = angle ? angle->Value - Report.Angle.Value : 0.0F;
		if (angle && Limits->position_period > 0.0F)
			error = motor_wrap_phase(error, -Limits->position_period / 2, Limits->position_period);
		const float rpm =
		    angle ? std::clamp(
				PositionPid.Update(error, dt),
		                Limits->speed_min / detail::DEG_PER_SEC_PER_RPM, Limits->speed_max / detail::DEG_PER_SEC_PER_RPM
		            )
			      : Target.Speed()->Value;
		if (speedLoop)
		{
			const float nm = SpeedPid.Update(rpm - Report.Speed.Value, dt);
			CheckWrite(Output.Torque(Plan.Torque, std::clamp(nm, Limits->torque_min, Limits->torque_max)));
		}
		else
		{
			CheckWrite(Output.Speed(Plan.Speed, rpm, Settings));
		}
	}

	void OnTick()
	{
		RefreshFeedback();
		if (Plan.NeedsSoftwareTick(Target)) StepSoftwareControl();
	}
};

// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
Module::Module(const device* dev, const Config& config)
    : InControl([this](const models::MotorControl& command) { P()->OnControl(command); }),
      InTick([this] { P()->OnTick(); }),
      OutReport([this](auto& out) { out = P()->Report; }),
      OutOnline([this](bool& out) { out = P()->Online; })
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(std::max_align_t));
	__ASSERT(dev != nullptr && device_is_ready(dev), "Motor device is not ready");
	::new (_storage) Impl(dev, config, motor_get_capabilities(dev));
}
void Module::Reset() { P()->Reset(); }

Module::~Module() { P()->~Impl(); }

Module::Impl* Module::P() { return std::launder(reinterpret_cast<Impl*>(_storage)); }

} // namespace breeze::motors
