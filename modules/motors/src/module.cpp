#include <breeze/motors/module.hpp>

#include "breeze/models/unit.hpp"
#include "motor_output.hpp"
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
#include "debug/debug.hpp"
#endif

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
	const motor_config_t* Limits;
	const detail::ControlPlan Plan;
	// NOLINTEND(readability-identifier-naming)

	// 仅保留需要软件环持续计算的指令，直接输出由驱动保持。
	models::MotorControl Target = models::NewtonMeter<float>{0};

	models::MotorReport Report{};
	bool Online = false;
	std::uint32_t Valid = 0;
	detail::MotorOutput Output;
	Pid SpeedPid, PositionPid;
	std::optional<int64_t> LastTick;
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
	std::optional<debug::Instance> Debug;
#endif

	Impl(const device* dev, const Config& config, std::uint32_t caps)
	    : Dev(dev),
	      Settings(config),
	      Limits(motor_get_config(dev)),
	      Plan(detail::MakeControlPlan(caps, Limits, Settings)),
	      Output(dev),
	      SpeedPid(MakePid(config.SpeedPid)),
	      PositionPid(MakePid(config.PositionPid))
	{}

#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
	void AttachDebug()
	{
		const char* name = Settings.DebugName;
		if (!name || !*name)
		{
			return;
		}
		Debug.emplace(
		    Settings, Plan, [this](const models::MotorControl& command) { return OnControl(command); },
		    [this](debug::PidLoop loop, const PidConfig& pid) {
			    auto& controller = loop == debug::PidLoop::Speed ? SpeedPid : PositionPid;
			    controller = MakePid(pid);
		    }
		);
		if (debug::Register(name, *Debug) != 0)
		{
			LOG_ERR("%s: duplicate motor debug name '%s'", Dev->name, name);
			Debug.reset();
		}
	}
#endif

	void Reset()
	{
		Target = models::NewtonMeter<float>{0};
		SpeedPid.Reset();
		PositionPid.Reset();
		LastTick.reset();
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
		if (Debug)
		{
			Debug->Sample = {};
		}
#endif
	}

	int CheckWrite(int rc)
	{
		if (rc != 0)
		{
			LOG_ERR("%s: control failed (%d)", Dev->name, rc);
			Reset();
		}
		return rc;
	}

	int OnControl(const models::MotorControl& command)
	{
		const bool supported = Plan.Supports(command);
		__ASSERT(supported, "Motor target unsupported by this instance");
		if (!supported)
		{
			return -ENOTSUP;
		}
		if (Plan.NeedsSoftwareTick(command))
		{
			if (Target.index() != command.index())
			{
				Reset();
				LastTick = k_uptime_ticks();
			}
			Target = command;
			return 0;
		}
		Target = models::NewtonMeter<float>{0};
		if (const auto* torque = command.Torque())
		{
			return CheckWrite(Output.Torque(Plan.Torque, torque->Value));
		}
		if (const auto* speed = command.Speed())
		{
			return CheckWrite(Output.Speed(Plan.Speed, speed->Value, Settings));
		}
		return CheckWrite(Output.Position(Plan.Position, command.Angle()->Value, Settings, *Limits));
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
		const float rpm =
		    angle ? std::clamp(
		                PositionPid.Update(angle->Value - Report.Angle.Value, dt),
		                Limits->speed_min / detail::DEG_PER_SEC_PER_RPM, Limits->speed_max / detail::DEG_PER_SEC_PER_RPM
		            )
			      : Target.Speed()->Value;
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
		if (Debug && Debug->State.VofaEnabled && angle)
		{
			Debug->Sample.PositionPidOutput = models::Rpm<float>{rpm};
		}
#endif
		if (speedLoop)
		{
			const float nm =
			    std::clamp(SpeedPid.Update(rpm - Report.Speed.Value, dt), Limits->torque_min, Limits->torque_max);
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
			if (Debug && Debug->State.VofaEnabled)
			{
				Debug->Sample.SpeedPidOutput = models::NewtonMeter<float>{nm};
			}
#endif
			CheckWrite(Output.Torque(Plan.Torque, nm));
		}
		else
		{
			CheckWrite(Output.Speed(Plan.Speed, rpm, Settings));
		}
	}

	void OnTick()
	{
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
		debug::Guard guard(Debug);
#endif
		RefreshFeedback();
		if (Plan.NeedsSoftwareTick(Target))
		{
			StepSoftwareControl();
		}
#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
		if (Debug && Debug->State.VofaEnabled)
		{
			Debug->Capture(Report, Online, Valid);
		}
#endif
	}
};

// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
Module::Module(const device* dev, const Config& config)
    : InControl([this](const models::MotorControl& command) {
	      auto* impl = P();
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
	      if (impl->Debug)
	      {
		      debug::Guard guard(impl->Debug->Mutex);
		      impl->Debug->Dispatch(command, debug::ControlSource::Application);
		      return;
	      }
#endif
	      impl->OnControl(command);
      }),
      InTick([this] { P()->OnTick(); }),
      OutReport([this](auto& out) {
	      auto* impl = P();
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
	      debug::Guard guard(impl->Debug);
#endif
	      out = impl->Report;
      }),
      OutOnline([this](bool& out) {
	      auto* impl = P();
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
	      debug::Guard guard(impl->Debug);
#endif
	      out = impl->Online;
      })
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(std::max_align_t));
	__ASSERT(dev != nullptr && device_is_ready(dev), "Motor device is not ready");
	::new (_storage) Impl(dev, config, motor_get_capabilities(dev));
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
	P()->AttachDebug();
#endif
}

void Module::Reset()
{
	auto* impl = P();
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
	debug::Guard guard(impl->Debug);
#endif
	impl->Reset();
}

Module::~Module()
{
	auto* impl = P();
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
	if (impl->Debug)
	{
		debug::Unregister(*impl->Debug);
	}
#endif
	impl->~Impl();
}

Module::Impl* Module::P() { return std::launder(reinterpret_cast<Impl*>(_storage)); }

} // namespace breeze::motors
