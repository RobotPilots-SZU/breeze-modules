#include <breeze/gimbal/detail/control_cycle.hpp>
#include <breeze/gimbal/yaw1_pitch1_pid.hpp>
#include <breeze/models/unit.hpp>
#include <cassert>
#include <etl/algorithm.h>
#include <limits>
#include <new>
#include <robotpilots/algorithm/math.hpp>
#include <robotpilots/algorithm/pid.hpp>
#include <zephyr/kernel.h>

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
#include <breeze/gimbal/debug.hpp>
#endif

namespace
{
using namespace breeze::gimbal;
using robotpilots::algorithm::Deadband;
using robotpilots::algorithm::Pid;
using robotpilots::algorithm::WrapError;
using Mode = breeze::models::GimbalControlMode;
constexpr float PERIOD = 360.0F;

constexpr Pid<float>::Config MkPidConf(PidParam param)
{
	return {
	    .Kp = param.Kp,
	    .Ki = param.Ki,
	    .Kd = param.Kd,
	    .IntegralLimit = param.LimitI > 0.0F ? param.LimitI : std::numeric_limits<float>::max(),
	    .IntegralSeparation = param.InteralSeperation
	};
}

constexpr float Limit(float value, float bound) { return bound > 0.0F ? etl::clamp(value, -bound, bound) : value; }

struct AxisFeedback
{
	float Angle, Speed;
};

struct Feedback
{
	AxisFeedback Yaw, Pitch;
};

class MotorController
{
public:
	MotorController(MotorParam& param)
	    : _angleController(MkPidConf(param.Angle)),
	      _speedController(MkPidConf(param.Speed)),
	      _param(param)
	{}

	detail::AxisSample Update(detail::AxisTarget target, AxisFeedback feedback, float delta)
	{
		assert(delta > 0.0F);
		const auto directSpeed = IS_ENABLED(CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT) &&
		                         target.Source == detail::InputSource::Speed;
		float angleError = 0.0F;
		auto speed = target.Value;
		if (!directSpeed)
		{
			angleError = Deadband(WrapError(target.Value - feedback.Angle, PERIOD), _param.Angle.InputDeadband);
			speed = _angleController.Update(angleError, delta);
		}
		const auto targetSpeed = Limit(speed, _param.Angle.MaxOutput);
		const auto speedError = Deadband(targetSpeed - feedback.Speed, _param.Speed.InputDeadband);
		return {
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
		    .Target = target,
		    .FeedbackAngle = feedback.Angle,
		    .AngleError = angleError,
		    .TargetSpeed = targetSpeed,
		    .FeedbackSpeed = feedback.Speed,
		    .SpeedError = speedError,
#endif
		    .Torque = Limit(_speedController.Update(speedError, delta), _param.Speed.MaxOutput),
		};
	}

	void Reconfigure(const MotorParam& param)
	{
		ReconfigureLoop(_angleController, _param.Angle, param.Angle);
		ReconfigureLoop(_speedController, _param.Speed, param.Speed);
	}

	void Reset()
	{
		_angleController.Reset();
		_speedController.Reset();
	}

private:
	static void ReconfigureLoop(Pid<float>& controller, PidParam& current, const PidParam& next)
	{
		if (current != next)
		{
			controller = Pid<float>{MkPidConf(next)};
			current = next;
		}
	}

	Pid<float> _angleController;
	Pid<float> _speedController;
	MotorParam& _param;
};

struct ModedMotorControllers
{
	ModedMotorControllers(ModedMotorParam& param)
	    : Gyro(param.Gyro),
	      Mechanical(param.Mechanical)
	{}
	MotorController Gyro;
	MotorController Mechanical;
	MotorController& For(Mode mode) { return mode == Mode::Gyro ? Gyro : Mechanical; }

	void Reconfigure(const ModedMotorParam& param)
	{
		Gyro.Reconfigure(param.Gyro);
		Mechanical.Reconfigure(param.Mechanical);
	}

	void Reset()
	{
		Gyro.Reset();
		Mechanical.Reset();
	}
};
} // namespace

namespace breeze::gimbal
{
struct Yaw1Pitch1PidModule::Impl
{
	Yaw1Pitch1PidModule& Self;
	Param Parameters;
	ModedMotorControllers YawControllers;
	ModedMotorControllers PitchControllers;
	Mode ModeCache = Mode::None;
	std::int64_t LastTime = 0;
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
	Debug* Debugger = nullptr;
#endif

	Impl(Yaw1Pitch1PidModule& self, const Param& param)
	    : Self(self),
	      Parameters(param),
	      YawControllers(Parameters.Yaw),
	      PitchControllers(Parameters.Pitch)
	{}

	void CheckMode(Mode mode)
	{
		if (mode != ModeCache)
		{
			YawControllers.Reset();
			PitchControllers.Reset();
			ModeCache = mode;
		}
	}

	Feedback ReadFeedback(Mode mode)
	{
		if (mode == Mode::Gyro)
		{
			const auto imu = *Self.InHeadImu;
			return {{imu.Yaw.Value, imu.YawRate.Value}, {imu.Pitch.Value, imu.PitchRate.Value}};
		}
		const auto yaw = *Self.InYawMotor;
		const auto pitch = *Self.InPitchMotor;
		constexpr float RPM_TO_DEGREES_PER_SECOND = 6.0F;
		return {{yaw.Angle.Value, yaw.Speed.Value * RPM_TO_DEGREES_PER_SECOND},
		        {pitch.Angle.Value, pitch.Speed.Value * RPM_TO_DEGREES_PER_SECOND}};
	}

	detail::ControlCycle RunCycle(Mode mode, const detail::Targets& target)
	{
		if (mode == Mode::None)
		{
			// TODO: 改为电机失能输出, 而非发0扭矩
			return {};
		}
		const auto feedback = ReadFeedback(mode);
		const auto delta = static_cast<float>(k_uptime_delta(&LastTime)) / 1000.0F;
		return {
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
		    .DeltaSeconds = delta,
#endif
		    .Yaw = YawControllers.For(mode).Update(target.Yaw, feedback.Yaw, delta),
		    .Pitch = PitchControllers.For(mode).Update(target.Pitch, feedback.Pitch, delta),
		};
	}

	void Output(const detail::ControlCycle& cycle)
	{
		Self.OutYawMotor(models::NewtonMeter<float>{cycle.Yaw.Torque});
		Self.OutPitchMotor(models::NewtonMeter<float>{cycle.Pitch.Torque});
	}

	void Update(const models::Posture& target)
	{
		const auto inputMode = *Self.InControlMode;
		const auto mode = inputMode == Mode::Gyro || inputMode == Mode::Mechanical ? inputMode : Mode::None;
		CheckMode(mode);
		detail::Targets targets{};
		if (mode != Mode::None)
		{
			targets = {{target.Yaw.Value}, {target.Pitch.Value}};
		}
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
		if (Debugger != nullptr)
		{
			RunDebugCycle(mode, targets);
			return;
		}
#endif
		Output(RunCycle(mode, targets));
	}

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
	void RunDebugCycle(Mode mode, const detail::Targets& targets)
	{
		const auto requests = Debugger->Prepare(mode, targets);
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
		if (requests.Parameters)
		{
			YawControllers.Reconfigure(requests.Parameters->Yaw);
			PitchControllers.Reconfigure(requests.Parameters->Pitch);
		}
#endif
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT
		if (requests.ResetYaw)
		{
			YawControllers.For(mode).Reset();
		}
		if (requests.ResetPitch)
		{
			PitchControllers.For(mode).Reset();
		}
#endif
		const auto cycle = RunCycle(mode, requests.Targets);
		const auto timestamp = mode == Mode::None ? k_uptime_get() : LastTime;
		Output(cycle);
		Debugger->Record(mode, timestamp, cycle, requests.ParamRevision);
	}
#endif

	void Start() { LastTime = k_uptime_get(); }
	void Reset()
	{
		YawControllers.Reset();
		PitchControllers.Reset();
		LastTime = k_uptime_get();
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
		if (Debugger != nullptr)
		{
			Debugger->ResetInputs();
		}
#endif
	}
};

// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
Yaw1Pitch1PidModule::Yaw1Pitch1PidModule(Param param)
    : InMachTarget([this](const models::Posture& target) { _impl.Update(target); }),
      _impl(*new (_storage) Impl{*this, param})
{
	static_assert(sizeof(Impl) <= IMPL_SIZE, "Impl storage size is smaller than Impl type");
	static_assert(alignof(Impl) <= alignof(std::max_align_t), "Impl storage alignment is insufficient");
}

Yaw1Pitch1PidModule::~Yaw1Pitch1PidModule() { _impl.~Impl(); }
void Yaw1Pitch1PidModule::Start() { _impl.Start(); }
void Yaw1Pitch1PidModule::Reset() { _impl.Reset(); }

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
void Yaw1Pitch1PidModule::AttachDebug(Debug& debug)
{
	debug.Initialize(_impl.Parameters);
	_impl.Debugger = &debug;
}
#endif
} // namespace breeze::gimbal
