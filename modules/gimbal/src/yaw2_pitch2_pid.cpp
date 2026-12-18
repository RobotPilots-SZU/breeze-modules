#include <breeze/gimbal/yaw2_pitch2_pid.hpp>
#include <etl/algorithm.h>
#include <limits>
#include <new>
#include <robotpilots/algorithm/math.hpp>
#include <robotpilots/algorithm/pid.hpp>
#include <zephyr/kernel.h>

namespace
{
using namespace breeze::gimbal;
using namespace robotpilots::algorithm;
constexpr float PERIOD = 360.0F;
// 命令缓存锁等待上限(ms)，临界区只有一次结构体拷贝，1ms 足够
constexpr std::int32_t CMD_LOCK_TIMEOUT_MS = 1;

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

class MotorController
{
public:
	MotorController(MotorParam& param)
	    : _angleController(MkPidConf(param.Angle)),
	      _speedController(MkPidConf(param.Speed)),
	      _param(param)
	{}

	float Update(float targetAngle, float currentAngle, float currentSpeed, float delta)
	{
		assert(delta > 0.0F);
		auto angleError = Deadband(WrapError(targetAngle - currentAngle, PERIOD), _param.Angle.InputDeadband);
		_param.Angle.Error = angleError;
		const auto targetSpeed = Limit(_angleController.Update(angleError, delta), _param.Angle.MaxOutput);
		const auto speedError = Deadband(targetSpeed - currentSpeed, _param.Speed.InputDeadband);
		_param.Speed.Error = speedError;
		return Limit(_speedController.Update(speedError, delta), _param.Speed.MaxOutput);
	}

	void Reset()
	{
		_angleController.Reset();
		_speedController.Reset();
	}
private:
	Pid<float> _angleController;
	Pid<float> _speedController;
	MotorParam& _param;
};

struct ModedMotorControllers
{
	ModedMotorControllers(ModedMotorParam& param)
	    : Gyro(param.Gyro),
	      Mechanical(param.Mechanical),
	      Hole(param.Hole)
	{}
	MotorController Gyro;
	MotorController Mechanical;
	MotorController Hole;

	void Reset()
	{
		Gyro.Reset();
		Mechanical.Reset();
		Hole.Reset();
	}

};
} // namespace

namespace breeze::gimbal
{
struct Yaw2Pitch2PidModule::Impl
{
	Yaw2Pitch2PidModule& Self;
	Param Parameters;
	ModedMotorControllers HeadYawControllers;
	ModedMotorControllers BodyYawControllers;
	ModedMotorControllers HeadPitchControllers;
	ModedMotorControllers BodyPitchControllers;
	DoubleYawZero YawZero;
	HoleParm BodyPitchZero;
	models::GimbalCmd CmdCache = {
		.Mode = models::GimbalControlMode::Sleep,
	};
	k_mutex CmdMutex{};                                                      // 保护命令缓存读写
	models::GimbalControlMode ModeCache = models::GimbalControlMode::Sleep; // 上一周期已应用的模式
	std::int64_t LastTime = 0;

	Impl(Yaw2Pitch2PidModule& self, const Param& param)
	    : Self(self),
	      Parameters(param),
	      HeadYawControllers(Parameters.HeadYaw),
	      BodyYawControllers(Parameters.BodyYaw),
	      HeadPitchControllers(Parameters.HeadPitch),
	      BodyPitchControllers(Parameters.BodyPitch),
	      YawZero(Parameters.YawZero),
	      BodyPitchZero(Parameters.BodyPitchZero)
	{
		k_mutex_init(&CmdMutex);
	}

	void CheckMode(models::GimbalControlMode mode)
	{
		if (mode != ModeCache)
		{
			HeadYawControllers.Reset();
			BodyYawControllers.Reset();
			HeadPitchControllers.Reset();
			BodyPitchControllers.Reset();
			ModeCache = mode;
		}
	}

	void UpdateGyro(
		const models::Posture& target,
		const models::ImuAngularReport& headImu,
		const models::ImuAngularReport& bodyImu,
		const models::MotorReport& headYawFeedback,
		const models::MotorReport& bodyYawFeedback,
		const models::MotorReport& bodyPitchFeedback
	)
	{
		CheckMode(models::GimbalControlMode::Gyro);
		const auto delta = static_cast<float>(k_uptime_delta(&LastTime)) / 1000.0F;
		const auto headyaw =HeadYawControllers.Gyro.Update(
			target.Yaw.Value, headImu.Yaw.Value, headImu.YawRate.Value, delta);

		const auto bodyyaw = BodyYawControllers.Gyro.Update(
		    YawZero.HeadZero.Value, headYawFeedback.Angle.Value, bodyImu.YawRate.Value, delta);

		const auto headpitch =HeadPitchControllers.Gyro.Update(
			target.Pitch.Value, headImu.Pitch.Value, headImu.PitchRate.Value, delta);

		const auto bodypitch = BodyPitchControllers.Mechanical.Update(
		    BodyPitchZero.UpPitch.Value, bodyPitchFeedback.Angle.Value, bodyPitchFeedback.Speed.Value * 6.0F, delta);

		Self.OutHeadYawMotor(models::MotorControl{models::NewtonMeter<float>{headyaw}});
		Self.OutBodyYawMotor(models::MotorControl{models::NewtonMeter<float>{bodyyaw}});
		Self.OutHeadPitchMotor(models::MotorControl{models::NewtonMeter<float>{headpitch}});
		Self.OutBodyPitchMotor(models::MotorControl{models::NewtonMeter<float>{bodypitch}});
	}

	void UpdateMechanical(
	    const models::Posture& target,
	    const models::MotorReport& headYawFeedback,
	    const models::MotorReport& bodyYawFeedback,
	    const models::MotorReport& headPitchFeedback,
	    const models::MotorReport& bodyPitchFeedback
	)
	{
		CheckMode(models::GimbalControlMode::Mechanical);
		const auto delta = static_cast<float>(k_uptime_delta(&LastTime)) / 1000.0F;
		const auto headyaw = HeadYawControllers.Mechanical.Update(
		    YawZero.HeadZero.Value, headYawFeedback.Angle.Value, headYawFeedback.Speed.Value * 6.0F, delta);

		const auto bodyyaw = BodyYawControllers.Mechanical.Update(
		    target.Yaw.Value, bodyYawFeedback.Angle.Value, bodyYawFeedback.Speed.Value * 6.0F, delta);

		const auto headpitch = HeadPitchControllers.Mechanical.Update(
		    target.Pitch.Value, headPitchFeedback.Angle.Value, headPitchFeedback.Speed.Value * 6.0F, delta);

		const auto bodypitch = BodyPitchControllers.Mechanical.Update(
		    BodyPitchZero.UpPitch.Value, bodyPitchFeedback.Angle.Value, bodyPitchFeedback.Speed.Value * 6.0F, delta);
		Self.OutHeadYawMotor(models::MotorControl{models::NewtonMeter<float>{headyaw}});
		Self.OutBodyYawMotor(models::MotorControl{models::NewtonMeter<float>{bodyyaw}});
		Self.OutHeadPitchMotor(models::MotorControl{models::NewtonMeter<float>{headpitch}});
		Self.OutBodyPitchMotor(models::MotorControl{models::NewtonMeter<float>{bodypitch}});
	}

	void UpdateHole(
	    const models::Posture& target,
	    const models::ImuAngularReport& headImu,
	    const models::ImuAngularReport& bodyImu,
	    const models::MotorReport& headYawFeedback,
	    const models::MotorReport& bodyYawFeedback,
	    const models::MotorReport& headPitchFeedback,
	    const models::MotorReport& bodyPitchFeedback
	)
	{
		CheckMode(models::GimbalControlMode::Hole);
		const auto delta = static_cast<float>(k_uptime_delta(&LastTime)) / 1000.0F;
		const auto headyaw = HeadYawControllers.Hole.Update(
		    YawZero.HeadZero.Value, headYawFeedback.Angle.Value, headYawFeedback.Speed.Value * 6.0F, delta);

		const auto bodyyaw =BodyYawControllers.Hole.Update(
			target.Yaw.Value, headImu.Yaw.Value, headImu.YawRate.Value, delta);

		const auto headpitch = HeadPitchControllers.Hole.Update(
		    target.Pitch.Value, headPitchFeedback.Angle.Value, headPitchFeedback.Speed.Value * 6.0F, delta);

		const auto bodypitch = BodyPitchControllers.Mechanical.Update(
		    BodyPitchZero.DownPitch.Value, bodyPitchFeedback.Angle.Value, bodyPitchFeedback.Speed.Value * 6.0F, delta);

		Self.OutHeadYawMotor({models::NewtonMeter<float>{headyaw}});
		Self.OutBodyYawMotor({models::NewtonMeter<float>{bodyyaw}});
		Self.OutHeadPitchMotor({models::NewtonMeter<float>{headpitch}});
		Self.OutBodyPitchMotor({models::NewtonMeter<float>{bodypitch}});
	}
	void Start() { LastTime = k_uptime_get(); }
	void Reset()
	{
		HeadYawControllers.Reset();
		BodyYawControllers.Reset();
		HeadPitchControllers.Reset();
		BodyPitchControllers.Reset();
		LastTime = k_uptime_get();
	}
};

// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
Yaw2Pitch2PidModule::Yaw2Pitch2PidModule(Param param)
    : InMachTarget([this](const models::GimbalCmd& cmd) {
	      if (k_mutex_lock(&_impl.CmdMutex, K_MSEC(CMD_LOCK_TIMEOUT_MS)) != 0)
	      {
		      return;
	      }
	      _impl.CmdCache = cmd;
	      k_mutex_unlock(&_impl.CmdMutex);
      }),
      InTick([this]() {
	      if (k_mutex_lock(&_impl.CmdMutex, K_MSEC(CMD_LOCK_TIMEOUT_MS)) != 0)
	      {
		      return;
	      }
	      const auto cmd = _impl.CmdCache;
	      k_mutex_unlock(&_impl.CmdMutex);

	      const auto& target = cmd.Target;
	      switch (cmd.Mode)
	      {
	      case models::GimbalControlMode::Gyro:
		      _impl.UpdateGyro(
		          target, *InHeadImu, *InBodyImu, *InHeadYawMotor, *InBodyYawMotor, *InBodyPitchMotor
		      );
		      break;
	      case models::GimbalControlMode::Mechanical:
		      _impl.UpdateMechanical(
		          target, *InHeadYawMotor, *InBodyYawMotor, *InHeadPitchMotor, *InBodyPitchMotor
		      );
		      break;
	      case models::GimbalControlMode::Hole:
		      _impl.UpdateHole(
		          target, *InHeadImu, *InBodyImu, *InHeadYawMotor, *InBodyYawMotor, *InHeadPitchMotor,
		          *InBodyPitchMotor
		      );
		      break;
	      default:
		      _impl.CheckMode(models::GimbalControlMode::Sleep);
		      OutHeadYawMotor(models::MotorControl{models::NewtonMeter<float>{0}});
		      OutBodyYawMotor(models::MotorControl{models::NewtonMeter<float>{0}});
		      OutHeadPitchMotor(models::MotorControl{models::NewtonMeter<float>{0}});
		      OutBodyPitchMotor(models::MotorControl{models::NewtonMeter<float>{0}});
		      break;
	      }
      }),
      _impl(*new (_storage) Impl{*this, param})
{
	static_assert(sizeof(Impl) <= IMPL_SIZE, "Impl storage size is smaller than Impl type");
	static_assert(alignof(Impl) <= alignof(std::max_align_t), "Impl storage alignment is insufficient");
}

Yaw2Pitch2PidModule::~Yaw2Pitch2PidModule() { _impl.~Impl(); }
void Yaw2Pitch2PidModule::Start() { _impl.Start(); }
void Yaw2Pitch2PidModule::Reset() { _impl.Reset(); }
} // namespace breeze::gimbal
