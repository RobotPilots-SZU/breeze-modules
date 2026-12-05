#include "chassis_mecanum.hpp"
#include "internal_config.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace breeze::chassis::mecanum
{
namespace
{
constexpr float SECONDS_PER_MINUTE = 60.0f;

// 四轮轮缘线速度，均以推动底盘前进为正，单位 m/s。
struct WheelSpeed
{
	float LeftFront;
	float LeftBehind;
	float RightFront;
	float RightBehind;
};

// 按电机接口约定：顺时针乘 -1，逆时针乘 +1。
float DirectionScale(PositiveDirection direction) { return direction == PositiveDirection::Clockwise ? -1.0f : 1.0f; }

/**
 * @brief 麦轮解算，沿用原有四轮混合关系
 * @note Cycle 已是切向线速度，与 Vx、Vy 一起按 m/s 参与计算。
 */
WheelSpeed MecSolve(const MoveSpeed& target)
{
	const float vx = target.Vx.Value;
	const float vy = target.Vy.Value;
	const float cycle = target.Cycle.Value;
	return {
	    .LeftFront = vx - vy - cycle,
	    .LeftBehind = vx + vy - cycle,
	    .RightFront = vx + vy + cycle,
	    .RightBehind = vx - vy + cycle,
	};
}
} // namespace

#pragma region chassis

/**
 * @brief 初始化底盘配置、四轮 PID，并绑定控制输入
 *
 * @param chassisConfig 底盘几何配置，轮子半径需为正
 * @param motorConfig 四轮方向、减速比和 PID 配置，减速比需为正
 */
Control::Control(Config& chassisConfig, MotorConfig& motorConfig)
    : Input([this](const ControlInput& input) { OutputUpdate(input.Target, input.Report, input.Period); }),
      _chassisConfig(chassisConfig),
      _motorConfig(motorConfig),
      _pid{
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.LeftFront.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.LeftBehind.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.RightFront.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.RightBehind.SpeedPid)},
      }
{}

/**
 * @brief 重置四个电机的 PID 积分和历史误差
 */
void Control::PidReset()
{
	_pid.LeftFront.Reset();
	_pid.LeftBehind.Reset();
	_pid.RightFront.Reset();
	_pid.RightBehind.Reset();
}

/**
 * @brief 底盘pid解算
 *
 * @param error 四个电机各自的转速误差（rpm）
 * @param dt 采样周期（秒）
 * @return 四个电机的输出扭矩（N*m），符号沿用电机接口
 */
MotorOutput Control::PidUpdate(const MotorSpeedError& error, float dt)
{
	const auto update = [dt](robotpilots::algorithm::Pid<float>& pid, const PidConfig& config, float speedError) {
		// 死区内误差置零，继续更新 PID，保留积分和历史状态。
		if (config.InputDeadband > 0.0f && std::abs(speedError) <= config.InputDeadband)
		{
			speedError = 0.0f;
		}
		const float torque = pid.Update(speedError, dt);
		return config.MaxOutput > 0.0f ? std::clamp(torque, -config.MaxOutput, config.MaxOutput) : torque;
	};

	return {
	    .LeftFront = {update(_pid.LeftFront, _motorConfig.LeftFront.SpeedPid, error.LeftFront)},
	    .LeftBehind = {update(_pid.LeftBehind, _motorConfig.LeftBehind.SpeedPid, error.LeftBehind)},
	    .RightFront = {update(_pid.RightFront, _motorConfig.RightFront.SpeedPid, error.RightFront)},
	    .RightBehind = {update(_pid.RightBehind, _motorConfig.RightBehind.SpeedPid, error.RightBehind)},
	};
}

/**
 * @brief 底盘当前速度解算
 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
 *
 * @param report 电机反馈
 * @return MoveSpeed
 */
MoveSpeed Control::SpeedSolve(const MotorReport& report) const
{
	const float metersPerRpm = 2.0f * std::numbers::pi_v<float> * _chassisConfig.WheelRadius.Value / SECONDS_PER_MINUTE;
	const auto linearSpeed = [metersPerRpm](const breeze::models::MotorReport& feedback, const WheelConfig& config) {
		// 电机轴 rpm 经减速比还原为轮速，再统一到前进方向。
		return feedback.Speed.Value * metersPerRpm / config.ReductionRatio.ReductionRatio *
		       DirectionScale(config.Direction);
	};
	const WheelSpeed wheel{
	    .LeftFront = linearSpeed(report.LeftFront, _motorConfig.LeftFront),
	    .LeftBehind = linearSpeed(report.LeftBehind, _motorConfig.LeftBehind),
	    .RightFront = linearSpeed(report.RightFront, _motorConfig.RightFront),
	    .RightBehind = linearSpeed(report.RightBehind, _motorConfig.RightBehind),
	};

	// 正解算的逆关系，输出仍采用底盘坐标系和 m/s。
	return {
	    .Vx = {(-wheel.LeftFront + wheel.LeftBehind + wheel.RightFront - wheel.RightBehind) / 4.0f},
	    .Vy = {(wheel.LeftFront + wheel.LeftBehind + wheel.RightFront + wheel.RightBehind) / 4.0f},
	    .Cycle = {(-wheel.LeftFront - wheel.LeftBehind + wheel.RightFront + wheel.RightBehind) / 4.0f},
	};
}

/**
 * @brief 底盘电机输出更新
 *
 * @param target 底盘目标速度
 * @param report 电机反馈
 * @param period 采样周期（秒），由调用者保证为正
 */
void Control::OutputUpdate(const MoveSpeed& target, const MotorReport& report, breeze::models::Seconds<float> period)
{
	// 先麦轮解算，再将四轮目标线速度换算为电机轴 rpm。
	const WheelSpeed wheelTarget = MecSolve(target);
	const float rpmPerMeter =
	    SECONDS_PER_MINUTE / (2.0f * std::numbers::pi_v<float> * _chassisConfig.WheelRadius.Value);
	const auto speedError =
	    [rpmPerMeter](float targetSpeed, const breeze::models::MotorReport& feedback, const WheelConfig& config) {
		    const float targetRpm =
		        targetSpeed * rpmPerMeter * config.ReductionRatio.ReductionRatio * DirectionScale(config.Direction);
		    return targetRpm - feedback.Speed.Value;
	    };
	const MotorSpeedError error{
	    .LeftFront = speedError(wheelTarget.LeftFront, report.LeftFront, _motorConfig.LeftFront),
	    .LeftBehind = speedError(wheelTarget.LeftBehind, report.LeftBehind, _motorConfig.LeftBehind),
	    .RightFront = speedError(wheelTarget.RightFront, report.RightFront, _motorConfig.RightFront),
	    .RightBehind = speedError(wheelTarget.RightBehind, report.RightBehind, _motorConfig.RightBehind),
	};
	const MotorOutput output = PidUpdate(error, period.Value);
	const MoveSpeed speed = SpeedSolve(report);

	// 每次输入发布一次当前速度和四轮扭矩。
	CurrentSpeed(speed);
	MotorTorque(output);
}

#pragma endregion

} // namespace breeze::chassis::mecanum
