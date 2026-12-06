#include "chassis_mecanum.hpp"
#include "internal_config.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace breeze::chassis::mecanum
{

#pragma region config

constexpr float SECONDS_PER_MINUTE = 60.0f;

/**
 * @brief 底盘轮子速度
 * @note 单位：米/秒
 * @note 各轮均以推动底盘前进为正，尚未转换为驱动接口的正负方向
 *
 */
struct WheelSpeed
{
	float LeftFront;
	float LeftBehind;
	float RightFront;
	float RightBehind;
};

#pragma endregion

#pragma region control

/**
 * @brief 换算轮子前进方向与驱动接口方向
 *
 * @param direction 电机正方向
 * @return float
 */
float DirectionScale(PositiveDirection direction) { return direction == PositiveDirection::Clockwise ? -1.0f : 1.0f; }

/**
 * @brief 初始化底盘配置，PID控制器，控制输入
 *
 * @param chassisConfig 底盘基本信息
 * @param motorConfig 底盘电机配置
 */
Control::Control(const Config& chassisConfig, const MotorConfig& motorConfig)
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
 * @brief 重置底盘Pid
 *
 */
void Control::Reset() { _pid.Reset(); }

/**
 * @brief 底盘pid解算
 *
 * @param error 底盘电机转速误差（rpm）
 * @param dt 采样周期（秒）
 * @return MotorOutput 四个电机的输出扭矩（N*m）
 */
MotorOutput Control::PidUpdate(const MotorRpmError& error, float dt)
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
	// Rpm 转换为 米/秒 的系数
	const float meterPerRpm = 2.0f * std::numbers::pi_v<float> * _chassisConfig.WheelRadius.Value / SECONDS_PER_MINUTE;

	// 计算轮缘线速度
	const auto linearSpeed = [meterPerRpm](const breeze::models::MotorReport& feedback, const WheelConfig& config) {
		// 反馈已是输出轴 rpm，转换为轮缘线速度并统一到前进方向，无需再换算减速比。
		return feedback.Speed.Value * meterPerRpm * DirectionScale(config.Direction);
	};

	// 计算底盘各个轮子的轮缘线速度
	const WheelSpeed wheel{
	    .LeftFront = linearSpeed(report.LeftFront, _motorConfig.LeftFront),
	    .LeftBehind = linearSpeed(report.LeftBehind, _motorConfig.LeftBehind),
	    .RightFront = linearSpeed(report.RightFront, _motorConfig.RightFront),
	    .RightBehind = linearSpeed(report.RightBehind, _motorConfig.RightBehind),
	};

	// 逆解算
	return {
	    .Vx = {(wheel.LeftBehind + wheel.RightFront - wheel.LeftFront - wheel.RightBehind) / 4.0f},
	    .Vy = {(wheel.LeftFront + wheel.LeftBehind + wheel.RightFront + wheel.RightBehind) / 4.0f},
	    .Cycle = {(wheel.RightFront + wheel.RightBehind - wheel.LeftFront - wheel.LeftBehind) / 4.0f},
	};
}

/**
 * @brief 麦轮解算
 * @note 单位：米/秒
 */
WheelSpeed MecSolve(const MoveSpeed& target)
{
	const float vx = target.Vx.Value;
	const float vy = target.Vy.Value;
	const float cycle = target.Cycle.Value;
	return {
	    .LeftFront = -vx + vy - cycle,
	    .LeftBehind = vx + vy - cycle,
	    .RightFront = vx + vy + cycle,
	    .RightBehind = -vx + vy + cycle,
	};
}

/**
 * @brief 底盘电机输出更新
 *
 * @param target 底盘目标速度
 * @param report 电机反馈
 * @param period 采样周期（秒）
 */
void Control::OutputUpdate(const MoveSpeed& target, const MotorReport& report, breeze::models::Seconds<float> period)
{
	// 麦轮解算
	const WheelSpeed wheelTarget = MecSolve(target);

	// 将四轮目标线速度换算为 rpm
	const float rpmPerMeter =
	    SECONDS_PER_MINUTE / (2.0f * std::numbers::pi_v<float> * _chassisConfig.WheelRadius.Value);

	const auto speedError =
	    [rpmPerMeter](float targetSpeed, const breeze::models::MotorReport& feedback, const WheelConfig& config) {
		    // 目标统一到驱动接口方向后，与对应轮子的输出轴反馈直接相减
		    const float targetRpm = targetSpeed * rpmPerMeter * DirectionScale(config.Direction);
		    return targetRpm - feedback.Speed.Value;
	    };

	// 计算电机转速误差
	const MotorRpmError error{
	    .LeftFront = speedError(wheelTarget.LeftFront, report.LeftFront, _motorConfig.LeftFront),
	    .LeftBehind = speedError(wheelTarget.LeftBehind, report.LeftBehind, _motorConfig.LeftBehind),
	    .RightFront = speedError(wheelTarget.RightFront, report.RightFront, _motorConfig.RightFront),
	    .RightBehind = speedError(wheelTarget.RightBehind, report.RightBehind, _motorConfig.RightBehind),
	};

	// 底盘Pid解算
	const MotorOutput output = PidUpdate(error, period.Value);

	// 底盘当前速度解算
	const MoveSpeed speed = SpeedSolve(report);

	// 推送底盘当前速度
	CurrentSpeed(speed);

	// 推送电机输出扭矩
	MotorTorque(output);
}

#pragma endregion

} // namespace breeze::chassis::mecanum
