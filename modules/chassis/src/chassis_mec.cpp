#include "chassis_mec.hpp"
#include "chassis_motor.hpp"
#include "chassis_pid.hpp"
#include <algorithm>
#include <cmath>

namespace breeze::chassis::mec
{

#pragma region Storage

// 麦轮底盘各种电机数量
breeze::chassis::Config::MotorNumber Omni{
    .Wheel = 4,
    .Steering = 0,
    .Joint = 0,
};

// 电机信息
std::span<Config::Motor> MotorInfo{};

#pragma endregion

/**
 * @brief 电机pid配置转换
 *
 * @param config 电机pid配置
 * @return robotpilots::algorithm::Pid<float>::Config
 */
robotpilots::algorithm::Pid<float>::Config MotorPidConfig(const pid::Config& config)
{
	return {
	    .Kp = config.Kp,
	    .Ki = config.Ki,
	    .Kd = config.Kd,
	    .IntegralLimit = config.MaxIntegral,
	    .IntegralSeparation = config.IntegralSeparation,
	};
}

/**
 * @brief Construct a new Config:: Motor:: Motor object
 *
 * @param config 底盘电机配置
 */
Config::Motor::Motor(const MotorConfig& config)
    : _config(config),
      _mecPid(MotorPidConfig(config.WheelMotor.MecPid)),
      _imuPid(MotorPidConfig(config.WheelMotor.ImuPid))
{}

const Config::Motor::MotorConfig& Config::Motor::GetConfig() const { return _config; }

/**
 * @brief 机械模式pid计算
 * @param error 误差
 * @param dt 采样周期（秒）
 * @return 机械模式pid输出
 */
float Config::Motor::MecPidUpdate(float error, float dt)
{
	if (!std::isfinite(error) || !std::isfinite(dt) || dt <= 0.0f)
	{
		return 0.0f;
	}
	const auto& config = _config.WheelMotor.MecPid;
	if (config.InputDeadband > 0.0f && std::abs(error) <= config.InputDeadband)
	{
		error = 0.0f;
	}
	const float output = _mecPid.Update(error, dt);
	const float limit = config.MaxOutput;
	return limit > 0.0f ? std::clamp(output, -limit, limit) : output;
}

/**
 * @brief 陀螺仪模式pid计算
 * @param error 误差
 * @param dt 采样周期（秒）
 * @return 陀螺仪模式pid输出
 */
float Config::Motor::GyroPidUpdate(float error, float dt)
{
	if (!std::isfinite(error) || !std::isfinite(dt) || dt <= 0.0f)
	{
		return 0.0f;
	}
	const auto& config = _config.WheelMotor.ImuPid;
	if (config.InputDeadband > 0.0f && std::abs(error) <= config.InputDeadband)
	{
		error = 0.0f;
	}
	const float output = _imuPid.Update(error, dt);
	const float limit = config.MaxOutput;
	return limit > 0.0f ? std::clamp(output, -limit, limit) : output;
}

/**
 * @brief 传入电机配置信息
 *
 * @param motor 电机配置信息
 */
void Config::SetMotorConfig(std::span<Motor, 4> motor)
{
	// 获取电机信息指针
	MotorInfo = motor;
}

/**
 * @brief 电机扭矩pid计算
 *
 * @param target 各个电机转速目标值
 * @param mode 底盘模式
 * @param report 电机反馈
 * @param period 采样周期（秒）
 */
std::array<Control::MotorOutput, 4> MotorPidSolve(
    const std::array<Control::MotorOutput, 4>& target,
    breeze::chassis::Control::Mode mode,
    std::span<const Control::MotorReport, 4> report,
    breeze::models::Seconds<float> period
)
{
	std::array<Control::MotorOutput, 4> output{};
	for (std::size_t i = 0; i < output.size(); ++i)
	{
		output[i].Position = target[i].Position;
	}

	if (MotorInfo.size() != output.size() || !std::isfinite(period.Value) || period.Value <= 0.0f)
	{
		return output;
	}
	if (mode != breeze::chassis::Control::Mode::Mechanical && mode != breeze::chassis::Control::Mode::Gyro)
	{
		return output;
	}

	for (const auto& value : target)
	{
		const auto motorMatches = [&](const auto& motor) { return motor.GetConfig().Position == value.Position; };
		const auto reportMatches = [&](const auto& feedback) { return feedback.Position == value.Position; };
		if (std::count_if(MotorInfo.begin(), MotorInfo.end(), motorMatches) != 1 ||
		    std::count_if(report.begin(), report.end(), reportMatches) != 1)
		{
			return output;
		}
		const auto feedback = std::find_if(report.begin(), report.end(), reportMatches);
		if (!std::isfinite(value.Torque.Torque.Value - feedback->Report.Speed.Value))
		{
			return output;
		}
	}

	for (std::size_t i = 0; i < target.size(); ++i)
	{
		const auto position = target[i].Position;
		const auto motor = std::find_if(MotorInfo.begin(), MotorInfo.end(), [&](const auto& value) {
			return value.GetConfig().Position == position;
		});
		const auto feedback =
		    std::find_if(report.begin(), report.end(), [&](const auto& value) { return value.Position == position; });
		// TODO: 将轮速目标从 m/s 转换为 rpm 后再与反馈相减。
		const float error = target[i].Torque.Torque.Value - feedback->Report.Speed.Value;
		if (mode == breeze::chassis::Control::Mode::Mechanical)
		{
			output[i].Torque.Torque.Value = motor->MecPidUpdate(error, period.Value);
		}
		else
		{
			output[i].Torque.Torque.Value = motor->GyroPidUpdate(error, period.Value);
		}
	}
	return output;
}

/**
 * @brief 麦轮解算
 *
 * @param target 底盘目标速度
 */
std::array<Control::MotorOutput, 4> MecSolve(breeze::chassis::Control::Target& target)
{
	std::array<Control::MotorOutput, 4> motorTorqueTarget{};

	float vx = target.Vx;
	float vy = target.Vy;
	float cycle = target.Cycle;

	return motorTorqueTarget = std::array<Control::MotorOutput, 4>{{
	           {
	               Config::MotorPosition::LeftFront,
	               breeze::models::MotorControl{-vx + vy - cycle},
	           },
	           {
	               Config::MotorPosition::LeftBehind,
	               breeze::models::MotorControl{vx + vy - cycle},
	           },
	           {
	               Config::MotorPosition::RightBehind,
	               breeze::models::MotorControl{-vx + vy + cycle},
	           },
	           {
	               Config::MotorPosition::RightFront,
	               breeze::models::MotorControl{vx + vy + cycle},
	           },
	       }};
}

/**
 * @brief 底盘电机输出更新
 *
 * @param target 底盘目标速度
 * @param mode 底盘模式
 * @param report 电机反馈
 * @param period 采样周期（秒）
 * @return std::array<MotorOutput, 4>
 */
std::array<Control::MotorOutput, 4> Control::MotorOutputUpdate(
    breeze::chassis::Control::Target& target,
    breeze::chassis::Control::Mode mode,
    std::span<const MotorReport, 4> report,
    breeze::models::Seconds<float> period
)
{
	return MotorPidSolve(MecSolve(target), mode, report, period);
}

} // namespace breeze::chassis::mec
