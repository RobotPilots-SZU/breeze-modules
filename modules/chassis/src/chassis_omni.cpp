#include "chassis_omni.hpp"
#include "internal_config.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <zephyr/kernel.h>

namespace breeze::chassis::omni
{

#pragma region config

// 秒与分钟换算
constexpr float SECONDS_PER_MINUTE = 60.0f;
// 度与弧度换算
constexpr float RADIANS_PER_DEGREE = std::numbers::pi_v<float> / 180.0f;

#pragma endregion

#pragma region control

/**
 * @brief 初始化底盘配置，PID控制器，控制输入
 *
 * @param chassisConfig 底盘基本信息
 * @param motorConfig 底盘电机配置
 */
Module::Module(const Config& chassisConfig, const MotorConfig& motorConfig)
    : Target([this](const auto& target, const auto& workState) {
	      k_mutex_lock(&_targetMutex, K_FOREVER);
	      _target = target;
	      _workState = workState;
	      k_mutex_unlock(&_targetMutex);
      }),
      InTick([this]() {
	      k_mutex_lock(&_targetMutex, K_FOREVER);
	      const auto target = _target;
	      const auto workState = _workState;
	      k_mutex_unlock(&_targetMutex);
	      OutputUpdate(target, workState);
      }),
      _chassisConfig(chassisConfig),
      _motorConfig(motorConfig),
      _pid{
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.LeftFront.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.LeftBehind.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.RightFront.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.RightBehind.SpeedPid)},
      }
{
	k_mutex_init(&_targetMutex);
}

/**
 * @brief 重置底盘Pid
 *
 */
void Module::Reset()
{
	_pid.Reset();
	_lastPidTime = -1;
}

/**
 * @brief 底盘pid解算
 *
 * @param error 底盘电机转速误差（rpm）
 * @return Module::MotorOutput 四个电机的输出扭矩（N*m）
 */
Module::MotorOutput Module::PidUpdate(const MotorRpmError& error)
{
	// 首帧及 Reset 后首帧建立时间基准并输出零扭矩
	if (_lastPidTime < 0)
	{
		_lastPidTime = k_uptime_get();
		return {};
	}

	// 距离上次调用间隔的时间
	const std::int64_t deltaTime = k_uptime_delta(&_lastPidTime);

	// 避免传入 dt == 0。
	if (deltaTime <= 0)
	{
		return {};
	}

	// 换算为秒
	const float dt = static_cast<float>(deltaTime) / 1000.0f;

	const auto update =
	    [dt](robotpilots::algorithm::Pid<float>& pid, const PidConfig& config, models::Rpm<float> errorRpm) {
		    float speedError = errorRpm.Value;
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
 * @return models::ChassisCmd
 */
models::ChassisCmd Module::CurrentSpeedSolve(const MotorReport& report) const
{
	// Rpm 转换为 米/秒 的系数
	const float meterPerRpm = 2.0f * std::numbers::pi_v<float> * _chassisConfig.WheelRadius.Value / SECONDS_PER_MINUTE;

	// 计算轮缘线速度
	const auto linearSpeed = [meterPerRpm](const breeze::models::MotorReport& feedback, const WheelConfig& config) {
		// 反馈已是输出轴 rpm，转换为轮缘线速度并统一到前进方向，无需再换算减速比。
		return models::Meter<float>{feedback.Speed.Value * meterPerRpm * DirectionScale(config.Direction)};
	};

	// 计算底盘各个轮子的轮缘线速度
	const WheelSpeed wheel{
	    .LeftFront = linearSpeed(report.LeftFront, _motorConfig.LeftFront),
	    .LeftBehind = linearSpeed(report.LeftBehind, _motorConfig.LeftBehind),
	    .RightFront = linearSpeed(report.RightFront, _motorConfig.RightFront),
	    .RightBehind = linearSpeed(report.RightBehind, _motorConfig.RightBehind),
	};

	// 逆解算
	constexpr float SQRT2 = std::numbers::sqrt2_v<float>;

	return {
	    .Speed =
	        {
	            .X =
	                {SQRT2 *
					 (wheel.LeftFront.Value - wheel.RightFront.Value - wheel.LeftBehind.Value +
					  wheel.RightBehind.Value) /
					 4.0f},
	            .Y =
	                {SQRT2 *
					 (wheel.LeftFront.Value + wheel.RightFront.Value + wheel.LeftBehind.Value +
					  wheel.RightBehind.Value) /
					 4.0f},
	        },
	    .Cycle = {
	        (-wheel.LeftFront.Value + wheel.RightFront.Value - wheel.LeftBehind.Value + wheel.RightBehind.Value) /
	        (4.0f * _chassisConfig.ChassisRadius.Value * RADIANS_PER_DEGREE)
	    },
	};
}

/**
 * @brief 全向轮解算
 * @note 单位：米/秒
 */
Module::WheelSpeed Module::OmniSolve(const breeze::models::ChassisCmd& target) const
{
	const float vx = target.Speed.X.Value;
	const float vy = target.Speed.Y.Value;
	const float cycle = target.Cycle.Value * RADIANS_PER_DEGREE * _chassisConfig.ChassisRadius.Value;

	constexpr float SQRT2 = std::numbers::sqrt2_v<float>;

	return {
	    .LeftFront = {(vx + vy) / SQRT2 - cycle},
	    .LeftBehind = {(-vx + vy) / SQRT2 - cycle},
	    .RightFront = {(-vx + vy) / SQRT2 + cycle},
	    .RightBehind = {(vx + vy) / SQRT2 + cycle},
	};
}

/**
 * @brief 底盘电机输出更新
 *
 * @param target 底盘目标速度
 * @param workState 底盘应有的工作状态
 */
void Module::OutputUpdate(const breeze::models::ChassisCmd& target, const models::Workstate& workState)
{
	// 拉取底盘电机反馈
	MotorReport report{};
	LeftFrontReport(report.LeftFront);
	LeftBehindReport(report.LeftBehind);
	RightFrontReport(report.RightFront);
	RightBehindReport(report.RightBehind);

	// 全向轮解算
	const WheelSpeed wheelTarget = OmniSolve(target);

	// 将四轮目标线速度换算为 rpm
	const float rpmPerMeter =
	    SECONDS_PER_MINUTE / (2.0f * std::numbers::pi_v<float> * _chassisConfig.WheelRadius.Value);

	const auto speedError = [rpmPerMeter](
	                            models::Meter<float> targetSpeed, const breeze::models::MotorReport& feedback,
	                            const WheelConfig& config
	                        ) {
		// 目标统一到驱动接口方向后，与对应轮子的输出轴反馈直接相减
		const float targetRpm = targetSpeed.Value * rpmPerMeter * DirectionScale(config.Direction);
		return models::Rpm<float>{targetRpm - feedback.Speed.Value};
	};

	// 计算电机转速误差
	const MotorRpmError error{
	    .LeftFront = speedError(wheelTarget.LeftFront, report.LeftFront, _motorConfig.LeftFront),
	    .LeftBehind = speedError(wheelTarget.LeftBehind, report.LeftBehind, _motorConfig.LeftBehind),
	    .RightFront = speedError(wheelTarget.RightFront, report.RightFront, _motorConfig.RightFront),
	    .RightBehind = speedError(wheelTarget.RightBehind, report.RightBehind, _motorConfig.RightBehind),
	};

	MotorOutput output{}; // 初始化为0
	if (workState == models::Workstate::Offline)
	{
		Reset();
	}
	else if (workState == models::Workstate::Online)
	{
		// 底盘Pid解算
		output = PidUpdate(error);
	}

	// 底盘当前速度解算
	const breeze::models::ChassisCmd speed = CurrentSpeedSolve(report);

	// 推送底盘当前速度
	CurrentSpeed(speed);

	// 推送电机输出扭矩
	LeftFrontTorque(models::MotorControl{output.LeftFront});
	LeftBehindTorque(models::MotorControl{output.LeftBehind});
	RightFrontTorque(models::MotorControl{output.RightFront});
	RightBehindTorque(models::MotorControl{output.RightBehind});
}

#pragma endregion

} // namespace breeze::chassis::omni
