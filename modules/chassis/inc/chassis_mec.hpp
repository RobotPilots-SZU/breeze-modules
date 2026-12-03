/**
 * @file chassis_mec.hpp
 * @author River-zzZ (silver250928@outlook.com)
 * @brief 全向轮底盘模块相关配置定义
 * @version 0.1.0
 * @date 2026-11-24
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 *
 */
#pragma once

#include "breeze/models/unit.hpp"
#include "config.hpp"
#include "robotpilots/algorithm/pid.hpp"
#include <array>
#include <etl/span.h>

namespace breeze::chassis::mec
{
#pragma region WaitForModel

/**
 * @brief 电机速度(rpm/min)
 *
 */
struct MotorSpeed
{
	float RpmSpeed;
};

/**
 * @brief 电机控制力矩(N*m)
 *
 */
struct MotorControlTorque
{
	float Torque;
};

#pragma endregion

#pragma region config

/**
 * @brief 电机位置
 *
 */
enum class MotorPosition : std::uint8_t
{
	Unknown = 0,

	LeftFront,   // 左前
	LeftBehind,  // 左后
	RightFront,  // 右前
	RightBehind, // 右后
};

/**
 * @brief 电机配置
 *
 */
struct MotorConfig
{
	MotorPosition Position1;                  // 电机位置
	breeze::chassis::WheelConfig WheelMotor1; // 电机信息
};

/**
 * @brief 底盘电机反馈
 *
 */
struct MotorReport
{
	MotorPosition Position; // 位置
	MotorSpeed Speed;       // 反馈
};

/**
 * @brief 底盘电机输出
 *
 */
struct MotorOutput
{
	MotorPosition Position;    // 位置
	MotorControlTorque Torque; // 力矩
};

#pragma endregion

#pragma region control

/**
 * @brief 底盘电机控制大杂烩
 *
 */
class Motor
{
public:
	// 电机配置
	std::array<MotorConfig, 4> Config;

	/**
	 * @brief Construct a new Motor object
	 * @note 电机初始化
	 *
	 * @param config 底盘电机配置
	 */
	Motor(etl::span<MotorConfig, 4>& config);

	/**
	 * @brief pid计算
	 * @param error 误差
	 * @param dt 采样周期（秒）
	 * @return 机械模式pid输出
	 */
	float PidUpdate(float error, float dt);

	/**
	 * @brief 重置pid内部状态
	 *
	 */
	void PidReset();

	/**
	 * @brief 底盘电机输出更新
	 *
	 * @param target 底盘目标速度
	 * @param report 电机反馈
	 * @param period 采样周期（秒）
	 * @return std::array<MotorOutput, 4>
	 */
	std::array<MotorOutput, 4> OutputUpdate(
	    breeze::chassis::Target& target,
	    std::span<const MotorReport, 4> report,
	    breeze::models::Seconds<float> period
	);

private:
	MotorConfig _config;
	robotpilots::algorithm::Pid<float> _pid;
};

#pragma endregion

} // namespace breeze::chassis::mec
