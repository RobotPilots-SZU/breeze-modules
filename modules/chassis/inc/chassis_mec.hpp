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
#include "chassis.hpp"
#include "chassis_motor.hpp"
#include "robotpilots/algorithm/pid.hpp"
#include <array>
#include <breeze/models/device.hpp>
#include <span>

namespace breeze::chassis::mec
{

#pragma region Config

/**
 * @brief 全向轮底盘配置
 *
 */
class Config
{
public:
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
	 * @brief 底盘电机配置
	 *
	 */
	class Motor
	{
	public:
		struct MotorConfig
		{
			MotorPosition Position;                         // 电机位置
			breeze::chassis::motor::Role::Wheel WheelMotor; // 电机信息
		};

		/**
		 * @brief Construct a new Motor object
		 *
		 * @param config
		 */
		Motor(const MotorConfig& config);

		/** @brief 获取电机位置及参数的只读引用 */
		const MotorConfig& GetConfig() const;

		/**
		 * @brief 机械模式pid计算
		 * @param error 误差
		 * @param dt 采样周期（秒）
		 * @return 机械模式pid输出
		 */
		float MecPidUpdate(float error, float dt);

		/**
		 * @brief 陀螺仪模式pid计算
		 * @param error 误差
		 * @param dt 采样周期（秒）
		 * @return 陀螺仪模式pid输出
		 */
		float GyroPidUpdate(float error, float dt);

	private:
		MotorConfig _config;
		robotpilots::algorithm::Pid<float> _mecPid;
		robotpilots::algorithm::Pid<float> _imuPid;
	};

	/**
	 * @brief 传入电机配置信息
	 *
	 * @param motor 电机配置信息
	 */
	void SetMotorConfig(std::span<Motor, 4> motor);
};

class Control
{
public:
	/**
	 * @brief 底盘电机反馈
	 *
	 */
	struct MotorReport
	{
		Config::MotorPosition Position;     // 位置
		breeze::models::MotorReport Report; // 反馈
	};

	/**
	 * @brief 底盘电机输出
	 *
	 */
	struct MotorOutput
	{
		Config::MotorPosition Position;      // 位置
		breeze::models::MotorControl Torque; // 力矩
	};

	/**
	 * @brief 底盘电机输出更新
	 *
	 * @param target 底盘目标速度
	 * @param mode 底盘模式
	 * @param report 电机反馈
	 * @param period 采样周期（秒）
	 * @return std::array<MotorOutput, 4>
	 */
	std::array<MotorOutput, 4> MotorOutputUpdate(
	    breeze::chassis::Control::Target& target,
	    breeze::chassis::Control::Mode mode,
	    std::span<const MotorReport, 4> report,
	    breeze::models::Seconds<float> period
	);
};

#pragma endregion

} // namespace breeze::chassis::mec
