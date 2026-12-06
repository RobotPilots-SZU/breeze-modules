/**
 * @file chassis_mecanum.hpp
 * @author River-zzZ (silver250928@outlook.com)
 * @brief 全向轮底盘模块相关配置定义
 * @version 0.1.0
 * @date 2026-11-24
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 *
 */
#pragma once

#include "breeze/models/device.hpp"
#include "breeze/models/unit.hpp"
#include "config.hpp"
#include "ramen.hpp"
#include "robotpilots/algorithm/pid.hpp"
#include <etl/array.h>
#include <ramenx/logic.hpp>

namespace breeze::chassis::mecanum
{
#pragma region config

/**
 * @brief 底盘电机配置
 *
 */
struct MotorConfig
{
	WheelConfig LeftFront;   // 左前
	WheelConfig LeftBehind;  // 左后
	WheelConfig RightFront;  // 右前
	WheelConfig RightBehind; // 右后
};

/**
 * @brief 底盘电机反馈
 *
 */
struct MotorReport
{
	breeze::models::MotorReport LeftFront;   // 左前
	breeze::models::MotorReport LeftBehind;  // 左后
	breeze::models::MotorReport RightFront;  // 右前
	breeze::models::MotorReport RightBehind; // 右后
};

/**
 * @brief 底盘电机输出
 * @note 单位：扭矩 (N*m)
 *
 */
struct MotorOutput
{
	breeze::models::NewtonMeter<float> LeftFront;   // 左前
	breeze::models::NewtonMeter<float> LeftBehind;  // 左后
	breeze::models::NewtonMeter<float> RightFront;  // 右前
	breeze::models::NewtonMeter<float> RightBehind; // 右后
};

#pragma endregion

#pragma region control

/**
 * @brief 底盘控制
 *
 */
class Control
{
public:
	/**
	 * @brief Construct a new Motor object
	 * @note 底盘初始化
	 *
	 * @param chassisConfig 底盘配置
	 * @param motorConfig 底盘电机配置
	 */
	Control(const Config& chassisConfig, const MotorConfig& motorConfig);

	/**
	 * @brief 底盘控制输入
	 *
	 */
	struct ControlInput
	{
		MoveSpeed Target;                      // 底盘目标速度
		MotorReport Report;                    // 底盘电机反馈
		breeze::models::Seconds<float> Period; // 采样周期（秒）
	};

	/**
	 * @brief 重置底盘内部状态
	 *
	 */
	void Reset();

	/**
	 * @brief 底盘控制接收接口
	 *
	 * @param ControlInput 底盘控制输入
	 *
	 */
	ramen::Pushable<ControlInput> Input;

	/**
	 * @brief 推送电机输出接口
	 *
	 * @param MotorOutput 底盘电机输出力矩
	 */
	ramen::Pusher<MotorOutput> MotorTorque;

	/**
	 * @brief 推送底盘当前速度接口
	 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
	 *
	 * @param MoveSpeed 底盘当前速度
	 *
	 */
	ramen::Pusher<MoveSpeed> CurrentSpeed;

private:
	Config _chassisConfig;    // 底盘配置
	MotorConfig _motorConfig; // 底盘电机配置
	struct Pid
	{
		robotpilots::algorithm::Pid<float> LeftFront;
		robotpilots::algorithm::Pid<float> LeftBehind;
		robotpilots::algorithm::Pid<float> RightFront;
		robotpilots::algorithm::Pid<float> RightBehind;
		void Reset()
		{
			LeftFront.Reset();
			LeftBehind.Reset();
			RightFront.Reset();
			RightBehind.Reset();
		}
	} _pid; // 底盘电机pid控制器

	struct MotorRpmError // 底盘电机转速误差（rpm）
	{
		float LeftFront;
		float LeftBehind;
		float RightFront;
		float RightBehind;
	};
	MotorOutput PidUpdate(const MotorRpmError& error, float dt); // 底盘pid解算

	MoveSpeed SpeedSolve(const MotorReport& report) const; // 底盘当前速度解算

	void OutputUpdate(
	    const MoveSpeed& target,
	    const MotorReport& report,
	    breeze::models::Seconds<float> period
	); // 底盘电机输出更新
};

#pragma endregion

} // namespace breeze::chassis::mecanum
