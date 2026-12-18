/**
 * @file chassis_servo.hpp
 * @author River-zzZ25 (silver250928@outlook.com))
 * @brief 舵轮底盘模块相关配置定义
 * @version 0.1
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 *
 */
#pragma once

#include "breeze/models/control.hpp"
#include "breeze/models/device.hpp"
#include "breeze/models/utils.hpp"
#include "config.hpp"
#include <etl/array.h>
#include <ramen.hpp>

namespace breeze::chassis::servo
{
#pragma region config

/**
 * @brief 底盘电机位置
 *
 */
enum class MotorPosition : std::uint8_t
{
	LeftFront,   // 左前
	LeftBehind,  // 左后
	RightFront,  // 右前
	RightBehind, // 右后
};

constexpr auto MOTOR_POSITIONS = []() {
	using enum MotorPosition;

	return etl::array{
	    LeftFront,
	    LeftBehind,
	    RightFront,
	    RightBehind,
	};
}();

/**
 * @brief 底盘电机配置
 *
 */
// 轮毂电机配置
using WheelMotorConfig = models::IndexedEnumArray<MotorPosition, WheelConfig, MOTOR_POSITIONS>;
// 舵向电机配置
using SteeringMotorConfig = models::IndexedEnumArray<MotorPosition, SteeringConfig, MOTOR_POSITIONS>;

/**
 * @brief 舵轮底盘配置
 *
 */
struct MotorConfig
{
	WheelMotorConfig WheelMotor;
	SteeringMotorConfig SteeringMotor;
};

#pragma endregion

#pragma region control

/**
 * @brief 底盘控制
 *
 */
class Module
{
public:
	/**
	 * @brief Construct a new Module object
	 * @note 底盘初始化
	 *
	 * @param chassisConfig 底盘配置
	 * @param motorConfig 底盘电机配置
	 */
	Module(const Config& chassisConfig, const MotorConfig& motorConfig);

	~Module();
	Module(const Module&) = delete;
	Module& operator=(const Module&) = delete;

	/**
	 * @brief 重置底盘内部状态
	 *
	 */
	void Reset();

	/**
	 * @brief 底盘控制目标值接收接口
	 *
	 * @param ChassisCmd 底盘运动速度目标
	 * @param Workstate 底盘应有的工作状态
	 */
	ramen::Pushable<models::ChassisCmd, models::Workstate> Target;

	/**
	 * @brief 底盘周期性更新接口
	 *
	 */
	ramen::Pushable<> InTick;

	/**
	 * @brief 底盘电机反馈拉取接口
	 *
	 * @param MotorReport 电机的反馈
	 */
	// 轮毂电机
	ramen::Puller<models::MotorReport> WheelLeftFrontReport;   // 左前
	ramen::Puller<models::MotorReport> WheelLeftBehindReport;  // 左后
	ramen::Puller<models::MotorReport> WheelRightFrontReport;  // 右前
	ramen::Puller<models::MotorReport> WheelRightBehindReport; // 右后
	// 舵向电机
	ramen::Puller<models::MotorReport> SteeringLeftFrontReport;   // 左前
	ramen::Puller<models::MotorReport> SteeringLeftBehindReport;  // 左后
	ramen::Puller<models::MotorReport> SteeringRightFrontReport;  // 右前
	ramen::Puller<models::MotorReport> SteeringRightBehindReport; // 右后

	// TODO: 舵轮要修改，舵向要控位
	/**
	 * @brief 推送电机输出接口
	 * @note 全向轮底盘一般使用四个大疆电机，只支持力矩输出
	 *
	 * @param MotorControl 底盘电机控制
	 */
	// 轮毂电机
	ramen::Pusher<models::MotorControl> WheelLeftFrontTorque;   // 左前
	ramen::Pusher<models::MotorControl> WheelLeftBehindTorque;  // 左后
	ramen::Pusher<models::MotorControl> WheelRightFrontTorque;  // 右前
	ramen::Pusher<models::MotorControl> WheelRightBehindTorque; // 右后

	// 舵向电机

	// /**
	//  * @brief 推送底盘当前速度接口
	//  * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
	//  *
	//  * @param ChassisCmd 底盘当前速度
	//  *
	//  */
	// ramen::Pusher<models::ChassisCmd> CurrentSpeed;

private:
};

#pragma endregion

} // namespace breeze::chassis::servo
