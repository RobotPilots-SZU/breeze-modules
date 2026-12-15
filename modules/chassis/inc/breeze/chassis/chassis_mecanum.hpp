/**
 * @file chassis_mecanum.hpp
 * @author River-zzZ (silver250928@outlook.com)
 * @brief 麦轮底盘模块相关配置定义
 * @version 0.1.0
 * @date 2026-11-24
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 *
 */
#pragma once

#include "breeze/models/control.hpp"
#include "breeze/models/device.hpp"
#include "breeze/models/unit.hpp"
#include "config.hpp"
#include <cstddef>
#include <ramen.hpp>

namespace breeze::chassis::mecanum
{
#pragma region config

// TODO 后续改成枚举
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
	Module(Module&&) = delete;
	Module& operator=(Module&&) = delete;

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
	ramen::Puller<models::MotorReport> LeftFrontReport;   // 左前
	ramen::Puller<models::MotorReport> LeftBehindReport;  // 左后
	ramen::Puller<models::MotorReport> RightFrontReport;  // 右前
	ramen::Puller<models::MotorReport> RightBehindReport; // 右后

	/**
	 * @brief 推送电机输出接口
	 * @note 麦轮底盘一般使用四个大疆电机，只支持力矩输出
	 *
	 * @param MotorControl 底盘电机控制
	 */
	ramen::Pusher<models::MotorControl> LeftFrontTorque;   // 左前
	ramen::Pusher<models::MotorControl> LeftBehindTorque;  // 左后
	ramen::Pusher<models::MotorControl> RightFrontTorque;  // 右前
	ramen::Pusher<models::MotorControl> RightBehindTorque; // 右后

	/**
	 * @brief 推送底盘当前速度接口
	 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
	 *
	 * @param ChassisCmd 底盘当前速度
	 *
	 */
	ramen::Pusher<models::ChassisCmd> CurrentSpeed;

private:
	static constexpr int IMPL_SIZE = 384;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	struct Impl;
	Impl& _impl;
};

#pragma endregion

} // namespace breeze::chassis::mecanum
