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
#include "breeze/models/utils.hpp"
#include "config.hpp"
#include <cstddef>
#include <etl/array.h>
#include <ramen.hpp>

namespace breeze::chassis::mecanum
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
using MotorConfig = models::IndexedEnumArray<MotorPosition, WheelConfig, MOTOR_POSITIONS>;

/**
 * @brief 底盘电机反馈拉取
 *
 * @param models::MotorReport 电机的反馈
 */
using MotorReportPorts = models::IndexedEnumArray<MotorPosition, ramen::Puller<models::MotorReport>, MOTOR_POSITIONS>;

/**
 * @brief 推送电机输出
 *
 * @param models::MotorControl 底盘电机控制
 */
using MotorControlPorts = models::IndexedEnumArray<MotorPosition, ramen::Pusher<models::MotorControl>, MOTOR_POSITIONS>;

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
	 * @param models::ChassisCmd 底盘运动速度目标
	 * @param models::Workstate 底盘应有的工作状态
	 */
	ramen::Pushable<models::ChassisCmd, models::Workstate> TargetPort;

	/**
	 * @brief 底盘周期性更新接口
	 *
	 */
	ramen::Pushable<> InTickPort;

	/**
	 * @brief 底盘电机反馈拉取接口
	 *
	 */
	MotorReportPorts ReportPorts{};

	/**
	 * @brief 推送电机输出接口
	 * @note 麦轮底盘一般使用四个大疆电机，只支持力矩输出
	 *
	 */
	MotorControlPorts ControlPorts{};

	/**
	 * @brief 推送底盘当前速度接口
	 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
	 *
	 * @param models::ChassisCmd 底盘当前速度
	 *
	 */
	ramen::Pusher<models::ChassisCmd> CurrentSpeedPort;

private:
	static constexpr int IMPL_SIZE = 384;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	struct Impl;
	Impl& _impl;
};

#pragma endregion

} // namespace breeze::chassis::mecanum
