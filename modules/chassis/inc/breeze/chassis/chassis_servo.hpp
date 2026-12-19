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
#include <cstddef>
#include <etl/array.h>
#include <ramen.hpp>

namespace breeze::chassis::servo
{
#pragma region config

/**
 * @brief 底盘轮毂电机位置
 *
 */
enum class WheelPosition : std::uint8_t
{
	LeftFront,   // 左前
	LeftBehind,  // 左后
	RightFront,  // 右前
	RightBehind, // 右后
};

constexpr auto WHEEL_POSITIONS = []() {
	using enum WheelPosition;

	return etl::array{
	    LeftFront,
	    LeftBehind,
	    RightFront,
	    RightBehind,
	};
}();

/**
 * @brief 轮毂电机模板
 *
 * @tparam T 数据类型
 */
template <typename T>
using WheelArray = models::IndexedEnumArray<WheelPosition, T, WHEEL_POSITIONS>;

/**
 * @brief 底盘舵向电机位置
 *
 */
enum class SteeringPosition : std::uint8_t
{
	LeftFront,   // 左前
	LeftBehind,  // 左后
	RightFront,  // 右前
	RightBehind, // 右后
};

constexpr auto STEERING_POSITIONS = []() {
	using enum SteeringPosition;

	return etl::array{
	    LeftFront,
	    LeftBehind,
	    RightFront,
	    RightBehind,
	};
}();

/**
 * @brief 舵向电机模板
 *
 * @tparam T 数据类型
 */
template <typename T>
using SteeringArray = models::IndexedEnumArray<SteeringPosition, T, STEERING_POSITIONS>;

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
	 * @param wheelConfig 底盘轮毂电机配置
	 * @param steeringConfig 底盘舵向电机配置
	 */
	Module(
	    const Config& chassisConfig,
	    const WheelArray<MotorConfig>& wheelConfig,
	    const SteeringArray<MotorConfig>& steeringConfig
	);

	~Module();
	Module(const Module&) = delete;
	Module& operator=(const Module&) = delete;

	/**
	 * @brief 底盘目标速度和工作状态接收接口
	 *
	 */
	ramen::Pushable<models::ChassisCmd, models::Workstate> TargetPort;

	/**
	 * @brief 底盘周期性更新接口
	 *
	 */
	ramen::Pushable<> TickPort;

	/**
	 * @brief 底盘轮毂电机反馈拉取接口
	 *
	 */
	WheelArray<ramen::Puller<models::MotorReport>> WheelReportPorts{};

	/**
	 * @brief 底盘舵向电机反馈拉取接口
	 *
	 */
	SteeringArray<ramen::Puller<models::MotorReport>> SteeringReportPorts{};

	/**
	 * @brief 推送轮毂电机控制指令接口
	 * @note 在线输出目标转速（rpm），离线输出零扭矩（0 N·m）卸力
	 *
	 */
	WheelArray<ramen::Pusher<models::MotorControl>> WheelControlPorts{};

	/**
	 * @brief 推送舵向电机控制指令接口
	 * @note 在线输出目标多圈角度（°），离线输出零扭矩（0 N·m）卸力
	 *
	 */
	SteeringArray<ramen::Pusher<models::MotorControl>> SteeringControlPorts{};

	/**
	 * @brief 推送底盘当前速度接口
	 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
	 *
	 */
	ramen::Pusher<models::ChassisCmd> CurrentSpeedPort;

private:
	static constexpr int IMPL_SIZE = ;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	struct Impl;
	Impl& _impl;
};

#pragma endregion

} // namespace breeze::chassis::servo
