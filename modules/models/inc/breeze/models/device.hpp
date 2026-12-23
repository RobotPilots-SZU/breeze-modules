/**
 * @file device.hpp
 * @author vix_hentx (w1084349470@outlook.com)
 * @brief 对各种设备的数据建模, 常用于算法与模块的解耦, 以及方便通信协议的转换.
 * @version 0.1
 * @date 2026-11-09
 *
 * @copyright Copyright (c) 2026
 *
 */
#pragma once

#include "unit.hpp"
#include <cstdint>
#include <etl/variant.h>
#include <optional>

namespace breeze::models
{

#pragma region IMU

/**
 * @brief IMU处理后的数据 (角度相关)
 *
 */
struct ImuAngularReport
{
	/**
	 * @brief 姿态的角度
	 *
	 */
	Degree<float> Yaw, Roll, Pitch;
	/**
	 * @brief 姿态的变化速率(角速度)
	 *
	 */
	Degree<float> YawRate, RollRate, PitchRate;
	bool operator==(const ImuAngularReport&) const = default;
};

/**
 * @brief IMU处理后的数据 (机体)
 *
 */
struct ImuBodyReport
{
	/**
	 * @brief 三个轴方向的加速度. 单位: m/s^2
	 * @par 参数极性的定义
	 *
	 * X, Y. 目前暂时未定义极性, 由对应模块自行定义.
	 * Z 默认规定: 向上为正.
	 */
	Meter<float> XAcc, YAcc, ZAcc;
	bool operator==(const ImuBodyReport&) const = default;
};

#pragma endregion

#pragma region Motor

/**
 * @brief 电机的反馈
 *
 */
struct MotorReport
{
	/**
	 * @brief 多圈编码角度值，来自编码器，跟随编码器零点
	 *
	 */
	MultiTurnDegree<float> Angle;
	/**
	 * @brief 转速
	 *
	 */
	Rpm<float> Speed;
	/**
	 * @brief 当前输出扭矩
	 *
	 */
	NewtonMeter<float> Torque;
	/**
	 * @brief 温度
	 *
	 */
	Celsius<int16_t> Temperature;

	bool operator==(const MotorReport&) const = default;
};

/**
 * @brief 电机控制指令
 * @note 目前计划是优先使用电机驱动的目标控制方式, 如果没有, 才走软件Pid走扭矩
 *
 */
struct MotorControl : public etl::variant<NewtonMeter<float>, MultiTurnDegree<float>, Rpm<float>>
{
	using Base = etl::variant<NewtonMeter<float>, MultiTurnDegree<float>, Rpm<float>>;
	using Base::variant;
	using Base::operator=;
	bool operator==(const MotorControl&) const = default;
	/**
	 * @brief 输出扭矩
	 * @return 扭矩指针, 可空
	 *
	 */
	constexpr auto* Torque() noexcept { return etl::get_if<NewtonMeter<float>>(this); }
	constexpr auto* Torque() const noexcept { return etl::get_if<NewtonMeter<float>>(this); }

	/**
	 * @brief 目标多圈角度；也支持用同一类型表示单圈目标。仅支持单圈的位置接口取等价圈内角，不保留圈数。
	 * @return 角度指针, 可空
	 *
	 */
	constexpr auto* Angle() noexcept { return etl::get_if<MultiTurnDegree<float>>(this); }
	constexpr auto* Angle() const noexcept { return etl::get_if<MultiTurnDegree<float>>(this); }

	/**
	 * @brief 目标转速
	 * @return 转速指针, 可空
	 *
	 */
	constexpr auto* Speed() noexcept { return etl::get_if<Rpm<float>>(this); }
	constexpr auto* Speed() const noexcept { return etl::get_if<Rpm<float>>(this); }
};

#pragma endregion

#pragma region Chassis

/**
 * @brief 底盘状态报告
 *
 */
struct ChassisReport
{
	Vec2<Meter<float>> Speed; ///< 相对于正前方速度 (m/s), X 向右为正, Y 向前为正
	Degree<float> Yaw;        ///< 相对于上电系的 yaw (deg)
	bool Spin;                ///< 是否小陀螺
	bool operator==(const ChassisReport&) const = default;
};

#pragma endregion

#pragma region Gimbal

/**
 * @brief 云台状态报告
 *
 */
struct GimbalReport
{
	Degree<float> YawEncoder{};   ///< 底盘电机编码值的 yaw
	Degree<float> YawImu{};       ///< IMU 的 yaw, 相对imu上电坐标系
	Degree<float> Pitch{};        ///< 枪管 pitch, 相对重力

	std::optional<bool> Tunnel; ///< 过洞模式
	std::optional<bool> Patrol; ///< 巡逻模式
	bool operator==(const GimbalReport&) const = default;
};

#pragma endregion

} // namespace breeze::models
