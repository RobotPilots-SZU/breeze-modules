/**
 * @file config.hpp
 * @author River-zzZ25 (silver250928@outlook.com)
 * @brief 底盘模块通用配置
 * @version 0.1.0
 * @date 2026-11-24
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 *
 */
#pragma once

#include <breeze/models/unit.hpp>
#include <cstdint>

namespace breeze::chassis
{

#pragma region motor

/**
 * @brief 正方向
 * @note 轮毂电机：底盘向前移动时电机的转动方向
 * 		 舵向电机：电机编码器值增大的方向
 * 		 关节电机：
 *
 */
enum class PositiveDirection : std::uint8_t
{
	Clockwise,        // 顺时针
	CounterClockwise, // 逆时针
};

/**
 * @brief 电机配置
 *
 */
struct MotorConfig
{
	PositiveDirection Direction; // 电机转动正方向
};

#pragma endregion

#pragma region chassis

/**
 * @brief 底盘基本信息
 * @note 单位：米
 *
 */
struct Config
{
	breeze::models::Meter<float> WheelRadius;   // 轮子半径
	breeze::models::Meter<float> ChassisRadius; // 底盘旋转半径
};

#pragma endregion

} // namespace breeze::chassis