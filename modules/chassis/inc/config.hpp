/**
 * @file config.hpp
 * @author River-zzZ (silver250928@outlook.com)
 * @brief 底盘模块通用配置
 * @version 0.1.0
 * @date 2026-11-24
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 *
 */
#pragma once

#include <cstdint>

namespace breeze::chassis
{

#pragma region pid

/**
 * @brief 底盘电机pid配置
 *
 */
struct PidConfig
{
	float Kp; // 比例系数
	float Ki; // 积分系数
	float Kd; // 微分系数

	float InputDeadband;      // 输入死区, <= 0 表示不启用
	float MaxOutput;          // 最大输出, <= 0 表示不限幅
	float MaxIntegral;        // 最大积分, <= 0 表示不限幅
	float IntegralSeparation; // 积分分离值, <= 0 表示不启用
};

#pragma endregion

#pragma region motor

/**
 * @brief 电机转动正方向
 *
 */
enum class Direction : std::uint8_t
{
	Clockwise,        // 顺时针
	CounterClockwise, // 逆时针
};

/**
 * @brief 轮毂电机
 *
 */
struct WheelConfig
{
	Direction Direction; // 电机转动正方向
	// 速度环
	PidConfig SpeedPid; // 速度环pid参数
};

/**
 * @brief 舵向电机
 *
 */
struct SteeringConfig
{
	Direction Direction; // 电机转动正方向
	// 速度环
	PidConfig SpeedPid; // 速度环pid参数
	// 角度环
	PidConfig AnglePid; // 角度环pid参数
};

/**
 * @brief 关节电机
 *
 */
struct JointConfig
{
	Direction Direction; // 电机转动正方向
	// 速度环
	PidConfig SpeedPid; // 速度环pid参数
	// 角度环
	PidConfig AnglePid; // 角度环pid参数
};

#pragma endregion

#pragma region chassis

/**
 * @brief 小陀螺信息
 *
 */
struct CycleConfig
{
	float Target;   // 小陀螺目标速度 m/s（逆时针为正）
	float MaxSpeed; // 小陀螺最大速度
};

/**
 * @brief 底盘运动目标
 *
 */
struct Target
{
	float Vx;    // x方向速度（向右为正）
	float Vy;    // y方向速度（向前为正）
	float Cycle; // 小陀螺旋转速度（逆时针为正）
};

/**
 * @brief 底盘当前速度
 *
 */
struct CurrentSpeed
{
	float Vx;    // X方向（向右为正）
	float Vy;    // Y方向（向前为正）
	float Cycle; // 小陀螺旋转速度（逆时针为正）
};

#pragma endregion

} // namespace breeze::chassis