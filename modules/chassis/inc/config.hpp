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

#include <breeze/models/unit.hpp>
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
 * @brief 正方向
 * @note 电机正方向：底盘向前移动时电机的转动方向
 *
 */
enum class PositiveDirection : std::uint8_t
{
	Clockwise,        // 顺时针
	CounterClockwise, // 逆时针
};

/**
 * @brief 电机减速比
 *
 */
struct MotorReductionRatio
{
	uint8_t ReductionRatio;
};

/**
 * @brief 轮毂电机
 *
 */
struct WheelConfig
{
	PositiveDirection Direction;        // 电机转动正方向
	MotorReductionRatio ReductionRatio; // 电机减速比
	// 速度环
	PidConfig SpeedPid; // 速度环pid参数
};

/**
 * @brief 舵向电机
 *
 */
struct SteeringConfig
{
	PositiveDirection Direction;        // 电机转动正方向
	MotorReductionRatio ReductionRatio; // 电机减速比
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
	PositiveDirection Direction;        // 电机转动正方向
	MotorReductionRatio ReductionRatio; // 电机减速比
	// 速度环
	PidConfig SpeedPid; // 速度环pid参数
	// 角度环
	PidConfig AnglePid; // 角度环pid参数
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
	breeze::models::Meter<float> ChassisRadius; // 底盘半径
};

/**
 * @brief 底盘运动速度
 * @note 单位：米/秒
 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
 *
 */
struct MoveSpeed
{
	breeze::models::Meter<float> Vx;    // x方向速度（向右为正）
	breeze::models::Meter<float> Vy;    // y方向速度（向前为正）
	breeze::models::Meter<float> Cycle; // 小陀螺旋转速度（逆时针为正）
};

#pragma endregion

} // namespace breeze::chassis