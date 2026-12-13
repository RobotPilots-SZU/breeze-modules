/**
 * @file control.hpp
 * @author vix_hentx (w1084349470@outlook.com)
 * @brief 机器人控制相关 数据模型 与 指令
 * @note 这个 model 旨在统一上位机, 板间通信等等的机器人控制逻辑表示, 以及用于对控制的抽象, 联系modules中各种控车板块.
 * @version 0.1
 * @date 2026-10-26
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include "unit.hpp"
#include <cstdint>

namespace breeze::models
{

/**
 * @brief 运动模式类别
 *
 */
enum class MotionMode : std::uint8_t
{
	None,
	Spin,      ///< 小陀螺
	HyperSpin, ///< 大陀螺
	StepUp,    ///< 上台阶
	StepDown,  ///< 下台阶
	Launch,    ///< 飞坡
	Jump       ///< 跳跃
};

/**
 * @brief 工作状态
 *
 */
enum class Workstate : std::uint8_t
{
	Online,  // 在线
	Offline, // 离线
};

/**
 * @brief 机器人控制命令的Tag类型, 无内容.
 *
 */
struct ControlCmd
{
	bool operator==(const ControlCmd&) const = default;
};

/**
 * @brief 云台控制模式
 *
 */
enum class GimbalControlMode : std::uint8_t
{
	Sleep,      ///< 失能模式
	Gyro,       ///< 陀螺仪模式
	Mechanical, ///< 机械模式
	Hole,       ///< 狗洞模式
};

/**
 * @brief 控云台命令
 *
 */
struct GimbalCmd : ControlCmd
{
	GimbalControlMode Mode; ///< 云台控制模式
	Posture Target;         ///< 目标姿态
	bool operator==(const GimbalCmd&) const = default;
};

/**
 * @brief 底盘控制模式
 *
 */
enum class ChassisControlMode : std::uint8_t
{
	None,
	Speed,   ///< 速度Pid闭环
	Position ///< 位置Pid闭环
};

/**
 * @brief 底盘运动控制
 * @note Vec2: X x方向速度（向右为正）
 *			   Y y方向速度（向前为正）
 *		 Cycle: 小陀螺旋转速度（逆时针为正）
 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
 *
 */
struct ChassisCmd : ControlCmd
{
	Vec2<Meter<float>> Speed; ///< 底盘X，Y方向速度（米/秒）
	Degree<float> Cycle;      ///< 小陀螺旋转速度（度/秒）
	bool operator==(const ChassisCmd&) const = default;
};

/**
 * @brief 开火模式(实际上是弹速控制)
 *
 */
enum class FiringMode : std::uint8_t
{
	Normal, ///< 普通模式
	Lob     ///< 吊射模式
};

/**
 * @brief 开火意图
 *
 */
enum class FiringIntent : std::uint8_t
{
	Sleep,		 ///< 卸力，退出发射状态
	Idle,        ///< 停止射击
	Once,        ///< 单发
	Continuosly, ///< 连发
};

/**
 * @brief 射击命令.
 * @note 目前计划是点完就自动处理拨盘和摩擦轮.
 *
 */
struct ShooterCmd : ControlCmd
{
	FiringMode Mode;
	FiringIntent Intent;
	bool operator==(const ShooterCmd&) const = default;
};

} // namespace breeze::models
