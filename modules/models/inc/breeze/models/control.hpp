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

#include "id.hpp"
#include "unit.hpp"
#include <cstdint>
#include <etl/variant.h>
#include <optional>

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
	None,
	Gyro,       ///< 陀螺仪模式
	Mechanical, ///< 机械模式
};

/**
 * @brief 云台精确姿态控制命令
 * @note 通常来自于视觉上位机
 *
 */
struct GimbalPrecisePostureCmd : ControlCmd
{
	Degree<float> YawPos;           ///< 目标Yaw角 (deg), 0表示正前方, 向左转头为正
	Degree<float> PitchPos;         ///< 目标Pitch角 (deg), 0表示世界系水平, 向上为正

	Degree<float> YawSpeed;      ///< 目标Yaw角速度 (deg/s)
	Degree<float> PitchSpeed;    ///< 目标Pitch角速度 (deg/s)

	Degree<float> YawAccel;      ///< 目标Yaw角加速度 (deg/s^2)
	Degree<float> PitchAccel;    ///< 目标Pitch角加速度 (deg/s^2)

	Degree<float> YawCurrent;    ///< 理论上当前的Yaw角 (deg)
	Degree<float> PitchCurrent;  ///< 理论上当前的Pitch角 (deg)

	MilliSeconds<float> DelayTime; ///< 延时执行时间 (ms)

	bool operator==(const GimbalPrecisePostureCmd&) const = default;
};

/**
 * @brief 云台简单姿态控制命令
 * @note 通常来自遥控和自定义客户端
 * 
 */
struct GimbalSimplePostureCmd : ControlCmd
{
	/**
	 * @brief 控制类型
	 * 
	 */
	enum class ControlKind : std::uint8_t
	{
		Position, ///< 位置(角度)控制
		Speed ///< 速度控制
	};

	ControlKind Kind;

	Degree<float> Yaw;
	Degree<float> Pitch;

	bool operator==(const GimbalSimplePostureCmd&) const = default;
};

/**
 * @brief 云台特定模式控制命令
 * @note 部分车型才有这些控制模式
 *
 */
struct GimbalModeCmd : ControlCmd
{
	bool Tunnel; ///< 是否过洞(缩云台)
	bool Patrol; ///< 是否进入巡逻模式
	bool operator==(const GimbalModeCmd&) const = default;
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
 * @brief n连发命令参数 (0停止连发, 1单发, >1为n连发)
 *
 */
struct ShootCount
{
	std::uint32_t Value;
	bool operator==(const ShootCount&) const = default;
};

/**
 * @brief 持续连发命令参数 (true无限连发, false停止连发)
 *
 */
struct ShootConstant
{
	bool Enable;
	bool operator==(const ShootConstant&) const = default;
};

/**
 * @brief 发射控制命令 (通常视觉用)
 *
 */
struct ShootCmd : ControlCmd
{
	etl::variant<ShootCount, ShootConstant> Type;
	bool operator==(const ShootCmd&) const = default;

	constexpr auto* Count() noexcept { return etl::get_if<ShootCount>(&Type); }
	constexpr auto* Count() const noexcept { return etl::get_if<ShootCount>(&Type); }

	constexpr auto* Constant() noexcept { return etl::get_if<ShootConstant>(&Type); }
	constexpr auto* Constant() const noexcept { return etl::get_if<ShootConstant>(&Type); }
};

/**
 * @brief 底盘控制命令 (上电坐标系)
 * @note Vec2: X 上电系右边为正 (m/s)
 *             Y 上电系前方为正 (m/s)
 *
 */
struct ChassisControlCmd : ControlCmd
{
	Vec2<Meter<float>> Speed{}; ///< 上电系X、Y方向目标速度 (m/s)
	std::optional<bool> Spin; ///< 是否开启小陀螺
	bool operator==(const ChassisControlCmd&) const = default;
};

} // namespace breeze::models
