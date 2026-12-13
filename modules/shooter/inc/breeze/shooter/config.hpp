/**
 * @file config.hpp
 * @author haito-Xiao (2565975695@qq.com)
 * @brief	发射模块配置文件
 * @version 0.1
 * @date 2026-11-08
 *
 * @copyright Copyright (c)  2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 *
 */

#pragma once

#include <breeze/shooter/heat_limiter.hpp>
#include <cstddef>
#include <cstdint>
#include <etl/array.h>
#include <etl/span.h>
#include <etl/variant.h>
#include <robotpilots/algorithm/pid.hpp>

namespace breeze::shooter
{

/**
 * @brief 电机方向枚举
 *
 */
enum class MotorDirection : std::uint8_t
{
	None,    ///< 初始状态
	Forward, ///< 正转
	Reverse, ///< 反转
};

/**
 * @brief PID 配置: 算法库 PID 本体与输出限幅
 * @note 增益与积分/微分状态都在 Pid 里, 在线修改 Pid._config 即生效.
 *       Pid 的 IntegralLimit 直接参与内部 clamp(value, -limit, limit),
 *       填 0 会把积分永久压成 0; 需要不限幅必须填 std::numeric_limits<float>::infinity().
 */
struct PidConfig
{
	robotpilots::algorithm::Pid<float> Pid{{}}; ///< PID 本体, 保存增益(Kp/Ki/Kd)与积分/微分状态
	float MaxOutput{};                          ///< 输出幅值上限, 0 表示不限幅; 速度环为 N·m, 拨盘位置环为 °/s
};

/**
 * @brief 摩擦轮转速就绪配置
 *
 */
struct FricReadyConfig
{
	float SpeedRatio{};   ///< 相对容差比例, 取值 0~1, 乘以目标转速得到容差(rpm)
	float MinTolerance{}; ///< 绝对容差下限(rpm)
	float MinTarget{};    ///< 判定下限(rpm), 目标低于该值时不判 Ready
};

/**
 * @brief 摩擦轮配置结构体
 *
 */
struct FricConfig
{
	MotorDirection Direction{};    ///< 电机方向
	PidConfig Pid{};               ///< 电机pid配置
	FricReadyConfig ReadyConfig{}; ///< 转速就绪配置
};

/**
 * @brief 拨盘复位配置
 *
 */
struct FeedResetConfig
{
	float ResetSpeed{};           ///< 唤醒复位速度(°/s), 必须非零; 负值为退弹方向
	std::uint16_t ResetTimeOut{}; ///< 复位超时时间(ms)
};

/**
 * @brief 相对等距弹位, 以复位完成位置为基准
 *
 */
struct RelativeFeedPosition
{
	float Step{};            ///< 相邻弹位的拨盘轴位移(度), 大于 0 且不超过 180
	FeedResetConfig Reset{}; ///< 每次唤醒执行机械复位, 完成后建立弹位基准
};

/**
 * @brief 绝对单圈弹位表
 * @note 表值与反馈使用同一输出轴坐标, 角度在 [0, 360) 内, 不做极性转换.
 *       Positions 非空, 应用层按实际拨弹顺序传入, 下一项为下一发, 上一项为上一发.
 *       首尾循环, 相邻弹位沿 Direction 指定的拨弹方向间隔不超过 180 度.
 *       表的底层数组须在 Feed 生命周期内保持有效且不修改.
 */
struct AbsoluteFeedPosition
{
	etl::span<const float> Positions{}; ///< 一圈内按拨弹顺序排列的拨盘轴弹位(度)
};

using FeedPositionConfig = etl::variant<RelativeFeedPosition, AbsoluteFeedPosition>;

/**
 * @brief 拨弹配置
 *
 */
struct FeedShootConfig
{
	std::uint16_t ShootTimeOut{};              ///< 单次拨弹超时时间(ms)
	std::uint16_t HandleStuckReverseTimeout{}; ///< 处理堵转反转超时时间(ms)
	std::uint16_t HandleStuckReloadTimeout{};  ///< 处理堵转复位重载超时时间(ms)
	float PositionTolerance{};                 ///< 目标位置到位容差(度)
	std::uint8_t RetryMaxCount{1};             ///< 一轮清堵允许的重载堵转次数, 取值 1~255
};
/**
 * @brief 拨盘配置结构体
 *
 */
struct FeedConfig
{
	MotorDirection Direction;                            ///< 拨盘电机安装方向
	PidConfig PositionPid;                               ///< 位置环配置, 输入角度误差(°), 输出目标角速度(°/s)
	PidConfig PositionSpeedPid;                          ///< 位置环的速度内环配置, 输入误差(°/s), 输出力矩(N·m)
	PidConfig SpeedPid;                                  ///< 复位与连发使用的独立速度环配置, 输入误差(°/s), 输出力矩(N·m)
	FeedPositionConfig Position{RelativeFeedPosition{}}; ///< 相对等距弹位或绝对单圈弹位表
	FeedShootConfig Shoot;                               ///< 拨弹配置
};

/**
 * @brief 发射模块配置
 *
 * @tparam FricCount
 */
template <std::size_t FricCount>
struct ShooterConfig
{
	etl::array<FricConfig, FricCount> FricConf{}; ///< 摩擦轮配置
	float FricReverseSpeed{};                     ///< 整组清堵反转速度大小(rpm), 正值
	FeedConfig FeedConf{};                        ///< 拨盘配置
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
	/// 必须显式提供; 仅在构造 Module/Shooter 时读取, 子模块保存配置副本.
	const ShootHeatLimitConfig& HeatLimitConf;
#endif
};

} // namespace breeze::shooter
