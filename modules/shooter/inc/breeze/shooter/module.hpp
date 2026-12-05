/**
 * @file module.hpp
 * @author haito-Xiao (2565975695@qq.com)
 * @brief   发射模块接口
 * @version 0.1
 * @date 2026-11-08
 *
 * @copyright Copyright (c)  2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 *
 */

#pragma once

#include "config.hpp"
#include <breeze/models/control.hpp>
#include <breeze/models/device.hpp>
#include <cstddef>
#include <etl/array.h>
#include <ramen.hpp>
#include <utility>

namespace breeze::shooter
{

/**
 * @brief 常驻的发射模块, 通过外部 Tick 输入驱动 Shooter, 不持有线程
 * @tparam FricCount 摩擦轮数量, 最多 6 路, 当前实例化 2、3、6 路
 * @note 应用中只构造一个实例, 构造后处于 Sleep; 输入使用各自的最新值.
 *       连接端口后由单一周期源串行推送 Tick, 控制在推送者上下文执行.
 */
template <std::size_t FricCount>
class Module
{
	static_assert(FricCount >= 1 && FricCount <= 6);

public:
	/**
	 * @brief 发射模块输入
	 * @note MotorReport 保留电机原始极性; 拨盘反馈须由提供方换算为拨盘输出轴坐标,
	 *       保留标定零点, 角度可为多圈值, 模块内归一化至 [0, 360).
	 *       堵转状态由设备层判断与解除.
	 */
	struct Input
	{
		ramen::Pushable<breeze::models::MilliSeconds<float>> Tick; ///< 实际控制间隔(ms), 必须大于零
		ramen::Pushable<breeze::models::FiringIntent> Command; ///< 默认为 Sleep; 由应用层决定唤醒、待命或发射
		etl::array<ramen::Pushable<breeze::models::Rpm<float>>, FricCount> FricTargetSpeeds; ///< 逐轮目标转速大小, 非负
		ramen::Pushable<breeze::models::Rpm<float>> FeedTargetSpeed; ///< 连发目标转速大小, 非负; 零值暂停连发
		etl::array<ramen::Puller<breeze::models::MotorReport>, FricCount> FricFeedback{}; ///< 仅消费 Speed
		ramen::Puller<breeze::models::MotorReport> FeedFeedback{}; ///< 仅消费拨盘输出轴 Angle、Speed
		etl::array<ramen::Puller<bool>, FricCount> FricStuck{};
		ramen::Puller<bool> FeedStuck{};
	};

	/**
	 * @brief 发射模块输出
	 * @note 用于存储发射模块的输出数据。
	 */
	struct Output
	{
		etl::array<ramen::Pusher<float>, FricCount> FricOutput{}; ///< 摩擦轮力矩输出(N·m)
		ramen::Pusher<float> FeedOutput{};                        ///< 拨盘力矩输出(N·m)
	};

	Input In;     ///< 输入接口
	Output Out{}; ///< 输出接口

	/**
	 * @brief 构造常驻内部实现并绑定数据端口
	 *
	 * @param config 发射控制配置
	 */
	explicit Module(const ShooterConfig<FricCount>& config);

	Module(const Module&) = delete;
	Module(Module&&) = delete;
	Module& operator=(const Module&) = delete;
	Module& operator=(Module&&) = delete;

private:
	template <std::size_t... Indices>
	Module(const ShooterConfig<FricCount>& config, std::index_sequence<Indices...>);

	struct Impl;
	Impl* _impl{}; ///< 指向常驻的静态实现
};

} // namespace breeze::shooter
