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
#include <breeze/models/game.hpp>
#include <cstddef>
#include <etl/array.h>
#include <ramen.hpp>
#include <utility>

namespace breeze::shooter
{

/**
 * @brief 常驻的发射模块, 通过外部 Tick 输入驱动 Shooter, 不持有线程
 * @tparam FricCount 摩擦轮数量, 最多 6 路, 当前实例化 2、3、6 路
 * @note 应用中只构造一个实例, 构造后处于 Sleep; 除逐发测速外, 输入使用各自的最新值.
 *       连接端口后由单一周期源串行触发 Tick, 控制在触发者上下文执行, Sleep 时也须继续触发.
 *       dt 由相邻 Update 的硬件计数差计算, 单位为秒; 首次或零间隔调用不读取反馈、不推送输出.
 *       相邻调用间隔须小于 32 位硬件计数器的完整回绕周期.
 */
template <std::size_t FricCount>
class Module
{
	static_assert(FricCount >= 1 && FricCount <= 6);

public:
	/**
	 * @brief 发射模块输入
	 * @note 反馈保留电机原始极性; 拨盘反馈须由提供方换算为拨盘输出轴坐标,
	 *       模块将反馈转速从 rpm 转为 °/s; 保留标定零点, 多圈角度归一化至 [0, 360).
	 *       堵转状态由设备层判断与解除.
	 *       启用限制时, 应用须在 Tick 前提供热量与弹量数据; 热量与弹量只保存最新值.
	 *       热量与弹量端口始终存在; 关闭热量限制功能时忽略对应输入.
	 */
	struct Input
	{
		ramen::Pushable<> Tick;                                ///< 触发一次更新, 在 Update 入口测量实际间隔
		ramen::Pushable<breeze::models::FiringIntent> Command; ///< 默认为 Sleep; 由应用层决定唤醒、待命或发射
		etl::array<ramen::Pushable<breeze::models::Rpm<float>>, FricCount> FricTargetSpeeds; ///< 逐轮目标转速大小, 非负
		ramen::Pushable<float> FeedTargetSpeed;                     ///< 连发目标角速度大小(°/s), 非负; 零值暂停连发
		ramen::Pushable<breeze::models::Heat> CurrentHeat;          ///< 当前热量, 默认零
		ramen::Pushable<breeze::models::Heat> HeatLimit;            ///< 热量上限, 默认零
		ramen::Pushable<breeze::models::AmmoCount> AllowShootCount; ///< 剩余弹量, 默认零
		ramen::Pushable<breeze::models::BulletSpeed>
		    ShotSpeed; ///< 开启弹速自适应时必须连接, 由单一数据源逐发推送(m/s), 关闭时忽略.
		etl::array<ramen::Puller<breeze::models::MotorReport>, FricCount> FricFeedback{}; ///< 仅消费 Speed
		ramen::Puller<breeze::models::MotorReport> FeedFeedback{}; ///< 拨盘输出轴角度(°)、转速(rpm)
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
