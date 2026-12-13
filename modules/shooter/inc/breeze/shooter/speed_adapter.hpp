/**
 * @file speed_adapter.hpp
 * @brief 弹速自适应的独立数据流接口
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <breeze/models/game.hpp>
#include <breeze/models/unit.hpp>
#include <cstddef>
#include <etl/array.h>
#include <ramen.hpp>

namespace breeze::shooter
{

/**
 * @brief 弹速自适应端口集合, 不包含修正算法
 * @note 实现方通过聚合初始化绑定 In 回调; 所有输入由同一上下文串行推送.
 *       一次 ShotSpeed 推送代表一发新的有效测速, 不周期性重复推送旧样本.
 *       应用层负责选择当前发射模式的目标及基准转速, 并匹配测速对应的工况.
 *       修正后的目标仅输出给应用层或 Shooter, 不回接为基准转速.
 *       启用 CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER,
 *       并链接 breeze::module::shooter_speed_adapter 使用此接口.
 */
template <std::size_t FricCount>
struct SpeedAdapter
{
	static_assert(FricCount >= 1 && FricCount <= 6);

	struct Input
	{
		ramen::Pushable<breeze::models::BulletSpeed> TargetSpeed; ///< 期望弹速(m/s), 正值
		ramen::Pushable<breeze::models::BulletSpeed> ShotSpeed;   ///< 单发实测弹速(m/s), 正值; 每发推送一次
		etl::array<ramen::Pushable<breeze::models::Rpm<float>>, FricCount>
		    FricTargetSpeeds; ///< 逐轮基准转速大小(rpm), 非负
	};

	struct Output
	{
		etl::array<ramen::Pusher<breeze::models::Rpm<float>>, FricCount>
		    FricTargetSpeeds{}; ///< 修正后的逐轮目标转速大小(rpm)
	};

	Input In;
	Output Out{};
};

} // namespace breeze::shooter
