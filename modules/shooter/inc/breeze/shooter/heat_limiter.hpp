/**
 * @file heat_limiter.hpp
 * @brief Shooter 热量与弹量限制配置
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <breeze/models/game.hpp>
#include <cassert>
#include <cstdint>

namespace breeze::shooter
{

/**
 * @brief 剩余热量分档配置; 系数均在 [0, 1] 内, 阈值从停止档到低档非递减.
 * @note 停射后拨盘仍可能向前对齐弹位, NoShootHeatValue 应预留该动作的热量.
 */
struct ShootHeatLimitConfig
{
	bool AllowShootCountEnable{}; ///< 为零弹量禁止开始单发和连发
	bool HeatLimitEnable{};       ///< 关闭时不分档, 目标速度原样输出
	float HighHeatSpeedCoefficient{1.0f};
	float LowHeatSpeedCoefficient{0.5f};      ///< 应用配置
	float VeryLowHeatSpeedCoefficient{0.25f}; ///< 应用配置
	std::uint16_t LowHeatValue{};             ///< 剩余热量不大于此值时进入低档
	std::uint16_t VeryLowHeatValue{};         ///< 剩余热量不大于此值时进入极低档
	std::uint16_t NoShootHeatValue{};         ///< 剩余热量不大于此值时禁止开始拨弹
};

/**
 * @brief 无跨周期状态的热量与弹量限制子模块, 由 Shooter 构造和调用.
 */
class HeatLimiter
{
public:
	struct Result
	{
		bool AllowShoot;
		float SpeedCoefficient;
	};

	explicit HeatLimiter(const ShootHeatLimitConfig& config)
	    : _config(config)
	{
		assert(config.NoShootHeatValue <= config.VeryLowHeatValue && config.VeryLowHeatValue <= config.LowHeatValue);
		assert(
		    config.HighHeatSpeedCoefficient >= 0.0f && config.HighHeatSpeedCoefficient <= 1.0f &&
		    config.LowHeatSpeedCoefficient >= 0.0f && config.LowHeatSpeedCoefficient <= 1.0f &&
		    config.VeryLowHeatSpeedCoefficient >= 0.0f && config.VeryLowHeatSpeedCoefficient <= 1.0f
		);
	}

	[[nodiscard]] Result Update(
	    breeze::models::Heat currentHeat,
	    breeze::models::Heat heatLimit,
	    breeze::models::AmmoCount ammoCount
	) const
	{
		const auto remainingHeat = heatLimit.Value > currentHeat.Value ? heatLimit.Value - currentHeat.Value : 0;
		if ((_config.AllowShootCountEnable && ammoCount.Value == 0) ||
		    (_config.HeatLimitEnable && remainingHeat <= _config.NoShootHeatValue))
		{
			return {false, 0.0f};
		}
		float coefficient = 1.0f;
		if (_config.HeatLimitEnable)
		{
			coefficient = remainingHeat <= _config.VeryLowHeatValue ? _config.VeryLowHeatSpeedCoefficient
			              : remainingHeat <= _config.LowHeatValue   ? _config.LowHeatSpeedCoefficient
			                                                        : _config.HighHeatSpeedCoefficient;
		}
		return {true, coefficient};
	}

private:
	const ShootHeatLimitConfig _config;
};

} // namespace breeze::shooter
