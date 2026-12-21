/**
 * @file heat_limiter.hpp
 * @brief Shooter 热量与弹量限制实现
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <breeze/models/game.hpp>
#include <breeze/shooter/config.hpp>
#include <cassert>

namespace breeze::shooter
{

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
