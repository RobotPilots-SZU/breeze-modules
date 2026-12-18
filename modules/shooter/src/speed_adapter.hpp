/**
 * @brief 逐发弹速记录和摩擦轮转速修正
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <algorithm>
#include <atomic>
#include <breeze/shooter/config.hpp>
#include <cassert>
#include <cmath>
#include <etl/circular_buffer.h>

namespace breeze::shooter
{

class SpeedAdapter
{
public:
	explicit SpeedAdapter(const ShootSpeedAdaptConfig& config)
	    : _config(config)
	{
		assert(
		    _config.IdealSpeedMin > 0.0f && _config.IdealSpeedMin <= _config.IdealSpeedMax &&
		    _config.IdealSpeedMax < _config.OverSpeedThreshold && std::isfinite(_config.OverSpeedThreshold)
		);
	}

	/// 单一测速源串行调用, 相同数值的两次推送也分别记录.
	void RecordShot(breeze::models::BulletSpeed speed)
	{
		if (std::isfinite(speed.Value) && speed.Value > 0.0f)
		{
			_history.push(speed.Value);
			// 预留算法位置. 后续根据 _config 和 _history 更新 _offsetRpm.
		}
	}

	/// 各轮共享本周期的修正量, 零目标保持停轮.
	template <std::size_t N>
	[[nodiscard]] etl::array<float, N> Apply(const etl::array<float, N>& baseline) const
	{
		const float offset = _offsetRpm.load(std::memory_order_relaxed);
		etl::array<float, N> targets{};
		for (std::size_t i = 0; i < N; ++i)
		{
			targets[i] = baseline[i] > 0.0f ? std::max(0.0f, baseline[i] + offset) : 0.0f;
		}
		return targets;
	}

private:
	friend struct SpeedAdapterTest;
	const ShootSpeedAdaptConfig _config;
	etl::circular_buffer<float, 10> _history;
	std::atomic<float> _offsetRpm{0.0f};
};

} // namespace breeze::shooter
