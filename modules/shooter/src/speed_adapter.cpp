/**
 * @brief 根据逐发弹速反馈修正摩擦轮转速
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#include "speed_adapter.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace breeze::shooter
{
namespace
{
/**
 * @brief 根据初速误差绝对值（m/s）选择比例系数，单位为 rpm/(m/s)。
 */
[[nodiscard]] constexpr float GainForError(const ShootSpeedAdaptConfig& config, float absoluteError)
{
	if (absoluteError < config.SmallErrorThreshold)
	{
		return config.SmallErrorGain;
	}
	if (absoluteError < config.LargeErrorThreshold)
	{
		return config.MediumErrorGain;
	}
	return config.LargeErrorGain;
}
} // namespace

SpeedAdapter::SpeedAdapter(const ShootSpeedAdaptConfig& config)
    : _config(config)
{
	assert(
	    std::isfinite(config.TargetSpeed) && config.MinFeedbackSpeed >= 0.0f &&
	    config.MinFeedbackSpeed < config.TargetSpeed
	);
	assert(
	    std::isfinite(config.LargeErrorThreshold) && config.SmallErrorThreshold > 0.0f &&
	    config.SmallErrorThreshold < config.LargeErrorThreshold
	);
	assert(std::isfinite(config.SmallErrorGain) && config.SmallErrorGain >= 0.0f);
	assert(std::isfinite(config.MediumErrorGain) && config.MediumErrorGain >= 0.0f);
	assert(std::isfinite(config.LargeErrorGain) && config.LargeErrorGain >= 0.0f);
	assert(std::isfinite(config.MaxAdjustmentRpm) && config.MaxAdjustmentRpm > 0.0f);
	assert(
	    std::isfinite(config.FricSpeedMax) && config.FricSpeedMin >= 0.0f && config.FricSpeedMin < config.FricSpeedMax
	);
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER_DEBUG
	assert(std::isfinite(config.OverSpeedThreshold) && config.OverSpeedThreshold > 0.0f);
#endif
}

float SpeedAdapter::LimitBaseline(float rpm) const
{
	if (!std::isfinite(rpm) || rpm <= 0.0f || rpm < _config.FricSpeedMin)
	{
		return 0.0f;
	}
	return std::min(rpm, _config.FricSpeedMax);
}

void SpeedAdapter::Reset(etl::span<const float> baseline)
{
	float minOffset = -_config.FricSpeedMax;
	float maxOffset = _config.FricSpeedMax;
	bool running = false;
	for (const float rpm : baseline)
	{
		const float target = LimitBaseline(rpm);
		assert(target == rpm);
		if (target == 0.0f)
		{
			continue;
		}

		// 对所有运行轮取可用修正范围的交集。
		minOffset = std::max(minOffset, _config.FricSpeedMin - target);
		maxOffset = std::min(maxOffset, _config.FricSpeedMax - target);
		running = true;
	}

	K_SPINLOCK(&_lock)
	{
		_running = running;
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER_DEBUG
		_clearHistory = true;
#endif
		_minOffset = minOffset;
		_maxOffset = maxOffset;
		_offsetRpm.store(0.0f, std::memory_order_relaxed);
	}
}

void SpeedAdapter::RecordShot(breeze::models::BulletSpeed speed)
{
	const float initialSpeed = speed.Value;
	if (!std::isfinite(initialSpeed) || initialSpeed <= 0.0f)
	{
		return;
	}

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER_DEBUG
	bool clearHistory = false; ///< 锁内取得重置请求，锁外维护历史
#endif
	bool running = false;
	K_SPINLOCK(&_lock)
	{
		running = _running;
		if (running)
		{
			UpdateOffset(initialSpeed);
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER_DEBUG
			clearHistory = _clearHistory;
			_clearHistory = false;
#endif
		}
	}

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER_DEBUG
	if (!running)
	{
		return;
	}
	if (clearHistory)
	{
		_history.clear();
	}
	_history.push(initialSpeed);
	UpdateStatistics(initialSpeed);
#endif
}

void SpeedAdapter::ApplyTo(etl::span<float> targets) const
{
	const float offset = _offsetRpm.load(std::memory_order_relaxed);
	for (float& rpm : targets)
	{
		const float target = LimitBaseline(rpm);
		rpm = target == 0.0f ? 0.0f : std::clamp(target + offset, _config.FricSpeedMin, _config.FricSpeedMax);
	}
}

void SpeedAdapter::UpdateOffset(float speed)
{
	if (speed <= _config.MinFeedbackSpeed)
	{
		return;
	}

	const float error = speed - _config.TargetSpeed;
	const float gain = GainForError(_config, std::abs(error));
	const float step = std::clamp(-error * gain, -_config.MaxAdjustmentRpm, _config.MaxAdjustmentRpm);
	const float previous = _offsetRpm.load(std::memory_order_relaxed);
	_offsetRpm.store(std::clamp(previous + step, _minOffset, _maxOffset), std::memory_order_relaxed);
}

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER_DEBUG
void SpeedAdapter::UpdateStatistics(float latest)
{
	SpeedStatistics stats{.Latest = latest, .Minimum = latest, .Maximum = latest};
	float m2 = 0; ///< Welford 算法累计的离均差平方和
	for (const float v : _history)
	{
		const float delta = v - stats.Mean;
		stats.Mean += delta / static_cast<float>(++stats.SampleCount);
		m2 += delta * (v - stats.Mean);
		stats.Minimum = std::min(stats.Minimum, v);
		stats.Maximum = std::max(stats.Maximum, v);
		if (v >= _config.OverSpeedThreshold)
		{
			++stats.OverSpeedCount;
		}
	}
	stats.Range = stats.Maximum - stats.Minimum;
	if (stats.SampleCount > 1)
	{
		stats.Variance = m2 / static_cast<float>(stats.SampleCount - 1);
	}
	stats.StdDev = std::sqrt(stats.Variance);
	_statistics = stats;
}
#endif

} // namespace breeze::shooter
