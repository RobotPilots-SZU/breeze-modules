#pragma once

#include <cmath>
#include <cstdint>
#include <drivers/bldcm/bldcm.h>

namespace breeze::motors::detail
{

/// 将驱动上报的单圈相位 native_angle 展开为连续输出轴多圈角度。
class AngleUnwrapper
{
public:
	void Reset()
	{
		_initialized = false;
		_lastEpoch = 0;
		_lastSequence = 0;
		_lastNativeAngle = 0.0F;
		_accumulated = 0.0F;
	}

	/// @brief 用最新一帧单圈样本更新多圈累计角。
	/// @return 返回 true 时 outAngle 有效；若因 epoch 跳变重建基准，epochReset 为 true。
	bool Update(float nativeAngle, float periodDeg, const motor_angle_sample_t& sample, float& outAngle,
	            bool& epochReset)
	{
		epochReset = false;
		if (!std::isfinite(nativeAngle) || !std::isfinite(periodDeg) || periodDeg <= 0.0F || sample.epoch == 0U)
		{
			return false;
		}
		if (!_initialized || sample.epoch != _lastEpoch)
		{
			epochReset = _initialized;
			_initialized = true;
			_lastEpoch = sample.epoch;
			_lastSequence = sample.sequence;
			_lastNativeAngle = nativeAngle;
			_accumulated = nativeAngle;
			outAngle = _accumulated;
			return true;
		}
		if (sample.sequence != _lastSequence)
		{
			const float halfPeriod = 0.5F * periodDeg;
			float delta = std::fmod(nativeAngle - _lastNativeAngle, periodDeg);
			if (delta > halfPeriod)
			{
				delta -= periodDeg;
			}
			else if (delta < -halfPeriod)
			{
				delta += periodDeg;
			}
			_accumulated += delta;
			_lastNativeAngle = nativeAngle;
			_lastSequence = sample.sequence;
		}
		outAngle = _accumulated;
		return true;
	}

private:
	bool _initialized = false;
	std::uint32_t _lastEpoch = 0;
	std::uint32_t _lastSequence = 0;
	float _lastNativeAngle = 0.0F;
	float _accumulated = 0.0F;
};

} // namespace breeze::motors::detail
