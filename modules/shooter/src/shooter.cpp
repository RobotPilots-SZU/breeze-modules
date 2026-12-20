/**
 * @file shooter.cpp
 * @author haito-Xiao (2565975695@qq.com)
 * @brief Shooter 唤醒准备、命令执行与摩擦轮清堵协调实现
 * @version 0.1
 * @date 2026-11-17
 *
 * @copyright Copyright (c)  2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 *
 */

#include "shooter.hpp"

#include <algorithm>

namespace breeze::shooter
{
template <std::size_t FricCount>
Shooter<FricCount>::Shooter(const ShooterConfig<FricCount>& conf)
    : Shooter(conf, std::make_index_sequence<FricCount>{})
{}

template <std::size_t FricCount>
template <std::size_t... Indices>
Shooter<FricCount>::Shooter(const ShooterConfig<FricCount>& conf, std::index_sequence<Indices...>)
    :
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
      _heatLimiter(conf.HeatLimitConf),
#endif
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
      _speedAdapter(conf.SpeedAdaptConf),
#endif
      _fricReverseSpeed(conf.FricReverseSpeed),
      _fric{{Fric(conf.FricConf[Indices])...}},
      _feed(conf.FeedConf)
{}

template <std::size_t FricCount>
void Shooter<FricCount>::Update(const ShooterInput<FricCount>& input, float dtSeconds)
{
	if (input.Command == breeze::models::FiringIntent::Sleep)
	{
		Reset();
		return;
	}
	const bool singleRequested = input.Command == breeze::models::FiringIntent::Once &&
	                             _controlInfo.LastCommand == breeze::models::FiringIntent::Idle;
	_controlInfo.LastCommand = input.Command;
	if (_controlInfo.State == ShootState::Sleep)
	{
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
		_speedAdapter.Reset(input.FricTargetSpeeds);
#endif
		_controlInfo.State = ShootState::Init;
	}

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
	const auto limit = _heatLimiter.Update(input.CurrentHeat, input.HeatLimit, input.AllowShootCount);
	const bool allowShoot = limit.AllowShoot;
	const float feedTargetSpeed = input.FeedTargetSpeed * limit.SpeedCoefficient;
#else
	constexpr bool allowShoot = true;
	const float feedTargetSpeed = input.FeedTargetSpeed;
#endif

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
	auto fricTargetSpeeds = input.FricTargetSpeeds;
	_speedAdapter.ApplyTo(fricTargetSpeeds);
#else
	const auto& fricTargetSpeeds = input.FricTargetSpeeds;
#endif
	UpdateFric(input.FricFeedbacks, fricTargetSpeeds, dtSeconds);
	const bool fricReady =
	    std::all_of(_fric.begin(), _fric.end(), [](const Fric& fric) { return fric.GetStatus().Ready; });
	FeedCmd command{};
	if (_controlInfo.State == ShootState::Running)
	{
		if (singleRequested && fricReady && allowShoot)
		{
			command.Command = FeedCommand::Single;
		}
		else if (input.Command == breeze::models::FiringIntent::Continuosly)
		{
			// 保留连发命令, 零速暂停时不触发弹位对齐.
			command.Command = FeedCommand::Repeat;
			command.TargetSpeed = fricReady && allowShoot ? feedTargetSpeed : 0.0f;
		}
	}
	_feed.Update(_controlInfo.State, command, input.Feed, dtSeconds);
	if (_controlInfo.State == ShootState::Init && fricReady && _feed.GetStatus().State == FeedState::Running)
	{
		_controlInfo.State = ShootState::Running;
	}
}

template <std::size_t FricCount>
void Shooter<FricCount>::UpdateFric(
    const etl::array<FricFeedback, FricCount>& feedbacks,
    const etl::array<float, FricCount>& targetSpeeds,
    float dtSeconds
)
{
	if (_controlInfo.FricReversing)
	{
		_controlInfo.FricReverseElapsedSeconds += dtSeconds;
		if (_controlInfo.FricReverseElapsedSeconds >= 0.5f)
		{
			_controlInfo.FricReversing = false;
			_controlInfo.FricReverseElapsedSeconds = 0.0f;
		}
	}
	if (!_controlInfo.FricReversing &&
	    std::any_of(feedbacks.begin(), feedbacks.end(), [](const FricFeedback& feedback) { return feedback.Stuck; }))
	{
		_controlInfo.FricReversing = true;
		_controlInfo.FricReverseElapsedSeconds = 0.0f;
	}
	for (std::size_t i = 0; i < FricCount; ++i)
	{
		const FricCmd command{
		    .Mode = _controlInfo.FricReversing ? FricState::Reverse : FricState::Running,
		    .TargetSpeed = _controlInfo.FricReversing ? _fricReverseSpeed : targetSpeeds[i]
		};
		_fric[i].Update(_controlInfo.State, command, feedbacks[i], dtSeconds);
	}
}

template <std::size_t FricCount>
void Shooter<FricCount>::Reset()
{
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
	if (_controlInfo.State != ShootState::Sleep)
	{
		_speedAdapter.Reset();
	}
#endif
	_controlInfo = {};
	_feed.Reset();
	for (auto& fric : _fric)
	{
		fric.Reset();
	}
}

template <std::size_t FricCount>
const FricInfo& Shooter<FricCount>::GetFricStatus(std::size_t index) const
{
	return _fric[index].GetStatus();
}

template <std::size_t FricCount>
float Shooter<FricCount>::GetFricOutput(std::size_t index) const
{
	return _fric[index].GetOutput();
}

template <std::size_t FricCount>
const FeedInfo& Shooter<FricCount>::GetFeedStatus() const
{
	return _feed.GetStatus();
}

template <std::size_t FricCount>
float Shooter<FricCount>::GetFeedOutput() const
{
	return _feed.GetOutput();
}

template class Shooter<2>;
template class Shooter<3>;
template class Shooter<6>;

} // namespace breeze::shooter
