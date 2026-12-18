/**
 * @file feed.cpp
 * @author haito-Xiao (2565975695@qq.com)
 * @brief 拨盘状态机、单圈弹位选择、堵转清理与串级 PID 控制实现
 * @version 0.1
 * @date 2026-11-25
 *
 * @copyright Copyright (c)  2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 *
 */
#include "feed.hpp"

#include <cassert>
#include <cmath>

namespace breeze::shooter
{
namespace
{

float WrapAngle(float angle)
{
	const float wrapped = std::fmod(angle, 360.0f);
	return wrapped < 0.0f ? wrapped + 360.0f : wrapped;
}
} // namespace

Feed::Feed(const FeedConfig& config)
    : _config(config),
      _positionPid(MakePid(config.PositionPid)),
      _positionSpeedPid(MakePid(config.PositionSpeedPid)),
      _speedPid(MakePid(config.SpeedPid))
{
	assert(_config.Direction != MotorDirection::None);
#ifndef NDEBUG
	if (const auto* relative = etl::get_if<RelativeFeedPosition>(&_config.Position))
	{
		assert(relative->Step > 0.0f && relative->Step <= 360.0f / 2.0f);
		assert(relative->Reset.ResetSpeed != 0.0f);
		assert(relative->Reset.ResetTimeOut > 0);
	}
	else
	{
		const auto& absolute = etl::get<AbsoluteFeedPosition>(_config.Position);
		assert(!absolute.Positions.empty());
		for (std::size_t i = 0; i < absolute.Positions.size(); ++i)
		{
			assert(absolute.Positions[i] >= 0.0f && absolute.Positions[i] < 360.0f);
		}
	}
#endif
	assert(_config.Shoot.ShootTimeOut > 0 && _config.Shoot.PositionTolerance >= 0);
	assert(
	    _config.Shoot.HandleStuckReverseTimeout > 0 && _config.Shoot.HandleStuckReloadTimeout > 0 &&
	    _config.Shoot.RetryMaxCount > 0
	);
}

void Feed::Update(ShootState shootState, const FeedCmd& command, const FeedFeedback& feedback, float dtSeconds)
{
	if (shootState == ShootState::Sleep)
	{
		Reset();
		return;
	}

	if (_controlInfo.HasSingleTarget)
	{
		// 只对误差变化量取余, 到位判断和位置环共用本周期的累计剩余行程.
		const float error = _controlInfo.TargetPosition - feedback.Angle;
		_controlInfo.SingleError += std::remainder(error - _controlInfo.SingleError, 360.0f);
	}
	UpdateState(command, feedback, dtSeconds);
	UpdateOutput(command, feedback, dtSeconds);
}

void Feed::UpdateState(const FeedCmd& command, const FeedFeedback& feedback, float dtSeconds)
{
	const auto& shoot = _config.Shoot;
	auto nextState = _info.State;
	if (!feedback.Stuck)
	{
		_controlInfo.StuckConsumed = false;
	}

	switch (_info.State)
	{
	case FeedState::Sleep:
		if (etl::holds_alternative<RelativeFeedPosition>(_config.Position))
		{
			nextState = FeedState::Init;
		}
		else
		{
			_controlInfo.TargetPosition = SelectAbsolutePosition(feedback.Angle, PositionSelection::Nearest);
			nextState = IsPositionReached(feedback.Angle) ? FeedState::Running : FeedState::Init;
		}
		break;

	case FeedState::Init:
		_controlInfo.StateElapsedSeconds += dtSeconds;
		if (const auto* relative = etl::get_if<RelativeFeedPosition>(&_config.Position))
		{
			if (feedback.Stuck || _controlInfo.StateElapsedSeconds >= relative->Reset.ResetTimeOut * 0.001f)
			{
				_controlInfo.StuckConsumed = feedback.Stuck;
				_controlInfo.PositionOrigin = feedback.Angle;
				_controlInfo.TargetPosition = feedback.Angle;
				nextState = FeedState::Running;
			}
		}
		else if (feedback.Stuck)
		{
			nextState = FeedState::Stuck;
		}
		else if (IsPositionReached(feedback.Angle))
		{
			nextState = FeedState::Running;
		}
		else if (_controlInfo.StateElapsedSeconds >= shoot.HandleStuckReloadTimeout * 0.001f)
		{
			_controlInfo.TargetPosition = feedback.Angle;
			nextState = FeedState::Running;
		}
		break;

	case FeedState::Running:
		if (feedback.Stuck)
		{
			if (!_controlInfo.StuckConsumed)
			{
				nextState = FeedState::Stuck;
			}
		}
		else if (command.Command == FeedCommand::Single)
		{
			AdvanceSingleTarget(feedback.Angle);
			nextState = FeedState::SingleShoot;
		}
		else if (command.Command == FeedCommand::Repeat && command.TargetSpeed > 0.0f)
		{
			nextState = FeedState::RepeatShoot;
		}
		break;

	case FeedState::SingleShoot:
		_controlInfo.StateElapsedSeconds += dtSeconds;
		if (feedback.Stuck)
		{
			nextState = FeedState::Stuck;
		}
		else if (IsPositionReached(feedback.Angle) ||
		         _controlInfo.StateElapsedSeconds >= static_cast<float>(shoot.ShootTimeOut) * 0.001f)
		{
			nextState = FeedState::Running;
		}
		break;

	case FeedState::RepeatShoot:
		if (feedback.Stuck)
		{
			// 连发没有位置目标, 绝对编码以堵转时最后经过的弹位为重载目标.
			if (etl::holds_alternative<AbsoluteFeedPosition>(_config.Position))
			{
				_controlInfo.TargetPosition = SelectAbsolutePosition(feedback.Angle, PositionSelection::AtOrPrevious);
			}
			nextState = FeedState::Stuck;
		}
		else if (command.Command != FeedCommand::Repeat)
		{
			_controlInfo.TargetPosition = ForwardAlignmentPosition(feedback.Angle);
			nextState = FeedState::Running;
		}
		break;

	case FeedState::Stuck:
	{
		// 相对编码从实际位置退一格, 绝对编码选择重载目标的前一格.
		const bool relative = etl::holds_alternative<RelativeFeedPosition>(_config.Position);
		const float reference = relative ? feedback.Angle : _controlInfo.TargetPosition;
		_controlInfo.TargetPosition = StepPosition(reference, PositionSelection::Previous);
		nextState = FeedState::Reverse;
		break;
	}

	case FeedState::Reverse:
		_controlInfo.StateElapsedSeconds += dtSeconds;
		if (IsPositionReached(feedback.Angle) ||
		    _controlInfo.StateElapsedSeconds >= static_cast<float>(shoot.HandleStuckReverseTimeout) * 0.001f)
		{
			_controlInfo.TargetPosition = StepPosition(_controlInfo.TargetPosition, PositionSelection::Next);
			// 退弹结束时仍有效的堵转不能算作重载失败.
			_controlInfo.StuckConsumed = feedback.Stuck;
			nextState = FeedState::Reload;
		}
		break;

	case FeedState::Reload:
		_controlInfo.StateElapsedSeconds += dtSeconds;
		if (feedback.Stuck && !_controlInfo.StuckConsumed)
		{
			++_controlInfo.RetryCount;
			if (_controlInfo.RetryCount >= shoot.RetryMaxCount)
			{
				_controlInfo.StuckConsumed = true;
				_controlInfo.RetryCount = 0;
				_controlInfo.TargetPosition = feedback.Angle;
				nextState = FeedState::Running;
			}
			else
			{
				nextState = FeedState::Stuck;
			}
		}
		else if (IsPositionReached(feedback.Angle))
		{
			_controlInfo.RetryCount = 0;
			nextState = FeedState::Running;
		}
		else if (_controlInfo.StateElapsedSeconds >= static_cast<float>(shoot.HandleStuckReloadTimeout) * 0.001f)
		{
			_controlInfo.RetryCount = 0;
			_controlInfo.TargetPosition = feedback.Angle;
			nextState = FeedState::Running;
		}
		break;
	}

	if (nextState == _info.State)
	{
		return;
	}

	// 单发与待命之间切换时保留行程和 PID 历史.
	const bool keepPositionControl =
	    (_info.State == FeedState::Running && nextState == FeedState::SingleShoot) ||
	    (_info.State == FeedState::SingleShoot && nextState == FeedState::Running);
	if (!keepPositionControl)
	{
		_positionPid.Reset();
		_positionSpeedPid.Reset();
		_speedPid.Reset();
		_controlInfo.HasSingleTarget = false;
	}
	_controlInfo.StateElapsedSeconds = 0.0f;
	_info.State = nextState;
}

void Feed::AdvanceSingleTarget(float angle)
{
	if (!_controlInfo.HasSingleTarget)
	{
		_controlInfo.SingleError = CalculatePositionError(angle);
		_controlInfo.HasSingleTarget = true;
	}
	const float previous = _controlInfo.TargetPosition;
	_controlInfo.TargetPosition = StepPosition(previous, PositionSelection::Next);
	const int sign = DirectionSign();
	_controlInfo.SingleError += sign * WrapAngle((_controlInfo.TargetPosition - previous) * sign);
}

void Feed::UpdateOutput(const FeedCmd& command, const FeedFeedback& feedback, float dtSeconds)
{
	if (_info.State == FeedState::Stuck)
	{
		_output = 0.0f;
		return;
	}

	const auto* relative = etl::get_if<RelativeFeedPosition>(&_config.Position);
	const bool resetting = _info.State == FeedState::Init && relative;
	float targetSpeed{};
	if (resetting)
	{
		targetSpeed = relative->Reset.ResetSpeed * DirectionSign();
	}
	else if (_info.State == FeedState::RepeatShoot)
	{
		targetSpeed = command.TargetSpeed * DirectionSign();
	}
	else
	{
		targetSpeed = UpdatePid(_config.PositionPid, CalculatePositionError(feedback.Angle), dtSeconds, _positionPid);
	}

	const bool speedControl = resetting || _info.State == FeedState::RepeatShoot;
	const auto& speedConfig = speedControl ? _config.SpeedPid : _config.PositionSpeedPid;
	auto& speedPid = speedControl ? _speedPid : _positionSpeedPid;
	_output = UpdatePid(speedConfig, targetSpeed - feedback.Speed, dtSeconds, speedPid);
}

float Feed::SelectAbsolutePosition(float angle, PositionSelection selection) const
{
	const auto positions = etl::get<AbsoluteFeedPosition>(_config.Position).Positions;
	std::size_t index = 0;
	float error = std::remainder(positions[0] - angle, 360.0f);
	for (std::size_t i = 1; i < positions.size(); ++i)
	{
		const float candidateError = std::remainder(positions[i] - angle, 360.0f);
		if (std::abs(candidateError) <= std::abs(error))
		{
			index = i;
			error = candidateError;
		}
	}

	const float forwardError = error * DirectionSign();
	if (selection == PositionSelection::Next && forwardError <= 0.0f)
	{
		index = (index + 1) % positions.size();
	}
	else if ((selection == PositionSelection::Previous && forwardError >= 0.0f) ||
	         (selection == PositionSelection::AtOrPrevious && forwardError > 0.0f))
	{
		index = (index + positions.size() - 1) % positions.size();
	}
	return positions[index];
}

float Feed::StepPosition(float angle, PositionSelection selection) const
{
	if (const auto* relative = etl::get_if<RelativeFeedPosition>(&_config.Position))
	{
		const float step = relative->Step * DirectionSign();
		return WrapAngle(angle + (selection == PositionSelection::Previous ? -step : step));
	}
	return SelectAbsolutePosition(angle, selection);
}

float Feed::ForwardAlignmentPosition(float angle) const
{
	if (const auto* relative = etl::get_if<RelativeFeedPosition>(&_config.Position))
	{
		const int direction = DirectionSign();
		const float offset = WrapAngle((angle - _controlInfo.PositionOrigin) * direction);
		const float index = std::floor(offset / relative->Step) + 1.0f;
		return WrapAngle(_controlInfo.PositionOrigin + index * relative->Step * direction);
	}
	return SelectAbsolutePosition(angle, PositionSelection::Next);
}

float Feed::CalculatePositionError(float angle) const
{
	if (_controlInfo.HasSingleTarget)
	{
		return _controlInfo.SingleError;
	}
	float error = _controlInfo.TargetPosition - angle;
	if (error > 360.0f / 2.0f)
	{
		error -= 360.0f;
	}
	else if (error < -360.0f / 2.0f)
	{
		error += 360.0f;
	}
	if (std::abs(error) == 360.0f / 2.0f)
	{
		error = (_info.State == FeedState::Reverse ? -1.0f : 1.0f) * DirectionSign() * 360.0f / 2.0f;
	}
	return error;
}

bool Feed::IsPositionReached(float angle) const
{
	return std::abs(CalculatePositionError(angle)) <= _config.Shoot.PositionTolerance;
}

int Feed::DirectionSign() const { return _config.Direction == MotorDirection::Reverse ? -1 : 1; }

void Feed::Reset()
{
	_positionPid.Reset();
	_positionSpeedPid.Reset();
	_speedPid.Reset();
	_controlInfo = {};
	_info.State = FeedState::Sleep;
	_output = 0.0f;
}

} // namespace breeze::shooter
