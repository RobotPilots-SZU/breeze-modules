// Copyright (c) 2026 RobotPilots-SZU
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

namespace breeze::gimbal::detail
{

enum class InputSource : std::uint8_t
{
	Application = 0,
	Angle = 1,
	Speed = 2,
};

struct AxisTarget
{
	float Value{};
	InputSource Source = InputSource::Application;
};

struct Targets
{
	AxisTarget Yaw{}, Pitch{};
};

struct AxisSample
{
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
	AxisTarget Target{};
	float FeedbackAngle{}, AngleError{};
	float TargetSpeed{}, FeedbackSpeed{}, SpeedError{};
#endif
	float Torque{};
};

struct ControlCycle
{
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
	float DeltaSeconds{};
#endif
	AxisSample Yaw{}, Pitch{};
};

} // namespace breeze::gimbal::detail
