#pragma once

#include "motor_core.hpp"

#include <optional>
#include <zephyr/kernel.h>

namespace breeze::motors::detail
{

struct TuningState
{
	MotorCore* Core = nullptr;
	k_mutex Mutex{};
	bool AppEnabled = true;
	std::optional<models::MotorControl> LastCommand;
	StepResult LastStep{};
};

void RegisterMotorTuning(TuningState& state, const char* alias, const device* dev, MotorCore& core);

} // namespace breeze::motors::detail
