/**
 * @file config.hpp
 * @author your name (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2026-12-04
 *
 * @copyright Copyright (c) 2026
 *
 */
#pragma once

#include "config.hpp"
#include <robotpilots/algorithm/pid.hpp>

namespace breeze::chassis
{

/**
 * @brief 电机pid配置转换
 *
 * @param config 电机pid配置
 * @return robotpilots::algorithm::Pid<float>::Config
 */
inline robotpilots::algorithm::Pid<float>::Config MotorPidConfig(const PidConfig& config)
{
	return {
	    .Kp = config.Kp,
	    .Ki = config.Ki,
	    .Kd = config.Kd,
	    .IntegralLimit = config.MaxIntegral,
	    .IntegralSeparation = config.IntegralSeparation,
	};
}

} // namespace breeze::chassis