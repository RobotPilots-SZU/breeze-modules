/**
 * @file internal_config.hpp
 * @author River-zzZ25 (silver250928@outlook.com)
 * @brief 底盘模块通用函数
 * @version 0.1
 * @date 2026-12-04
 *
 * @copyright Copyright (c) 2026 RobotPilots-SZU
 *
 */
#pragma once

#include "breeze/chassis/config.hpp"

namespace breeze::chassis
{

/**
 * @brief 换算轮子前进方向与驱动接口方向
 *
 * @param direction 电机正方向
 * @return float
 */
inline float DirectionScale(PositiveDirection direction)
{
	return direction == PositiveDirection::Clockwise ? -1.0f : 1.0f;
}

} // namespace breeze::chassis
