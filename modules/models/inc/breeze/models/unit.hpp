/**
 * @file unit.hpp
 * @author vix_hentx (w1084349470@outlook.com)
 * @brief 对数值 "单位" 的语义建模
 * @version 0.1
 * @date 2026-10-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>

namespace breeze::models
{

/**
 * @brief 整数百分比
 *
 */
struct Percentage
{
	std::int8_t Value; ///< 整数值, 可正可负, 绝对值 <= 100
	bool operator==(const Percentage&) const = default;
};

/**
 * @brief 时间, 单位秒
 */
template <typename T>
struct Seconds
{
	T Value;
	bool operator==(const Seconds&) const = default;
};

/**
 * @brief 时间, 单位毫秒
 */
template <typename T = std::int32_t>
struct MilliSeconds
{
	T Value;
	bool operator==(const MilliSeconds&) const = default;
};

/**
 * @brief 能量，单位焦耳
 */
template <typename T>
struct Joule
{
	T Value;
	bool operator==(const Joule&) const = default;
};

/**
 * @brief 功率, 单位瓦特
 */
template <typename T>
struct Watt
{
	T Value;
	bool operator==(const Watt&) const = default;
};

/**
 * @brief 单圈角度，单位为度，范围为 [0, 360).
 *
 * @tparam T
 */
template <typename T>
struct Degree
{
	T Value;
	bool operator==(const Degree&) const = default;
};

/**
 * @brief 多圈角度，单位为度，可为负值或超过一圈。
 *
 * 该类型用于相对于编码器零点的累计机械角度，不与单圈 Degree 隐式兼容。
 */
template <typename T>
struct MultiTurnDegree
{
	T Value;
	bool operator==(const MultiTurnDegree&) const = default;
};

/**
 * @brief 弧度. 不佳说明则规定为逆时针转动, 单位radian.
 *
 * @tparam T
 */
template <typename T>
struct Radian
{
	T Value;
	bool operator==(const Radian&) const = default;
};

/**
 * @brief 赫兹. 频率单位 (次/秒).
 *
 */
template <typename T>
struct Hertz
{
	T Value;
	bool operator==(const Hertz&) const = default;
};

/**
 * @brief 米. 距离单位
 *
 * @tparam T
 */
template <typename T>
struct Meter
{
	T Value;
	bool operator==(const Meter&) const = default;
};

/**
 * @brief 2D史亮
 *
 */
template <typename T>
struct Vec2
{
	T X, Y;
	bool operator==(const Vec2&) const = default;
};

/**
 * @brief 3D史亮
 *
 */
template <typename T>
struct Vec3
{
	T X, Y, Z;
	bool operator==(const Vec3&) const = default;
};

/**
 * @brief Unix时间戳
 *
 */
struct TimeStamp
{
	std::uint64_t Value;
	bool operator==(const TimeStamp&) const = default;
};

/**
 * @brief 姿态
 *
 */
struct Posture
{
	/**
	 * @brief 三个轴方向的角度. 单位: 度
	 * @par 参数极性的定义
	 *
	 * Pitch: 抬头为正, 水平线是0.
	 * Roll: 视线平面顺时针(头往右歪)为正, 不歪是0.
	 * Yaw: 头往左扭为正. 正前方为0.
	 */
	Degree<float> Pitch, Roll, Yaw;
	bool operator==(const Posture&) const = default;
};

/**
 * @brief 转速 (转每分钟)
 *
 * @tparam T
 */
template <typename T>
struct Rpm
{
	T Value;
	bool operator==(const Rpm&) const = default;
};

/**
 * @brief 温度单位 (摄氏度)
 *
 * @tparam T
 */
template <typename T>
struct Celsius
{
	T Value;
	bool operator==(const Celsius&) const = default;
};

template <typename T>
using Temperature = Celsius<T>;

/**
 * @brief 扭矩单位 (牛米)
 *
 * @tparam T
 */
template <typename T>
struct NewtonMeter
{
	T Value;
	bool operator==(const NewtonMeter&) const = default;
};

// TODO: 常量转换函数

} // namespace breeze::models
