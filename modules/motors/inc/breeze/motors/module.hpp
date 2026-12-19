#pragma once

#include <breeze/models/device.hpp>
#include <cstddef>
#include <optional>
#include <ramen.hpp>
#include <zephyr/device.h>

namespace breeze::motors
{

struct PidConfig
{
	float Kp = 0.0F;
	float Ki = 0.0F;
	float Kd = 0.0F;
	float IntegralLimit = 0.0F;
	float IntegralSeparation = 0.0F;
};

struct MitPositionGains
{
	float Kp = 0.0F; ///< N·m/degree
	float Kd = 0.0F; ///< N·m/(degree/s)
};

class Module
{
public:
	/** @brief 按专用原生接口、MIT、软件环的顺序选择可执行路径。 */
	struct Config
	{
		std::optional<PidConfig> SpeedPid;    ///< 速度误差（rpm）→ 扭矩目标（N·m）
		std::optional<PidConfig> PositionPid; ///< 位置误差（degree）→ 速度目标（rpm）
		std::optional<float> MitSpeedKd;      ///< N·m/(degree/s)，启用 MIT 速度阻尼
		std::optional<MitPositionGains> MitPosition; ///< 启用 MIT 位置阻抗
		const char* Name = nullptr; ///< 可选实例别名，留空时调参注册默认使用设备树名称 dev->name。字符串须在实例存续期间有效。
	};

	/**
	 * @brief 控制指令
	 * 
	 */
	ramen::Pushable<breeze::models::MotorControl> InControl;
	/**
	 * @brief 周期执行上下文, 用于Report和软件控制
	 * 
	 */
	ramen::Pushable<> InTick;
	/**
	 * @brief 电机反馈
	 * 
	 */
	ramen::Pullable<breeze::models::MotorReport> OutReport;
	/**
	 * @brief 电机是否在线
	 * 
	 */
	ramen::Pullable<bool> OutOnline;

	/**
	 * @brief 构造电机模块实例。
	 * @note 启用调参时，优先使用 config.Name 作为注册名；未提供时使用设备树名称 dev->name。
	 */
	explicit Module(const device* dev, const Config& config);

	void Reset();

	~Module();

	Module(const Module&) = delete;
	Module& operator=(const Module&) = delete;
	Module(Module&&) = delete;
	Module& operator=(Module&&) = delete;

private:
	struct Impl;
	static constexpr std::size_t IMPL_SIZE = 1024;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	Impl* P();
};

} // namespace breeze::motors
