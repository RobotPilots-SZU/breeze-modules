#pragma once

#include <breeze/models/device.hpp>
#include <cstddef>
#include <cstdint>
#include <ramen.hpp>
#include <zephyr/device.h>

namespace breeze::motors
{

/** @brief DJI/RM 电机模块。设备机械参数和型号来自驱动配置。 */
class RmModule
{
public:
	ramen::Pushable<breeze::models::MotorControl> InControl;
	ramen::Pushable<> InTick;
	ramen::Pullable<breeze::models::MotorReport> OutReport;
	ramen::Pullable<bool> OutOnline;
	RmModule(const device* dev);
	~RmModule();

	RmModule(const RmModule&) = delete;
	RmModule& operator=(const RmModule&) = delete;
	RmModule(RmModule&&) = delete;
	RmModule& operator=(RmModule&&) = delete;

private:
	struct Impl;
	static constexpr std::size_t IMPL_SIZE = 1024;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	Impl* P();
};

/** @brief 达妙电机模块。支持驱动原生的扭矩、速度和位置控制。 */
class DmModule
{
public:
	ramen::Pushable<breeze::models::MotorControl> InControl;
	ramen::Pushable<> InTick;
	ramen::Pullable<breeze::models::MotorReport> OutReport;
	ramen::Pullable<bool> OutOnline;
	DmModule(const device* dev);
	~DmModule();

	DmModule(const DmModule&) = delete;
	DmModule& operator=(const DmModule&) = delete;
	DmModule(DmModule&&) = delete;
	DmModule& operator=(DmModule&&) = delete;

private:
	struct Impl;
	static constexpr std::size_t IMPL_SIZE = 512;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	Impl* P();
};

/** @brief LK/KT 电机模块。 */
class LkModule
{
public:
	ramen::Pushable<breeze::models::MotorControl> InControl;
	ramen::Pushable<> InTick;
	ramen::Pullable<breeze::models::MotorReport> OutReport;
	ramen::Pullable<bool> OutOnline;
	LkModule(const device* dev);
	~LkModule();

	LkModule(const LkModule&) = delete;
	LkModule& operator=(const LkModule&) = delete;
	LkModule(LkModule&&) = delete;
	LkModule& operator=(LkModule&&) = delete;

private:
	struct Impl;
	static constexpr std::size_t IMPL_SIZE = 512;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	Impl* P();
};

} // namespace breeze::motors
