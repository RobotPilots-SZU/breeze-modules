/**
 * @file module.cpp
 * @author haito-Xiao (2565975695@qq.com)
 * @brief 发射模块静态 Impl、数据缓存与外部 Tick 控制接线
 * @version 0.1
 * @date 2026-11-17
 *
 * @copyright Copyright (c)  2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 *
 */

#include <breeze/shooter/module.hpp>

#include "shooter.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <zephyr/kernel.h>

namespace breeze::shooter
{
namespace
{
static_assert(
    std::atomic<FiringIntent>::is_always_lock_free && std::atomic<std::uint32_t>::is_always_lock_free &&
    std::atomic<float>::is_always_lock_free && std::atomic<std::uint16_t>::is_always_lock_free
);

constexpr std::pair<FiringIntent, std::uint32_t> DecodeShootCmd(const breeze::models::ShootCmd& cmd) noexcept
{
	if (const auto* count = cmd.Count())
	{
		if (count->Value == 0U)
		{
			return {FiringIntent::Sleep, 0U};
		}
		return {FiringIntent::Once, count->Value};
	}
	if (const auto* constant = cmd.Constant())
	{
		return {constant->Enable ? FiringIntent::Continuosly : FiringIntent::Sleep, 0U};
	}
	return {FiringIntent::Sleep, 0U};
}
} // namespace

template <std::size_t FricCount>
struct Module<FricCount>::Impl
{
	Shooter<FricCount> Controller;
	std::atomic<FiringIntent> Command{FiringIntent::Sleep};
	std::atomic<std::uint32_t> BurstCount{};
	std::atomic<std::uint32_t> CommandSeq{};
	etl::array<std::atomic<float>, FricCount> FricTargetSpeeds{};
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
	std::atomic<std::uint16_t> CurrentHeat{};
	std::atomic<std::uint16_t> HeatLimit{};
	std::atomic<std::uint16_t> AllowShootCount{};
#endif
	std::atomic<float> FeedTargetSpeed{}; ///< 拨盘目标角速度(°/s)
	std::uint32_t LastCycle{};
	bool TimeInitialized{};
	explicit Impl(const ShooterConfig<FricCount>& config)
	    : Controller(config)
	{}

	/**
	 * @brief 测量相邻调用间隔, 读取反馈、更新控制并推送力矩
	 *
	 */
	void Update(Module& module)
	{
		const std::uint32_t now = k_cycle_get_32();
		if (!TimeInitialized)
		{
			LastCycle = now;
			TimeInitialized = true;
			return;
		}
		const std::uint32_t deltaCycles = now - LastCycle;
		LastCycle = now;
		const float dtSeconds = static_cast<float>(k_cyc_to_ns_floor64(deltaCycles)) / 1.0e9F;
		if (dtSeconds == 0.0f)
		{
			return;
		}

		const std::uint32_t commandSeq = CommandSeq.load(std::memory_order_acquire);
		ShooterInput<FricCount> input{
		    .Command = Command.load(std::memory_order_relaxed),
		    .BurstCount = BurstCount.load(std::memory_order_relaxed),
		    .CommandSeq = commandSeq,
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
		    .CurrentHeat = {CurrentHeat.load(std::memory_order_relaxed)},
		    .HeatLimit = {HeatLimit.load(std::memory_order_relaxed)},
		    .AllowShootCount = {AllowShootCount.load(std::memory_order_relaxed)},
#endif
		    .FeedTargetSpeed = FeedTargetSpeed.load(std::memory_order_relaxed)
		};
		for (std::size_t i = 0; i < FricCount; ++i)
		{
			input.FricTargetSpeeds[i] = FricTargetSpeeds[i].load(std::memory_order_relaxed);
			breeze::models::MotorReport report{};
			module.In.FricFeedback[i](report);
			input.FricFeedbacks[i].Speed = report.Speed.Value;
			module.In.FricStuck[i](input.FricFeedbacks[i].Stuck);
		}
		breeze::models::MotorReport feedReport{};
		module.In.FeedFeedback(feedReport);
		input.Feed.Speed = feedReport.Speed.Value * (360.0f/60.0f);
		const float angle = std::fmod(feedReport.Angle.Value, 360.0f);
		input.Feed.Angle = angle < 0.0f ? angle + 360.0f : angle;
		module.In.FeedStuck(input.Feed.Stuck);
		Controller.Update(input, dtSeconds);
		for (std::size_t i = 0; i < FricCount; ++i)
		{
			module.Out.FricOutput[i](Controller.GetFricOutput(i));
		}
		module.Out.FeedOutput(Controller.GetFeedOutput());
	}
};

template <std::size_t FricCount>
Module<FricCount>::Module(const ShooterConfig<FricCount>& config)
	: Module(config, std::make_index_sequence<FricCount>{})
{}

template <std::size_t FricCount>
template <std::size_t... Indices>
Module<FricCount>::Module(const ShooterConfig<FricCount>& config, std::index_sequence<Indices...>)
    : In{.Tick = [this]() { _impl->Update(*this); },
         .Command = [this](const breeze::models::ShootCmd& command) {
	         const auto [intent, count] = DecodeShootCmd(command);
	         _impl->Command.store(intent, std::memory_order_relaxed);
	         _impl->BurstCount.store(count, std::memory_order_relaxed);
	         _impl->CommandSeq.fetch_add(1U, std::memory_order_release);
         },
         .FricTargetSpeeds = {{[this](const breeze::models::Rpm<float>& speed) {
	         _impl->FricTargetSpeeds[Indices].store(speed.Value, std::memory_order_relaxed);
         }...}},
         .FeedTargetSpeed =
             [this](const float& speed) { _impl->FeedTargetSpeed.store(speed, std::memory_order_relaxed); },
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
         .CurrentHeat = [this](
                            const breeze::models::Heat& value
                        ) { _impl->CurrentHeat.store(value.Value, std::memory_order_relaxed); },
         .HeatLimit = [this](
                          const breeze::models::Heat& value
                      ) { _impl->HeatLimit.store(value.Value, std::memory_order_relaxed); },
         .AllowShootCount = [this](
                                const breeze::models::AmmoCount& value
                            ) { _impl->AllowShootCount.store(value.Value, std::memory_order_relaxed); },
#else
         .CurrentHeat = [](const breeze::models::Heat&) {},
         .HeatLimit = [](const breeze::models::Heat&) {},
         .AllowShootCount = [](const breeze::models::AmmoCount&) {},
#endif
         }
{
	static Impl impl(config);
	_impl = &impl;
}

template class Module<2>;
template class Module<3>;
template class Module<6>;

} // namespace breeze::shooter
