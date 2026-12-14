// Copyright (c) 2026 RobotPilots-SZU
// SPDX-License-Identifier: Apache-2.0

#pragma once

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_DEBUG

#include <breeze/gimbal/detail/control_cycle.hpp>
#include <breeze/gimbal/yaw1_pitch1_pid.hpp>
#include <cstdint>
#include <optional>
#include <span>
#include <zephyr/spinlock.h>

namespace breeze::gimbal
{
namespace detail
{
struct ShellCommands;
}

/** @brief 应用持有的单台相机云台调试状态, 通过 AttachDebug 接入控制周期。 */
class Debug
{
public:
	struct Snapshot
	{
		std::int64_t TimeMs = -1; ///< 尚未采样时为 -1
		std::uint32_t Sequence{};
		std::uint32_t ParamRevision{};
		models::GimbalControlMode Mode = models::GimbalControlMode::None;
		detail::ControlCycle Cycle{};
	};

	Debug() = default;
	Debug(const Debug&) = delete;
	Debug& operator=(const Debug&) = delete;

	Snapshot LastSample() const;

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_VOFA
	struct VofaStatus
	{
		bool Enabled = false;
		unsigned Decimation = CONFIG_BREEZE_MODULE_GIMBAL_VOFA_DECIMATION;
		std::uint32_t Sent{}, Dropped{}, Skipped{};
	};

	struct VofaChannel
	{
		const char* Name;
		const char* Unit;
	};

	static constexpr unsigned MAX_VOFA_DECIMATION = 1000;
	void EnableVofa(bool enable);
	bool SetVofaDecimation(unsigned decimation);
	VofaStatus ReadVofaStatus() const;
	static std::span<const VofaChannel> VofaChannels();
#endif

private:
	friend class Yaw1Pitch1PidModule;
	friend struct detail::ShellCommands;

	using Mode = models::GimbalControlMode;
	using Param = Yaw1Pitch1PidModule::Param;

	struct Requests
	{
		detail::Targets Targets{};
		std::uint32_t ParamRevision{};
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
		std::optional<Param> Parameters{};
#endif
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT
		bool ResetYaw{}, ResetPitch{};
#endif
	};

	void Initialize(const Param& initial);
	Requests Prepare(Mode mode, detail::Targets appTargets);
	void Record(Mode mode, std::int64_t timeMs, const detail::ControlCycle& cycle, std::uint32_t paramRevision);
	void ResetInputs();

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
	struct ParamGroup
	{
		ModedMotorParam Param::*Axis;
		MotorParam ModedMotorParam::*Mode;
		PidParam MotorParam::*Loop;

		auto& Get(auto& values) const { return ((values.*Axis).*Mode).*Loop; }
	};

	struct ParamField
	{
		float PidParam::*Member;
		float Value;
	};

	struct TuningState
	{
		Param Requested;
		std::uint32_t Submitted, Applied;
	};

	TuningState ReadTuning() const;
	void Tune(ParamGroup group, std::span<const ParamField> fields);
	void Restore(std::optional<ParamGroup> group);

	Param _initial{}, _requested{};
	std::uint32_t _submittedRevision{};
#endif

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT
	bool SetTestTargets(std::optional<detail::AxisTarget> yaw, std::optional<detail::AxisTarget> pitch);
	void ReleaseTestTargets(bool yaw, bool pitch);
	detail::Targets RequestedTestTargets() const;

	Mode _testMode = Mode::None;
	detail::Targets _testTargets{};
#endif

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_VOFA
	void StreamVofa(const Snapshot& sample);

	VofaStatus _vofa{};
	unsigned _vofaCountdown{};
#endif

	mutable struct k_spinlock _lock{};
	Snapshot _sample{};
};

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_SHELL
/** @brief 由应用定义, 返回它接入的 Shell 目标。默认实现返回 nullptr。 */
Debug* ShellDebugTarget();
#endif

} // namespace breeze::gimbal

#endif // CONFIG_BREEZE_MODULE_GIMBAL_DEBUG
