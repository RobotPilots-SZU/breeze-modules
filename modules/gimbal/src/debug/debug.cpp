// Copyright (c) 2026 RobotPilots-SZU
// SPDX-License-Identifier: Apache-2.0

#include <breeze/gimbal/debug.hpp>

namespace breeze::gimbal
{

void Debug::Initialize(const Param& initial)
{
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
	K_SPINLOCK(&_lock)
	{
		_initial = initial;
		_requested = initial;
	}
#else
	(void)initial;
#endif
}

Debug::Snapshot Debug::LastSample() const
{
	Snapshot sample;
	K_SPINLOCK(&_lock)
	{
		sample = _sample;
	}
	return sample;
}

Debug::Requests Debug::Prepare([[maybe_unused]] Mode mode, detail::Targets appTargets)
{
	Requests requests{.Targets = appTargets};
#if defined(CONFIG_BREEZE_MODULE_GIMBAL_TUNING) || defined(CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT)
	K_SPINLOCK(&_lock)
	{
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
		requests.ParamRevision = _submittedRevision;
		if (_submittedRevision != _sample.ParamRevision)
		{
			requests.Parameters = _requested;
		}
#endif
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT
		if (mode != _testMode)
		{
			_testMode = mode;
			_testTargets = {};
		}
		else if (mode != Mode::None)
		{
			using detail::InputSource;
			const auto resolve = [](detail::AxisTarget& target, detail::AxisTarget requested, InputSource previous) {
				if (requested.Source != InputSource::Application)
				{
					target = requested;
				}
				return (previous == InputSource::Speed) != (target.Source == InputSource::Speed);
			};
			requests.ResetYaw = resolve(requests.Targets.Yaw, _testTargets.Yaw, _sample.Cycle.Yaw.Target.Source);
			requests.ResetPitch = resolve(requests.Targets.Pitch, _testTargets.Pitch, _sample.Cycle.Pitch.Target.Source);
		}
#endif
	}
#endif
	return requests;
}

void Debug::Record(Mode mode, std::int64_t timeMs, const detail::ControlCycle& cycle, std::uint32_t paramRevision)
{
	Snapshot sample{.TimeMs = timeMs, .ParamRevision = paramRevision, .Mode = mode, .Cycle = cycle};
	K_SPINLOCK(&_lock)
	{
		sample.Sequence = _sample.Sequence + 1;
		_sample = sample;
	}
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_VOFA
	StreamVofa(sample);
#endif
}

void Debug::ResetInputs()
{
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT
	ReleaseTestTargets(true, true);
#endif
}

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
Debug::TuningState Debug::ReadTuning() const
{
	TuningState state{};
	K_SPINLOCK(&_lock)
	{
		state = {_requested, _submittedRevision, _sample.ParamRevision};
	}
	return state;
}

void Debug::Tune(ParamGroup group, std::span<const ParamField> fields)
{
	K_SPINLOCK(&_lock)
	{
		auto& param = group.Get(_requested);
		for (const auto& field : fields)
		{
			param.*(field.Member) = field.Value;
		}
		++_submittedRevision;
	}
}

void Debug::Restore(std::optional<ParamGroup> group)
{
	K_SPINLOCK(&_lock)
	{
		if (group)
		{
			group->Get(_requested) = group->Get(_initial);
		}
		else
		{
			_requested = _initial;
		}
		++_submittedRevision;
	}
}
#endif // CONFIG_BREEZE_MODULE_GIMBAL_TUNING

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT
bool Debug::SetTestTargets(std::optional<detail::AxisTarget> yaw, std::optional<detail::AxisTarget> pitch)
{
	bool enabled = false;
	K_SPINLOCK(&_lock)
	{
		enabled = _testMode != Mode::None;
		if (enabled)
		{
			_testTargets = {yaw.value_or(_testTargets.Yaw), pitch.value_or(_testTargets.Pitch)};
		}
	}
	return enabled;
}

void Debug::ReleaseTestTargets(bool yaw, bool pitch)
{
	K_SPINLOCK(&_lock)
	{
		if (yaw)
		{
			_testTargets.Yaw = {};
		}
		if (pitch)
		{
			_testTargets.Pitch = {};
		}
	}
}

detail::Targets Debug::RequestedTestTargets() const
{
	detail::Targets targets;
	K_SPINLOCK(&_lock)
	{
		targets = _testTargets;
	}
	return targets;
}
#endif // CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT

} // namespace breeze::gimbal
