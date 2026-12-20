#include "tuning.hpp"

#include <array>
#include <breeze/tuning.hpp>
#include <zephyr/sys/__assert.h>

namespace breeze::motors::detail
{
namespace
{

template <PidLoop Loop, float PidConfig::* Field>
consteval models::PropertyDescriptor MkPidProp(const char* name)
{
	return {
	    .Name = name,
	    .Type = models::PropertyType::F32,
	    .Access = models::PropertyAccess::Callback,
	    .ReadOnly = false,
	    .Operation = +[](void* value, void* instance, models::PropertyOperation op) -> bool {
		    auto* state = static_cast<TuningState*>(instance);
		    auto pid = state->Core->GetPid(Loop);
		    if (!pid)
		    {
			    return false;
		    }
		    if (op == models::PropertyOperation::Get)
		    {
			    *static_cast<float*>(value) = (*pid).*Field;
			    return true;
		    }
		    if (op == models::PropertyOperation::Set)
		    {
			    (*pid).*Field = *static_cast<const float*>(value);
			    state->Core->SetPid(Loop, *pid);
			    return true;
		    }
		    return false;
	    },
	};
}

template <typename Unit>
consteval models::PropertyDescriptor MkCmdProp(const char* name)
{
	return {
	    .Name = name,
	    .Type = models::PropertyType::F32,
	    .Access = models::PropertyAccess::Callback,
	    .ReadOnly = false,
	    .Operation = +[](void* value, void* instance, models::PropertyOperation op) -> bool {
		    auto* state = static_cast<TuningState*>(instance);
		    if (op == models::PropertyOperation::Get)
		    {
			    if (state->LastCommand)
			    {
				    if (const auto* active = etl::get_if<Unit>(&(*state->LastCommand)))
				    {
					    *static_cast<float*>(value) = active->Value;
					    return true;
				    }
			    }
			    *static_cast<float*>(value) = 0.0F;
			    return true;
		    }
		    if (op == models::PropertyOperation::Set)
		    {
			    const models::MotorControl cmd = Unit{*static_cast<const float*>(value)};
			    // 已由 tuning 框架持有 Mutex；在边界拦截不支持的模式，避免触发应用入口断言。
			    if (!state->Core->Plan().Supports(cmd))
			    {
				    return false;
			    }
			    if (state->Core->OnControl(cmd) == 0)
			    {
				    state->LastCommand = cmd;
				    return true;
			    }
			    state->LastCommand.reset();
			    return false;
		    }
		    return false;
	    },
	};
}

template <auto Reader>
consteval models::PropertyDescriptor MkReadOnlyProp(const char* name)
{
	using ValueType = std::remove_cvref_t<decltype(Reader(std::declval<const TuningState&>()))>;
	return {
	    .Name = name,
	    .Type = tuning::detail::PropertyTypeOf<ValueType>(),
	    .Access = models::PropertyAccess::Callback,
	    .ReadOnly = true,
	    .Operation = +[](void* value, void* instance, models::PropertyOperation op) -> bool {
		    if (op != models::PropertyOperation::Get)
		    {
			    return false;
		    }
		    const auto* state = static_cast<const TuningState*>(instance);
		    tuning::detail::ReadToWire(value, Reader(*state));
		    return true;
	    },
	};
}

constexpr std::array MOTOR_PROPS = {
    tuning::MkProp<&TuningState::AppEnabled>("app_en"),

    MkPidProp<PidLoop::Speed, &PidConfig::Kp>("spd.kp"),
    MkPidProp<PidLoop::Speed, &PidConfig::Ki>("spd.ki"),
    MkPidProp<PidLoop::Speed, &PidConfig::Kd>("spd.kd"),
    MkPidProp<PidLoop::Speed, &PidConfig::IntegralLimit>("spd.ilim"),
    MkPidProp<PidLoop::Speed, &PidConfig::IntegralSeparation>("spd.isep"),

    MkPidProp<PidLoop::Position, &PidConfig::Kp>("pos.kp"),
    MkPidProp<PidLoop::Position, &PidConfig::Ki>("pos.ki"),
    MkPidProp<PidLoop::Position, &PidConfig::Kd>("pos.kd"),
    MkPidProp<PidLoop::Position, &PidConfig::IntegralLimit>("pos.ilim"),
    MkPidProp<PidLoop::Position, &PidConfig::IntegralSeparation>("pos.isep"),

    MkCmdProp<models::NewtonMeter<float>>("cmd.torque"),
    MkCmdProp<models::Rpm<float>>("cmd.speed"),
    MkCmdProp<models::MultiTurnDegree<float>>("cmd.pos"),

    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Report().Angle.Value; }>("angle"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Report().Speed.Value; }>("speed"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Report().Torque.Value; }>("torque"),
    MkReadOnlyProp<[](const TuningState& s) { return static_cast<float>(s.Core->Report().Temperature.Value); }>("temp"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Available(); }>("online"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Valid(); }>("valid"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Fault(); }>("fault"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->FaultCode(); }>("fault_code"),
    MkReadOnlyProp<[](const TuningState& s) {
	    return s.LastStep.PositionOutput ? s.LastStep.PositionOutput->Value : 0.0F;
    }>("pos_out"),
    MkReadOnlyProp<[](const TuningState& s) {
	    return s.LastStep.SpeedOutput ? s.LastStep.SpeedOutput->Value : 0.0F;
    }>("spd_out"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Plan().Torque; }>("plan.torque"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Plan().Speed; }>("plan.speed"),
    MkReadOnlyProp<[](const TuningState& s) { return s.Core->Plan().Position; }>("plan.pos"),
};

} // namespace

void RegisterMotorTuning(TuningState& state, const char* alias, const device* dev, MotorCore& core)
{
	state.Core = &core;
	k_mutex_init(&state.Mutex);
	const char* name = (alias && *alias) ? alias : dev->name;
	[[maybe_unused]] const bool ok = tuning::Register(tuning::MakeInstance(name, state, MOTOR_PROPS, &state.Mutex));
	__ASSERT(ok, "Failed to register motor tuning instance '%s'", name);
}

} // namespace breeze::motors::detail
