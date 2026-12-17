#include <breeze/motors/module.hpp>

#include "motor_core.hpp"
#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
#include "debug/debug.hpp"
#endif

#include <new>
#include <zephyr/sys/__assert.h>

namespace breeze::motors
{

#ifdef CONFIG_BREEZE_MODULE_MOTORS_DEBUG
struct Module::Impl
{
	detail::MotorCore Core;
	debug::Instance Debug;

	Impl(const device* dev, const Config& config) : Core(dev, config), Debug(config.DebugName, Core) {}

	void OnControl(const models::MotorControl& command)
	{
		debug::Guard guard(Debug.Mutex());
		if (Debug.AppEnabled())
		{
			const int rc = Core.OnControl(command);
			Debug.RecordControl(command, debug::ControlSource::Application, rc);
		}
	}

	void OnTick()
	{
		debug::Guard guard(Debug.Mutex());
		const auto result = Core.OnTick();
		Debug.Capture(result);
	}

	models::MotorReport Report()
	{
		debug::Guard guard(Debug.Mutex());
		return Core.Report();
	}

	bool Online()
	{
		debug::Guard guard(Debug.Mutex());
		return Core.Online();
	}

	void Reset()
	{
		debug::Guard guard(Debug.Mutex());
		Core.Reset();
		Debug.ClearControl();
	}
};
#else
struct Module::Impl final : detail::MotorCore
{
	using MotorCore::MotorCore;
};
#endif

// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
Module::Module(const device* dev, const Config& config)
    : InControl([this](const models::MotorControl& command) { P()->OnControl(command); }),
      InTick([this] { P()->OnTick(); }),
      OutReport([this](auto& out) { out = P()->Report(); }),
      OutOnline([this](bool& out) { out = P()->Online(); })
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(std::max_align_t));
	__ASSERT(dev != nullptr && device_is_ready(dev), "Motor device is not ready");
	::new (_storage) Impl(dev, config);
}

void Module::Reset() { P()->Reset(); }

Module::~Module() { P()->~Impl(); }

Module::Impl* Module::P() { return std::launder(reinterpret_cast<Impl*>(_storage)); }

} // namespace breeze::motors
