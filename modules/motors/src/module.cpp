#include <breeze/motors/module.hpp>

#include "motor_core.hpp"
#ifdef CONFIG_BREEZE_MODULE_MOTORS_TUNING
#include "tuning.hpp"
#endif

#include <new>
#include <zephyr/sys/__assert.h>

namespace breeze::motors
{

struct Module::Impl
{
	detail::MotorCore Core;
#ifdef CONFIG_BREEZE_MODULE_MOTORS_TUNING
	detail::TuningState Tuning{};
#endif

	Impl(const device* dev, const Config& config) : Core(dev, config)
	{
#ifdef CONFIG_BREEZE_MODULE_MOTORS_TUNING
		detail::RegisterMotorTuning(Tuning, config.Name, dev, Core);
#endif
	}

	void OnControl(const models::MotorControl& command)
	{
#ifdef CONFIG_BREEZE_MODULE_MOTORS_TUNING
		k_mutex_lock(&Tuning.Mutex, K_FOREVER);
		if (Tuning.AppEnabled)
		{
			if (Core.OnControl(command) == 0)
			{
				Tuning.LastCommand = command;
			}
			else if (Core.Plan().Supports(command))
			{
				Tuning.LastCommand.reset();
			}
		}
		k_mutex_unlock(&Tuning.Mutex);
#else
		Core.OnControl(command);
#endif
	}

	void OnTick()
	{
#ifdef CONFIG_BREEZE_MODULE_MOTORS_TUNING
		k_mutex_lock(&Tuning.Mutex, K_FOREVER);
		Tuning.LastStep = Core.OnTick();
		if (Tuning.LastStep.Reset)
		{
			Tuning.LastCommand.reset();
		}
		k_mutex_unlock(&Tuning.Mutex);
#else
		Core.OnTick();
#endif
	}

	models::MotorReport Report()
	{
#ifdef CONFIG_BREEZE_MODULE_MOTORS_TUNING
		k_mutex_lock(&Tuning.Mutex, K_FOREVER);
		const auto report = Core.Report();
		k_mutex_unlock(&Tuning.Mutex);
		return report;
#else
		return Core.Report();
#endif
	}

	bool Online()
	{
#ifdef CONFIG_BREEZE_MODULE_MOTORS_TUNING
		k_mutex_lock(&Tuning.Mutex, K_FOREVER);
		const bool online = Core.Available();
		k_mutex_unlock(&Tuning.Mutex);
		return online;
#else
		return Core.Available();
#endif
	}

	void Reset()
	{
#ifdef CONFIG_BREEZE_MODULE_MOTORS_TUNING
		k_mutex_lock(&Tuning.Mutex, K_FOREVER);
		Core.Reset();
		Tuning.LastCommand.reset();
		Tuning.LastStep = {};
		k_mutex_unlock(&Tuning.Mutex);
#else
		Core.Reset();
#endif
	}
};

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
