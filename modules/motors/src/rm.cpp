#include <breeze/motors/module.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <drivers/bldcm/bldcm.h>
#include <new>

namespace breeze::motors
{

struct RmModule::Impl
{
	const device* Dev;
	breeze::models::MotorReport Report{};
	bool Online = false;

	explicit Impl(const device* dev) : Dev(dev) {}

	void Drive(const breeze::models::MotorControl& in)
	{
		const auto* config = motor_get_config(Dev);
		assert(config != nullptr);
		if (const auto* torque = in.Torque()) {
			assert(motor_set_torque(Dev, torque->Value) == 0);
		} else if (const auto* speed = in.Speed()) {
			const float torque = (speed->Value - Report.Speed.Value) * 0.05F;
			assert(motor_set_torque(Dev, std::clamp(torque, config->torque_min_nm, config->torque_max_nm)) == 0);
		} else if (const auto* angle = in.Angle()) {
			const float torque = (angle->Value - Report.Angle.Value) * 0.01F;
			assert(motor_set_torque(Dev, std::clamp(torque, config->torque_min_nm, config->torque_max_nm)) == 0);
		}
	}

	void Tick()
	{
		Online = get_motor_heartbeat_status(Dev) > 0;
		if (!Online) {
			Report = {};
			return;
		}
		motor_report_t raw{};
		assert(motor_get_report(Dev, &raw) == 0);
		Report.Angle.Value = raw.angle_deg;
		Report.Speed.Value = raw.speed_rpm;
		Report.Torque.Value = raw.torque_nm;
		Report.Temperature.Value = raw.temperature_c;
	}
};

RmModule::RmModule(const device* dev)
	: InControl([this](const auto& in) { P()->Drive(in); }),
	  InTick([this] { P()->Tick(); }),
	  OutReport([this](auto& out) { out = P()->Report; }),
	  OutOnline([this](auto& out) { out = P()->Online; })
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(RmModule));
	assert(dev != nullptr && device_is_ready(dev));
	std::construct_at(P(), dev);
	assert(register_motor(dev) == 0);
}

RmModule::~RmModule() { P()->~Impl(); }

RmModule::Impl* RmModule::P() { return std::launder(reinterpret_cast<Impl*>(_storage)); }

} // namespace breeze::motors
