#include <breeze/motors/module.hpp>
#include <cassert>
#include <drivers/bldcm/bldcm.h>
#include <new>

namespace breeze::motors
{

struct LkModule::Impl
{
	const device* Dev;
	breeze::models::MotorReport Report{};
	bool Online = false;

	explicit Impl(const device* dev) : Dev(dev) {}

	void Drive(const breeze::models::MotorControl& in)
	{
		const auto capabilities = motor_get_capabilities(Dev);
		if (const auto* torque = in.Torque()) {
			assert(motor_set_torque(Dev, torque->Value) == 0);
		} else if (const auto* speed = in.Speed()) {
			assert((capabilities & MOTOR_CAP_SPEED) != 0U);
			assert(motor_set_speed(Dev, speed->Value) == 0);
		} else if (const auto* angle = in.Angle()) {
			assert((capabilities & MOTOR_CAP_POSITION) != 0U);
			assert(motor_set_position(Dev, angle->Value) == 0);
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

LkModule::LkModule(const device* dev)
	: InControl([this](const auto& in) { P()->Drive(in); }),
	  InTick([this] { P()->Tick(); }),
	  OutReport([this](auto& out) { out = P()->Report; }),
	  OutOnline([this](auto& out) { out = P()->Online; })
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(LkModule));
	assert(dev != nullptr && device_is_ready(dev));
	std::construct_at(P(), dev);
	assert(register_motor(dev) == 0);
}

LkModule::~LkModule() { P()->~Impl(); }

LkModule::Impl* LkModule::P() { return std::launder(reinterpret_cast<Impl*>(_storage)); }

} // namespace breeze::motors
