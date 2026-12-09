#include <breeze/motors/module.hpp>
#include <drivers/bldcm/bldcm.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

namespace
{
using namespace breeze;

struct FakeMotor
{
	uint32_t Caps{};
	bool SingleTurn{};
	bool Online = true;
	motor_report_t Report{};
	int TorqueWrites{}, SpeedWrites{}, MitWrites{};
	float Nm{}, Velocity{}, Angle{};
	motor_impedance_command_t Mit{};
} fake;

const motor_config_t limits{.position_min = -720, .position_max = 720, .speed_min = -600, .speed_max = 600,
                            .torque_min = -4, .torque_max = 4, .angle_reference = MOTOR_ANGLE_DEVICE_ZERO};
const motor_config_t singleTurn{.position_min = -180, .position_max = 180, .speed_min = -600, .speed_max = 600,
                                .angle_reference = MOTOR_ANGLE_DEVICE_ZERO, .position_period = 360};
const motor_driver_api_t api{
    .is_online = [](const device*) -> int { return fake.Online; },
    .get_config = [](const device*) { return fake.SingleTurn ? &singleTurn : &limits; },
    .get_capabilities = [](const device*) { return fake.Caps; },
    .set_torque = [](const device*, float nm) { ++fake.TorqueWrites; fake.Nm = nm; return 0; },
    .set_speed = [](const device*, float speed) { ++fake.SpeedWrites; fake.Velocity = speed; return 0; },
    .set_position = [](const device*, float angle) { fake.Angle = angle; return 0; },
    .set_impedance = [](const device*, const motor_impedance_command_t* cmd) {
	    ++fake.MitWrites; fake.Mit = *cmd; return 0;
    },
    .get_report = [](const device*, motor_report_t* report) { *report = fake.Report; },
};
DEVICE_DEFINE(test_motor, "test_motor", nullptr, nullptr, nullptr, nullptr, POST_KERNEL, 90, &api);

ZTEST(motors, single_turn_position_discards_turns_not_phase)
{
	fake = {};
	fake.SingleTurn = true;
	fake.Caps = MOTOR_CAP_POSITION;
	motors::Module native(DEVICE_GET(test_motor), {});
	native.InControl(models::MultiTurnDegree<float>{810});
	zassert_equal(fake.Angle, 90);
	native.InControl(models::MultiTurnDegree<float>{-720});
	zassert_equal(fake.Angle, 0);
	fake.Caps = MOTOR_CAP_IMPEDANCE;
	motors::Module mit(DEVICE_GET(test_motor), {.MitPosition = motors::MitPositionGains{1, 1}});
	mit.InControl(models::MultiTurnDegree<float>{-810});
	zassert_equal(fake.Mit.position, -90);
}

ZTEST(motors, single_turn_outer_loop_uses_nearest_equivalent_target)
{
	fake = {};
	fake.SingleTurn = true;
	fake.Caps = MOTOR_CAP_SPEED;
	fake.Report.angle = 710;
	fake.Report.valid_mask = MOTOR_REPORT_VALID_ANGLE;
	motors::Module motor(DEVICE_GET(test_motor), {.PositionPid = motors::PidConfig{.Kp = 1}});
	motor.InControl(models::MultiTurnDegree<float>{10});
	k_sleep(K_TICKS(2));
	motor.InTick();
	zassert_equal(fake.Velocity, 120); // +20° -> +20 rpm, not -700°
}

ZTEST(motors, encoder_delta_uses_signed_travel_estimate)
{
	zassert_equal(motor_unwrap_delta(2 - 358, 360, 4), 4);
	zassert_equal(motor_unwrap_delta(358 - 2, 360, -4), -4);
	zassert_equal(motor_unwrap_delta(250 - 10, 360, 230), 240);
	zassert_equal(motor_unwrap_delta(10 - 250, 360, -230), -240);
	zassert_equal(motor_unwrap_delta(250 - 10, 360, 0), -120);
	zassert_equal(motor_unwrap_delta(-1, 360, 1), -1); // near zero, no spurious turn
}

ZTEST(motors, native_paths_and_telemetry)
{
	fake = {};
	fake.Caps = MOTOR_CAP_TORQUE | MOTOR_CAP_SPEED | MOTOR_CAP_POSITION | MOTOR_CAP_IMPEDANCE;
	motors::Module motor(DEVICE_GET(test_motor), {.MitSpeedKd = 1.0F});
	motor.InControl(models::Rpm<float>{-10});
	zassert_equal(fake.Velocity, -60);
	motor.InControl(models::MultiTurnDegree<float>{540});
	zassert_equal(fake.Angle, 540);
	fake.Report.angle = 370;
	fake.Report.speed = -120;
	fake.Report.valid_mask = MOTOR_REPORT_VALID_ANGLE | MOTOR_REPORT_VALID_SPEED;
	motor.InTick();
	models::MotorReport report{};
	motor.OutReport(report);
	zassert_equal(report.Angle.Value, 370);
	zassert_equal(report.Speed.Value, -20);
	zassert_equal(fake.SpeedWrites, 1);
	zassert_equal(fake.MitWrites, 0);
	fake.Online = false;
	motor.InTick();
	bool online = true;
	motor.OutOnline(online);
	motor.OutReport(report);
	zassert_false(online);
	zassert_equal(report.Angle.Value, 0);
}

ZTEST(motors, impedance_fields_do_not_leak_between_targets)
{
	fake = {};
	fake.Caps = MOTOR_CAP_IMPEDANCE;
	motors::Module motor(DEVICE_GET(test_motor), {.MitSpeedKd = 0.5F, .MitPosition = motors::MitPositionGains{2, 1}});
	motor.InControl(models::MultiTurnDegree<float>{450});
	zassert_equal(fake.Mit.position, 450);
	zassert_equal(fake.Mit.kp, 2);
	zassert_equal(fake.Mit.kd, 1);
	motor.InControl(models::Rpm<float>{5});
	zassert_equal(fake.Mit.velocity, 30);
	zassert_equal(fake.Mit.kd, 0.5F);
	zassert_equal(fake.Mit.kp, 0);
	motor.InControl(models::NewtonMeter<float>{3});
	zassert_equal(fake.Mit.torque_ff, 3);
	zassert_equal(fake.Mit.kd, 0);
	zassert_equal(fake.Mit.velocity, 0);
	zassert_equal(fake.MitWrites, 3);
}

ZTEST(motors, cascade_pauses_writes_without_speed_feedback)
{
	fake = {};
	fake.Caps = MOTOR_CAP_TORQUE;
	fake.Report.valid_mask = MOTOR_REPORT_VALID_ANGLE | MOTOR_REPORT_VALID_SPEED;
	motors::Module motor(DEVICE_GET(test_motor), {.SpeedPid = motors::PidConfig{.Kp = 1},
	                                                  .PositionPid = motors::PidConfig{.Kp = 1}});
	motor.InControl(models::MultiTurnDegree<float>{30});
	k_sleep(K_TICKS(2));
	motor.InTick();
	zassert_equal(fake.Nm, 4); // 扭矩限幅
	fake.Report.angle = 27;
	fake.Report.speed = 6;
	k_sleep(K_TICKS(2));
	motor.InTick();
	zassert_equal(fake.Nm, 2); // 3 rpm 目标，1 rpm 反馈
	fake.Report.valid_mask = MOTOR_REPORT_VALID_ANGLE;
	motor.InTick();
	zassert_equal(fake.Nm, 2);
	zassert_equal(fake.TorqueWrites, 2);
	motor.InControl(models::NewtonMeter<float>{-1});
	motor.InTick();
	zassert_equal(fake.Nm, -1);
	zassert_equal(fake.TorqueWrites, 3);
	motor.InControl(models::Rpm<float>{5});
	motor.InTick(); // 进入软件速度环但没有速度反馈，驱动继续保持 -1 N·m。
	zassert_equal(fake.TorqueWrites, 3);
}

ZTEST(motors, position_outer_loop_can_run_without_host_speed_feedback)
{
	fake = {};
	fake.Caps = MOTOR_CAP_SPEED;
	fake.Report.valid_mask = MOTOR_REPORT_VALID_ANGLE;
	motors::Module motor(DEVICE_GET(test_motor), {.PositionPid = motors::PidConfig{.Kp = 2}});
	motor.InControl(models::MultiTurnDegree<float>{500});
	k_sleep(K_TICKS(2));
	motor.InTick();
	zassert_equal(fake.Velocity, limits.speed_max);
	fake.Report.valid_mask = MOTOR_REPORT_VALID_SPEED;
	motor.InTick();
	zassert_equal(fake.Velocity, limits.speed_max);
	zassert_equal(fake.SpeedWrites, 1);
}
} // namespace
