#include "breeze/models/unit.hpp"
#include "zephyr/sleep.h"
#include <breeze/models/device.hpp>
#include <breeze/motors/module.hpp>
#include <ramen.hpp>
#include <zephyr/devicetree.h>
#include <ramenx/time.hpp>
#include <zephyr/kernel.h>

struct Controller
{
	ramen::Pusher<breeze::models::MotorControl> OutControl;
	ramen::Pushable<> InTick = [this](){ OnTick();};
	ramen::Puller<bool> InOnline;
	ramen::Puller<breeze::models::MotorReport> InReport;

	breeze::models::MotorReport Report {};
	bool Online {};

	private:
	void OnTick()
	{
		InReport(Report);
		InOnline(Online); }
} controller;

breeze::motors::Module motor{
    DEVICE_DT_GET(DT_NODELABEL(motor2)),
    {
		.MitSpeedKd{{1.7f * 9.f * 3.14f / 180.0f}},
		.MitPosition{{.Kp = 22.0f * 9.f * 3.14f / 180.0f, .Kd = 2.0f * 9.f * 3.14f / 180.0f}}
	}
};

ramen::FrameProvider<4096> controlFrame {{
	.period = K_MSEC(1),
	.priority = 2,
	.name = "control_frame"
}};
ramen::FrameProvider<4096> inspectFrame {{
	.period = K_MSEC(20),
	.priority = 5,
	.name = "inspect_frame"
}};

int main()
{
	controlFrame.out >> motor.InTick;
	controller.OutControl >> motor.InControl;

	inspectFrame.out >> controller.InTick;
	controller.InReport >> motor.OutReport;
	controller.InOnline >> motor.OutOnline;

	controlFrame.start();
	inspectFrame.start();

	while(true)
	{
		// 10Nm转3秒
		controller.OutControl(breeze::models::NewtonMeter<float>{10.0f});
		k_sleep_ticks(K_SECONDS(3));

		// 卸力1秒
		controller.OutControl(breeze::models::NewtonMeter<float>{0.0f});
		k_sleep_ticks(K_SECONDS(1));

		// 30RPM转3秒
		controller.OutControl(breeze::models::Rpm<float>{ 30.0f});
		k_sleep_ticks(K_SECONDS(3));

		// 卸力1秒
		controller.OutControl(breeze::models::NewtonMeter<float>{0.0f});
		k_sleep_ticks(K_SECONDS(1));

		// 锁定到0位置3秒
		controller.OutControl(breeze::models::MultiTurnDegree<float>{ 0.0f});
		k_sleep_ticks(K_SECONDS(3));

		// 锁定到180位置3秒
		controller.OutControl(breeze::models::MultiTurnDegree<float>{ 180.0f});
		k_sleep_ticks(K_SECONDS(3));
	}

	return 0;
}
