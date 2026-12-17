#include <breeze/motors/module.hpp>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>

breeze::motors::Module motor{
	DEVICE_DT_GET(DT_NODELABEL(motor2)),
	{.SpeedPid = breeze::motors::PidConfig{}, .PositionPid = breeze::motors::PidConfig{}, .DebugName = "m1"}
};
int main()
{
	static ramen::Pusher<> tick;
	tick >> motor.InTick;
	while (true)
	{
		tick();
		k_sleep(K_MSEC(1));
	}
}
