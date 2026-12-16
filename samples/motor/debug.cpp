#include <breeze/motors/module.hpp>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>

int main()
{
	// 使用设备的扭矩接口运行软件双环。增益初始为零，等待 Shell 设置参数和目标。
	static breeze::motors::Module motor{
	    DEVICE_DT_GET(DT_NODELABEL(motor1)),
	    {.SpeedPid = breeze::motors::PidConfig{}, .PositionPid = breeze::motors::PidConfig{}, .DebugName = "motor1"}
	};
	ramen::Pusher<> tick;
	tick >> motor.InTick;
	while (true)
	{
		tick();
		k_sleep(K_MSEC(1));
	}
}
