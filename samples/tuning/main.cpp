#include <array>
#include <breeze/tuning.hpp>
#include <cstdint>
#include <zephyr/kernel.h>

namespace
{
using breeze::tuning::MkProp;

enum class DemoMode : std::uint8_t
{
	Idle = 0,
	Velocity = 1,
	Position = 2,
};

struct DemoController
{
	float Kp = 1.5F;
	float Ki = 0.05F;
	std::int32_t Target = 100;
	std::uint32_t TickCount = 0;
	bool Enabled = true;
	DemoMode Mode = DemoMode::Idle;

	float GetOutput() const { return _output; }
	void SetOutput(float value) { _output = value; }

private:
	float _output = 0.0F;
};

DemoController demo;
K_MUTEX_DEFINE(demoMutex);

// 混用 Direct 裸指针（零 thunk 开销）与 Callback 成员函数，统一由 demoMutex 保护
const std::array demoProps = {
    MkProp("kp", &demo.Kp),
    MkProp("ki", &demo.Ki),
    MkProp("target", &demo.Target),
    MkProp("ticks", &demo.TickCount, true),
    MkProp("enabled", &demo.Enabled),
    MkProp("mode", &demo.Mode),
    MkProp<&DemoController::GetOutput, &DemoController::SetOutput>("output"),
};

} // namespace

int main()
{
	[[maybe_unused]] const bool ok =
	    breeze::tuning::Register(breeze::tuning::MakeInstance("demo", demo, demoProps, &demoMutex));
	__ASSERT(ok, "Failed to register tuning demo instance");

	while (true)
	{
		k_mutex_lock(&demoMutex, K_FOREVER);
		++demo.TickCount;
		if (demo.Enabled)
		{
			demo.SetOutput(demo.Kp * static_cast<float>(demo.Target));
		}
		k_mutex_unlock(&demoMutex);
		k_sleep(K_MSEC(10));
	}
	return 0;
}
