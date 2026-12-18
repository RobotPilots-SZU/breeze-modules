#include <array>
#include <breeze/tuning.hpp>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <zephyr/kernel.h>

namespace
{
using breeze::tuning::MakeInstance;
using breeze::tuning::MkProp;

constexpr float TWO_PI = 2.0F * std::numbers::pi_v<float>;

enum class WaveType : std::uint8_t
{
	Sine = 0,   ///< 正弦波
	Square = 1, ///< 方波
};

struct WaveGenerator
{
	WaveType Type = WaveType::Sine;
	float Amplitude = 1.0F;
	float Offset = 0.0F;
	bool Enabled = true;
	float Output = 0.0F;

	float GetFreq() const { return _freq; }
	void SetFreq(float hz) { _freq = hz > 0.0F ? hz : 0.0F; }

	void Step(float dt)
	{
		if (!Enabled)
		{
			Output = 0.0F;
			return;
		}

		_phase = std::fmod(_phase + _freq * dt, 1.0F);
		if (_phase < 0.0F)
		{
			_phase += 1.0F;
		}

		switch (Type)
		{
		case WaveType::Sine:
			Output = Offset + Amplitude * std::sin(TWO_PI * _phase);
			break;
		case WaveType::Square:
			Output = Offset + (_phase < 0.5F ? Amplitude : -Amplitude);
			break;
		default:
			Output = Offset;
			break;
		}
	}

private:
	float _freq = 1.0F;
	float _phase = 0.0F;
};

WaveGenerator wave;
K_MUTEX_DEFINE(waveMutex);

const std::array waveProps = {
    MkProp("type", &wave.Type),
    MkProp<&WaveGenerator::GetFreq, &WaveGenerator::SetFreq>("freq"),
    MkProp("amp", &wave.Amplitude),
    MkProp("offset", &wave.Offset),
    MkProp("enable", &wave.Enabled),
    MkProp("out", &wave.Output, true),
};

} // namespace

int main()
{
	[[maybe_unused]] const bool ok = breeze::tuning::Register(MakeInstance("wave", wave, waveProps, &waveMutex));
	__ASSERT(ok, "Failed to register wave tuning instance");

	std::int64_t lastMs = k_uptime_get();
	while (true)
	{
		k_sleep(K_MSEC(2));
		const std::int64_t nowMs = k_uptime_get();
		const float dt = static_cast<float>(nowMs - lastMs) * 0.001F;
		lastMs = nowMs;

		k_mutex_lock(&waveMutex, K_FOREVER);
		wave.Step(dt);
		k_mutex_unlock(&waveMutex);
	}
	return 0;
}
