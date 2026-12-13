#include <breeze/shooter/speed_adapter.hpp>

#include <cstddef>
#include <etl/array.h>
#include <utility>
#include <zephyr/ztest.h>

namespace
{

template <std::size_t... Indices>
void CheckPorts(std::index_sequence<Indices...>)
{
	constexpr std::size_t count = sizeof...(Indices);
	float target{};
	float shot{};
	std::size_t samples{};
	etl::array<float, count> baseline{};
	etl::array<float, count> output{};
	breeze::shooter::SpeedAdapter<count> adapter{
	    .In = {
	        .TargetSpeed = [&target](const breeze::models::BulletSpeed& value) { target = value.Value; },
	        .ShotSpeed =
	            [&shot, &samples](const breeze::models::BulletSpeed& value) {
		            shot = value.Value;
		            ++samples;
	            },
	        .FricTargetSpeeds = {{[&baseline](const breeze::models::Rpm<float>& value) {
		        baseline[Indices] = value.Value;
	        }...}},
	    },
	};
	ramen::Pusher<breeze::models::BulletSpeed> targetSource;
	ramen::Pusher<breeze::models::BulletSpeed> shotSource;
	etl::array<ramen::Pusher<breeze::models::Rpm<float>>, count> baselineSources{};
	etl::array<ramen::Pushable<breeze::models::Rpm<float>>, count> sinks{
	    {[&output](const breeze::models::Rpm<float>& value) { output[Indices] = value.Value; }...}
	};
	targetSource >> adapter.In.TargetSpeed;
	shotSource >> adapter.In.ShotSpeed;
	for (std::size_t i = 0; i < count; ++i)
	{
		baselineSources[i] >> adapter.In.FricTargetSpeeds[i];
		adapter.Out.FricTargetSpeeds[i] >> sinks[i];
	}
	targetSource({{25.0f}});
	shotSource({{24.0f}});
	shotSource({{24.0f}});
	zassert_equal(target, 25.0f);
	zassert_equal(shot, 24.0f);
	zassert_equal(samples, 2U, "Equal measurements still represent distinct shots");
	for (std::size_t i = 0; i < count; ++i)
	{
		const float speed = 4000.0f + static_cast<float>(i);
		baselineSources[i]({speed});
		adapter.Out.FricTargetSpeeds[i]({speed + 100.0f});
		for (std::size_t j = 0; j < count; ++j)
		{
			const float expected = j <= i ? 4000.0f + static_cast<float>(j) : 0.0f;
			zassert_equal(baseline[j], expected);
			zassert_equal(output[j], j <= i ? expected + 100.0f : 0.0f);
		}
	}
}

} // namespace

ZTEST(shooter_speed_interface, test_two_wheels) { CheckPorts(std::make_index_sequence<2>{}); }

ZTEST(shooter_speed_interface, test_three_wheels) { CheckPorts(std::make_index_sequence<3>{}); }

ZTEST(shooter_speed_interface, test_six_wheels) { CheckPorts(std::make_index_sequence<6>{}); }

ZTEST_SUITE(shooter_speed_interface, nullptr, nullptr, nullptr, nullptr, nullptr);
