#include "shooter.hpp"

#include <breeze/shooter/module.hpp>
#include <limits>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
namespace breeze::shooter
{
// 在自适应算法接入前, 直接设置测试修正量, 不为控制代码暴露历史数组或写入接口.
struct SpeedAdapterTest
{
	static const auto& History(const SpeedAdapter& adapter) { return adapter._history; }
	static void SetOffset(SpeedAdapter& adapter, float offset) { adapter._offsetRpm.store(offset); }
};
} // namespace breeze::shooter
#endif

namespace
{
using namespace breeze::shooter;
using Intent = breeze::models::FiringIntent;

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
constexpr ShootSpeedAdaptConfig speed{
    .IdealSpeedMin = 24.0f,
    .IdealSpeedMax = 24.5f,
    .OverSpeedThreshold = 25.0f,
    .FricSpeedMin = 3000.0f,
    .FricSpeedMax = 5000.0f,
    .OverSpeedAdjustment = 100.0f,
    .LowSpeedAdjustment = 20.0f,
    .LowSpeedMaxCount = 3,
    .HighSpeedAdjustment = 50.0f,
};

ZTEST(shooter_adaptation, test_shot_history)
{
	SpeedAdapter adapter(speed);
	const auto& history = SpeedAdapterTest::History(adapter);
	adapter.RecordShot({{0.0f}});
	adapter.RecordShot({{-1.0f}});
	adapter.RecordShot({{std::numeric_limits<float>::quiet_NaN()}});
	adapter.RecordShot({{std::numeric_limits<float>::infinity()}});
	zassert_true(history.empty());
	adapter.RecordShot({{24.0f}});
	adapter.RecordShot({{24.0f}});
	zassert_equal(history.size(), 2U);
	for (int i = 3; i <= 50; ++i)
	{
		adapter.RecordShot({{static_cast<float>(i)}});
	}
	zassert_equal(history.size(), 50U);
	zassert_equal(history.front(), 24.0f);
	adapter.RecordShot({{51.0f}});
	zassert_equal(history.size(), 50U);
	zassert_equal(history.front(), 24.0f);
	adapter.RecordShot({{52.0f}});
	zassert_equal(history.front(), 3.0f);
	zassert_equal(history.back(), 52.0f);
	const etl::array<float, 2> baseline{4000.0f, 4100.0f};
	zassert_true(adapter.Apply(baseline) == baseline);
}

template <std::size_t N>
void CheckTargets()
{
	SpeedAdapter adapter(speed);
	etl::array<float, N> baseline{};
	for (std::size_t i = 1; i < N; ++i)
	{
		baseline[i] = static_cast<float>(i) * 100.0f;
	}
	const auto original = baseline;
	SpeedAdapterTest::SetOffset(adapter, 50.0f);
	const auto raised = adapter.Apply(baseline);
	SpeedAdapterTest::SetOffset(adapter, -150.0f);
	const auto lowered = adapter.Apply(baseline);
	zassert_true(baseline == original);
	zassert_equal(raised[0], 0.0f);
	zassert_equal(lowered[0], 0.0f);
	for (std::size_t i = 1; i < N; ++i)
	{
		zassert_equal(raised[i], original[i] + 50.0f);
		zassert_equal(lowered[i], i == 1 ? 0.0f : original[i] - 150.0f);
	}
}

ZTEST(shooter_adaptation, test_two_wheels) { CheckTargets<2>(); }
ZTEST(shooter_adaptation, test_three_wheels) { CheckTargets<3>(); }
ZTEST(shooter_adaptation, test_six_wheels) { CheckTargets<6>(); }
#endif

ShooterConfig<2> Config()
{
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
	static constexpr ShootHeatLimitConfig heat{};
#endif
	ShooterConfig<2> config{
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
	    .HeatLimitConf = heat,
#endif
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
	    .SpeedAdaptConf = speed,
#endif
	};
	for (auto& wheel : config.FricConf)
	{
		wheel.Direction = MotorDirection::Forward;
		wheel.Pid.Kp = 1.0f;
	}
	config.FricReverseSpeed = 50.0f;
	static constexpr float positions[]{0.0f, 90.0f, 180.0f, 270.0f};
	config.FeedConf.Direction = MotorDirection::Forward;
	config.FeedConf.Position = AbsoluteFeedPosition{positions};
	config.FeedConf.Shoot = {.ShootTimeOut = 1000, .HandleStuckReverseTimeout = 100, .HandleStuckReloadTimeout = 100};
	return config;
}

ZTEST(shooter_adaptation, test_wheel_targets_sleep_and_reverse)
{
	Shooter<2> shooter(Config());
	ShooterInput<2> input{.Command = Intent::Idle, .FricTargetSpeeds = {100.0f, 200.0f}};
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFricOutput(0), 100.0f);
	zassert_equal(shooter.GetFricOutput(1), 200.0f);
	input.Command = Intent::Sleep;
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFricOutput(0), 0.0f);
	input.Command = Intent::Idle;
	input.FricFeedbacks[1].Stuck = true;
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFricOutput(0), -50.0f);
	zassert_equal(shooter.GetFricOutput(1), -50.0f);
}

ZTEST(shooter_adaptation, test_module_wiring)
{
	Module<2> module(Config());
	ramen::Pusher<> tick;
	ramen::Pusher<Intent> command;
	ramen::Pusher<breeze::models::Rpm<float>> baseline;
	ramen::Pusher<breeze::models::BulletSpeed> shot;
	float torque = -1.0f;
	ramen::Pushable<float> sink = [&torque](const float& value) { torque = value; };
	tick >> module.In.Tick;
	command >> module.In.Command;
	baseline >> module.In.FricTargetSpeeds[0];
	module.Out.FricOutput[0] >> sink;
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
	shot >> module.In.ShotSpeed;
#endif
	command(Intent::Idle);
	baseline({100.0f});
	tick();
	auto update = [&]() {
		k_busy_wait(1000);
		tick();
	};
	update();
	zassert_equal(torque, 100.0f);
#ifndef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
	shot >> module.In.ShotSpeed;
#endif
	shot({{24.0f}});
	shot({{24.0f}});
	baseline({150.0f});
	update();
	zassert_equal(torque, 150.0f);
}

ZTEST_SUITE(shooter_adaptation, nullptr, nullptr, nullptr, nullptr, nullptr);
} // namespace
