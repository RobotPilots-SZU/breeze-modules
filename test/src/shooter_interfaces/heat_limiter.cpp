#include "shooter.hpp"

#include <initializer_list>
#include <type_traits>
#include <utility>
#include <zephyr/ztest.h>

namespace
{
using namespace breeze::shooter;
using Intent = breeze::models::FiringIntent;
static_assert(!std::is_default_constructible_v<ShooterConfig<2>>);

constexpr float positions[]{0.0f, 90.0f, 180.0f, 270.0f};
constexpr ShootHeatLimitConfig heatConfig{
    .AllowShootCountEnable = true,
    .HeatLimitEnable = true,
    .HighHeatSpeedCoefficient = 1.0f,
    .LowHeatSpeedCoefficient = 0.5f,
    .VeryLowHeatSpeedCoefficient = 0.25f,
    .LowHeatValue = 100,
    .VeryLowHeatValue = 40,
    .NoShootHeatValue = 20,
};

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
constexpr ShootSpeedAdaptConfig speedConfig{
    .IdealSpeedMin = 24.0f,
    .IdealSpeedMax = 24.5f,
    .OverSpeedThreshold = 25.0f,
};
#endif

ShooterConfig<2> Config(const ShootHeatLimitConfig& heat)
{
	ShooterConfig<2> config{
	    .HeatLimitConf = heat,
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
	    .SpeedAdaptConf = speedConfig,
#endif
	};
	for (auto& fric : config.FricConf)
	{
		fric.Direction = MotorDirection::Forward;
	}
	config.FeedConf.Direction = MotorDirection::Forward;
	config.FeedConf.Position = AbsoluteFeedPosition{positions};
	config.FeedConf.Shoot = {
	    .ShootTimeOut = 1000,
	    .HandleStuckReverseTimeout = 100,
	    .HandleStuckReloadTimeout = 100,
	    .PositionTolerance = 0.1f
	};
	config.FeedConf.PositionPid.Kp = 1.0f;
	config.FeedConf.PositionSpeedPid.Kp = 1.0f;
	config.FeedConf.SpeedPid.Kp = 1.0f;
	return config;
}

struct Fixture
{
	Shooter<2> shooter;
	ShooterInput<2> input{
	    .Command = Intent::Idle,
	    .HeatLimit = {200},
	    .AllowShootCount = {1},
	    .FricTargetSpeeds = {100.0f, 100.0f},
	    .FeedTargetSpeed = 360.0f,
	    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
	};

	explicit Fixture(const ShootHeatLimitConfig& heat = heatConfig)
	    : shooter(Config(heat))
	{
		Update();
		zassert_equal(shooter.GetState(), ShootState::Running);
		zassert_equal(shooter.GetFeedStatus().State, FeedState::Running);
	}

	void Update() { shooter.Update(input, 0.001f); }
};
} // namespace

ZTEST(shooter_heat, test_heat_band_boundaries_and_over_limit)
{
	for (const auto& point :
	     {std::pair{0, 360.0f},
	      {99, 360.0f},
	      {100, 180.0f},
	      {159, 180.0f},
	      {160, 90.0f},
	      {179, 90.0f},
	      {180, 0.0f},
	      {200, 0.0f},
	      {201, 0.0f}})
	{
		Fixture f;
		f.input.CurrentHeat.Value = point.first;
		f.input.Command = Intent::Continuosly;
		f.Update();
		zassert_equal(f.shooter.GetFeedOutput(), point.second);
		zassert_equal(f.shooter.GetFeedStatus().State, point.second > 0 ? FeedState::RepeatShoot : FeedState::Running);
	}
}

ZTEST(shooter_heat, test_zero_ammo_blocks_both_firing_modes)
{
	for (const auto command : {Intent::Once, Intent::Continuosly})
	{
		Fixture f;
		f.input.AllowShootCount.Value = 0;
		f.input.Command = command;
		f.Update();
		zassert_equal(f.shooter.GetFeedStatus().State, FeedState::Running);
		zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
	}
}

ZTEST(shooter_heat, test_rejected_single_is_not_replayed)
{
	for (const bool heatBlocked : {false, true})
	{
		Fixture f;
		f.input.CurrentHeat.Value = heatBlocked ? 180 : 0;
		f.input.AllowShootCount.Value = heatBlocked ? 1 : 0;
		f.input.Command = Intent::Once;
		f.Update();
		zassert_equal(f.shooter.GetFeedStatus().State, FeedState::Running);
		zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
		f.input.CurrentHeat.Value = 0;
		f.input.AllowShootCount.Value = 1;
		f.Update();
		zassert_equal(f.shooter.GetFeedStatus().State, FeedState::Running);
		zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
		f.input.Command = Intent::Idle;
		f.Update();
		f.input.Command = Intent::Once;
		f.Update();
		zassert_equal(f.shooter.GetFeedOutput(), 90.0f);
		f.input.Feed.Angle = 90.0f;
		f.Update();
		zassert_equal(f.shooter.GetFeedStatus().State, FeedState::Running);
		zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
	}
}

ZTEST(shooter_heat, test_continuous_resumes_when_resources_recover)
{
	Fixture f;
	f.input.Command = Intent::Continuosly;
	f.input.AllowShootCount.Value = 0;
	f.Update();
	zassert_equal(f.shooter.GetFeedStatus().State, FeedState::Running);
	f.input.AllowShootCount.Value = 1;
	f.Update();
	zassert_equal(f.shooter.GetFeedOutput(), 360.0f);
}

ZTEST(shooter_heat, test_disabled_limits_and_sleep)
{
	Fixture f({});
	f.input.CurrentHeat.Value = 65535;
	f.input.AllowShootCount.Value = 0;
	f.input.Command = Intent::Continuosly;
	f.Update();
	zassert_equal(f.shooter.GetFeedOutput(), 360.0f);
	f.input.Command = Intent::Sleep;
	f.Update();
	zassert_equal(f.shooter.GetState(), ShootState::Sleep);
	zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
}

ZTEST(shooter_heat, test_independent_enable_flags_and_coefficients)
{
	auto conf = heatConfig;
	conf.AllowShootCountEnable = false;
	conf.HighHeatSpeedCoefficient = 0.75f;
	conf.LowHeatSpeedCoefficient = 1.0f;
	conf.VeryLowHeatSpeedCoefficient = 0.0f;
	for (const auto& point : {std::pair{0, 540.0f}, {100, 720.0f}, {160, 0.0f}})
	{
		Fixture f(conf);
		f.input.AllowShootCount.Value = 0;
		f.input.CurrentHeat.Value = point.first;
		f.input.FeedTargetSpeed = 720.0f;
		f.input.Command = Intent::Continuosly;
		f.Update();
		zassert_equal(f.shooter.GetFeedOutput(), point.second);
	}
	conf.HeatLimitEnable = false;
	conf.AllowShootCountEnable = true;
	Fixture f(conf);
	f.input.CurrentHeat.Value = 65535;
	f.input.Command = Intent::Continuosly;
	f.Update();
	zassert_equal(f.shooter.GetFeedOutput(), 360.0f);
}

ZTEST(shooter_heat, test_heat_limit_does_not_interrupt_started_single)
{
	Fixture f;
	f.input.Command = Intent::Once;
	f.Update();
	zassert_equal(f.shooter.GetFeedOutput(), 90.0f);
	f.input.CurrentHeat.Value = 200;
	f.input.AllowShootCount.Value = 0;
	f.Update();
	zassert_equal(f.shooter.GetFeedOutput(), 90.0f);
	f.input.Feed.Angle = 90.0f;
	f.Update();
	zassert_equal(f.shooter.GetFeedStatus().State, FeedState::Running);
}

ZTEST(shooter_heat, test_limiter_numeric_extremes)
{
	const HeatLimiter limiter(heatConfig);
	struct Case
	{
		std::uint16_t Current;
		std::uint16_t Limit;
		bool Allowed;
		float Coefficient;
	};
	for (const auto& point :
	     {Case{0, 0, false, 0.0f},
	      {65535, 0, false, 0.0f},
	      {65535, 65535, false, 0.0f},
	      {0, 65535, true, 1.0f},
	      {65514, 65535, true, 0.25f},
	      {65515, 65535, false, 0.0f},
	      {65494, 65535, true, 0.5f},
	      {65434, 65535, true, 1.0f}})
	{
		const auto result = limiter.Update({point.Current}, {point.Limit}, {1});
		zassert_equal(result.AllowShoot, point.Allowed);
		zassert_equal(result.SpeedCoefficient, point.Coefficient);
	}
}

ZTEST(shooter_heat, test_limiter_independent_enable_combinations)
{
	for (const bool heatEnabled : {false, true})
	{
		for (const bool ammoEnabled : {false, true})
		{
			auto conf = heatConfig;
			conf.HeatLimitEnable = heatEnabled;
			conf.AllowShootCountEnable = ammoEnabled;
			const HeatLimiter limiter(conf);
			const auto noAmmo = limiter.Update({0}, {200}, {0});
			zassert_equal(noAmmo.AllowShoot, !ammoEnabled);
			zassert_equal(noAmmo.SpeedCoefficient, ammoEnabled ? 0.0f : 1.0f);
			const auto noHeat = limiter.Update({200}, {200}, {1});
			zassert_equal(noHeat.AllowShoot, !heatEnabled);
			zassert_equal(noHeat.SpeedCoefficient, heatEnabled ? 0.0f : 1.0f);
			const auto neither = limiter.Update({200}, {200}, {0});
			zassert_equal(neither.AllowShoot, !heatEnabled && !ammoEnabled);
		}
	}
}

ZTEST(shooter_heat, test_limiter_equal_thresholds)
{
	auto conf = heatConfig;
	conf.NoShootHeatValue = 20;
	conf.VeryLowHeatValue = 20;
	conf.LowHeatValue = 20;
	const HeatLimiter limiter(conf);
	const auto stopped = limiter.Update({0}, {20}, {1});
	zassert_false(stopped.AllowShoot);
	const auto high = limiter.Update({0}, {21}, {1});
	zassert_true(high.AllowShoot);
	zassert_equal(high.SpeedCoefficient, 1.0f);
	conf.NoShootHeatValue = 0;
	conf.VeryLowHeatValue = 0;
	conf.LowHeatValue = 0;
	const HeatLimiter zeroThresholds(conf);
	zassert_false(zeroThresholds.Update({0}, {0}, {1}).AllowShoot);
	zassert_true(zeroThresholds.Update({0}, {1}, {1}).AllowShoot);
}

ZTEST(shooter_heat, test_zero_coefficient_only_stops_continuous_firing)
{
	auto conf = heatConfig;
	conf.VeryLowHeatSpeedCoefficient = 0.0f;
	for (const float targetSpeed : {0.0f, 360.0f})
	{
		Fixture f(conf);
		f.input.CurrentHeat.Value = 160;
		f.input.FeedTargetSpeed = targetSpeed;
		f.input.Command = Intent::Continuosly;
		f.Update();
		zassert_equal(f.shooter.GetFeedStatus().State, FeedState::Running);
		f.input.Command = Intent::Once;
		f.Update();
		zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
		f.input.Command = Intent::Idle;
		f.Update();
		f.input.Command = Intent::Once;
		f.Update();
		zassert_equal(f.shooter.GetFeedOutput(), 90.0f);
	}
}

ZTEST(shooter_heat, test_heat_limit_recovers_continuous_firing)
{
	Fixture f;
	f.input.Command = Intent::Continuosly;
	f.Update();
	zassert_equal(f.shooter.GetFeedStatus().State, FeedState::RepeatShoot);
	f.input.CurrentHeat.Value = 180;
	f.input.Feed = {.Speed = 12.0f, .Angle = 30.0f};
	f.Update();
	zassert_equal(f.shooter.GetFeedStatus().State, FeedState::RepeatShoot);
	zassert_equal(f.shooter.GetFeedOutput(), -12.0f);
	f.input.Feed.Speed = 0.0f;
	f.input.AllowShootCount.Value = 0;
	f.input.CurrentHeat.Value = 0;
	f.Update();
	zassert_equal(f.shooter.GetFeedStatus().State, FeedState::RepeatShoot);
	zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
	f.input.AllowShootCount.Value = 1;
	f.input.CurrentHeat.Value = 100;
	f.Update();
	zassert_equal(f.shooter.GetFeedStatus().State, FeedState::RepeatShoot);
	zassert_equal(f.shooter.GetFeedOutput(), 180.0f);
}

ZTEST(shooter_heat, test_heat_pause_does_not_cancel_repeat_intent)
{
	Fixture f;
	f.input.Command = Intent::Continuosly;
	f.Update();
	f.input.CurrentHeat.Value = 180;
	f.input.Feed.Angle = 30.0f;
	f.Update();
	zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
	f.input.CurrentHeat.Value = 0;
	f.input.Command = Intent::Once;
	f.Update();
	zassert_equal(f.shooter.GetFeedOutput(), 60.0f);
	f.input.Command = Intent::Idle;
	f.Update();
	f.input.Command = Intent::Once;
	f.Update();
	zassert_equal(f.shooter.GetFeedOutput(), 150.0f);
}

ZTEST(shooter_heat, test_stuck_preempts_next_single)
{
	Fixture f;
	f.input.Command = Intent::Once;
	f.Update();
	f.input.Command = Intent::Idle;
	f.Update();
	f.input.Feed.Stuck = true;
	f.input.Command = Intent::Once;
	f.Update();
	zassert_equal(f.shooter.GetFeedStatus().State, FeedState::Stuck);
	zassert_equal(f.shooter.GetFeedOutput(), 0.0f);
}

ZTEST(shooter_heat, test_single_steps_from_last_target_despite_overshoot)
{
	auto config = Config(heatConfig);
	config.FeedConf.Shoot.PositionTolerance = 0.5f;
	Shooter<2> shooter(config);
	ShooterInput<2> input{
	    .Command = Intent::Idle,
	    .HeatLimit = {200},
	    .AllowShootCount = {10},
	    .FricTargetSpeeds = {100.0f, 100.0f},
	    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
	};
	auto update = [&](Intent intent, float angle) {
		input.Command = intent;
		input.Feed.Angle = angle;
		shooter.Update(input, 0.001f);
	};
	update(Intent::Idle, 0.0f);
	update(Intent::Once, 0.0f);
	update(Intent::Idle, 90.0f);
	input.CurrentHeat.Value = 180;
	update(Intent::Once, 90.0f);
	input.CurrentHeat.Value = 0;
	update(Intent::Once, 90.0f);
	zassert_equal(shooter.GetFeedOutput(), 0.0f);
	update(Intent::Idle, 93.31f);
	shooter.Update(input, 1.0f);
	zassert_equal(shooter.GetFeedStatus().State, FeedState::Running);
	zassert_within(shooter.GetFeedOutput(), -3.31f, 0.001f);
	update(Intent::Idle, 93.31f);
	zassert_within(shooter.GetFeedOutput(), -3.31f, 0.001f);
	update(Intent::Once, 93.31f);
	zassert_within(shooter.GetFeedOutput(), 86.69f, 0.001f);
	update(Intent::Once, 93.31f);
	zassert_within(shooter.GetFeedOutput(), 86.69f, 0.001f);
}

ZTEST(shooter_heat, test_single_advances_from_alignment_target_across_turns)
{
	constexpr float forwardPositions[]{0.0f, 120.0f, 240.0f};
	constexpr float reversePositions[]{0.0f, 240.0f, 120.0f};
	for (const auto direction : {MotorDirection::Forward, MotorDirection::Reverse})
	{
		for (const bool relative : {false, true})
		{
			auto config = Config(heatConfig);
			config.FeedConf.Direction = direction;
			if (relative)
			{
				config.FeedConf.Position = RelativeFeedPosition{
				    .Step = 120.0f, .Reset = {.ResetSpeed = -10.0f, .ResetTimeOut = 1}
				};
			}
			else
			{
				config.FeedConf.Position = AbsoluteFeedPosition{
				    direction == MotorDirection::Forward ? forwardPositions : reversePositions
				};
			}
			Shooter<2> shooter(config);
			ShooterInput<2> input{
			    .Command = Intent::Idle,
			    .HeatLimit = {200},
			    .AllowShootCount = {1},
			    .FricTargetSpeeds = {100.0f, 100.0f},
			    .FeedTargetSpeed = 360.0f,
			    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
			};
			auto update = [&]() { shooter.Update(input, 0.001f); };
			update();
			update();
			zassert_equal(shooter.GetState(), ShootState::Running);
			const float sign = direction == MotorDirection::Forward ? 1.0f : -1.0f;
			input.Feed.Angle = direction == MotorDirection::Forward ? 10.0f : 350.0f;
			input.Command = Intent::Continuosly;
			update();
			input.Command = Intent::Idle;
			update();
			zassert_equal(shooter.GetFeedOutput(), sign * 110.0f);
			input.Command = Intent::Once;
			update();
			zassert_equal(shooter.GetFeedStatus().State, FeedState::SingleShoot);
			zassert_equal(shooter.GetFeedOutput(), sign * 230.0f);
			input.Feed.Angle = direction == MotorDirection::Forward ? 120.0f : 240.0f;
			update();
			zassert_equal(shooter.GetFeedOutput(), sign * 120.0f);
			input.Command = Intent::Idle;
			update();
			input.Command = Intent::Once;
			update();
			zassert_equal(shooter.GetFeedOutput(), sign * 120.0f);
			shooter.Update(input, 1.0f);
			zassert_equal(shooter.GetFeedStatus().State, FeedState::Running);
			update();
			zassert_equal(shooter.GetFeedOutput(), sign * 120.0f);
			input.Command = Intent::Idle;
			update();
			input.Command = Intent::Once;
			update();
			zassert_equal(shooter.GetFeedOutput(), sign * 240.0f);
			input.Feed.Angle = direction == MotorDirection::Forward ? 240.0f : 120.0f;
			update();
			zassert_equal(shooter.GetFeedOutput(), sign * 120.0f);
			input.Feed.Angle = 0.0f;
			update();
			zassert_equal(shooter.GetFeedOutput(), 0.0f);
		}
	}
}

ZTEST_SUITE(shooter_heat, nullptr, nullptr, nullptr, nullptr, nullptr);
