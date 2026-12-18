#include "shooter.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>

#include <zephyr/ztest.h>

namespace
{
using namespace breeze::shooter;

FeedConfig Config()
{
	static constexpr float positions[]{0.0f, 90.0f, 180.0f, 270.0f};
	FeedConfig config{};
	config.Direction = MotorDirection::Forward;
	config.Position = AbsoluteFeedPosition{positions};
	config.PositionPid.Kp = 1.0f;
	config.PositionSpeedPid.Kp = 1.0f;
	config.Shoot = {
	    .ShootTimeOut = 10,
	    .HandleStuckReverseTimeout = 100,
	    .HandleStuckReloadTimeout = 100,
	    .PositionTolerance = 0.5f
	};
	return config;
}

ZTEST(shooter_feed, test_absolute_repeat_jam_returns_to_last_passed_slot)
{
	constexpr float forward[]{0.0f, 90.0f, 180.0f, 270.0f};
	constexpr float reverse[]{0.0f, 270.0f, 180.0f, 90.0f};
	for (const bool reversed : {false, true})
	{
		auto config = Config();
		config.Direction = reversed ? MotorDirection::Reverse : MotorDirection::Forward;
		config.Position = AbsoluteFeedPosition{reversed ? reverse : forward};
		const float sign = reversed ? -1.0f : 1.0f;
		for (float travel : {90.0f, 100.0f, 160.0f})
		{
			Feed feed(config);
			const float jam = reversed ? 360.0f - travel : travel;
			feed.Update(ShootState::Running, {}, {}, 0.001f);
			const FeedCmd repeat{.Command = FeedCommand::Repeat, .TargetSpeed = 360.0f};
			feed.Update(ShootState::Running, repeat, {}, 0.001f);
			feed.Update(ShootState::Running, repeat, {.Angle = jam, .Stuck = true}, 0.001f);
			zassert_equal(feed.GetStatus().State, FeedState::Stuck);
			feed.Update(ShootState::Running, {}, {.Angle = jam}, 0.001f);
			zassert_equal(feed.GetStatus().State, FeedState::Reverse);
			zassert_equal(feed.GetOutput(), -sign * travel);
			feed.Update(ShootState::Running, {}, {}, 0.001f);
			zassert_equal(feed.GetStatus().State, FeedState::Reload);
			zassert_equal(feed.GetOutput(), sign * 90.0f);
			feed.Update(ShootState::Running, {}, {.Angle = reversed ? 270.0f : 90.0f}, 0.001f);
			zassert_equal(feed.GetStatus().State, FeedState::Running);
		}
	}
}

ZTEST(shooter_feed, test_absolute_repeat_jam_uses_shortest_path)
{
	constexpr float positions[]{0.0f, 140.0f, 270.0f, 315.0f};
	auto config = Config();
	config.Position = AbsoluteFeedPosition{positions};
	Feed feed(config);
	feed.Update(ShootState::Running, {}, {}, 0.001f);
	const FeedCmd repeat{.Command = FeedCommand::Repeat, .TargetSpeed = 360.0f};
	feed.Update(ShootState::Running, repeat, {}, 0.001f);
	feed.Update(ShootState::Running, repeat, {.Angle = 230.0f, .Stuck = true}, 0.001f);
	feed.Update(ShootState::Running, {}, {.Angle = 230.0f}, 0.001f);
	// 从 230° 到退弹目标 0° 的最短路径为 +130°.
	zassert_equal(feed.GetOutput(), 130.0f);
	feed.Update(ShootState::Running, {}, {.Angle = 300.0f}, 0.001f);
	zassert_equal(feed.GetOutput(), 60.0f);
	feed.Update(ShootState::Running, {}, {}, 0.001f);
	zassert_equal(feed.GetOutput(), 140.0f);
}

ZTEST(shooter_feed, test_stuck_during_running_hold)
{
	Feed feed(Config());
	feed.Update(ShootState::Running, {}, {}, 0.001f);
	feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.001f);
	auto hold = [&](float angle, bool stuck, float dt = 0.001f) {
		feed.Update(ShootState::Running, {}, {.Angle = angle, .Stuck = stuck}, dt);
	};
	hold(93.31f, false, 0.011f);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	zassert_within(feed.GetOutput(), -3.31f, 0.001f);

	hold(93.31f, true);
	zassert_equal(feed.GetStatus().State, FeedState::Stuck);
	zassert_equal(feed.GetOutput(), 0.0f);
	hold(93.31f, true);
	zassert_equal(feed.GetStatus().State, FeedState::Reverse);
	zassert_within(feed.GetOutput(), -93.31f, 0.001f);
	hold(0.0f, false);
	zassert_equal(feed.GetStatus().State, FeedState::Reload);
	zassert_equal(feed.GetOutput(), 90.0f);

	// 重试耗尽时锁定 60°, 反馈变化不应覆盖保持目标.
	hold(60.0f, true);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	zassert_equal(feed.GetOutput(), 0.0f);
	hold(63.0f, true);
	zassert_equal(feed.GetOutput(), -3.0f);
	hold(63.0f, false);
	zassert_equal(feed.GetOutput(), -3.0f);
	hold(63.0f, true);
	zassert_equal(feed.GetStatus().State, FeedState::Stuck);
	zassert_equal(feed.GetOutput(), 0.0f);
}

ZTEST(shooter_feed, test_reverse_near_zero_does_not_add_a_turn)
{
	Feed feed(Config());
	feed.Update(ShootState::Running, {}, {}, 0.001f);
	feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.001f);
	feed.Update(ShootState::Running, {}, {.Angle = 359.9f, .Stuck = true}, 0.001f);
	feed.Update(ShootState::Running, {}, {.Angle = 359.9f}, 0.001f);
	zassert_equal(feed.GetStatus().State, FeedState::Reverse);
	zassert_within(feed.GetOutput(), 0.1f, 0.001f);
}

ZTEST(shooter_feed, test_absolute_retry_limit_waits_for_release)
{
	auto config = Config();
	config.Shoot.RetryMaxCount = 2;
	Feed feed(config);
	auto tick = [&](float angle, bool stuck, float dt = 0.001f) {
		feed.Update(ShootState::Running, {}, {.Angle = angle, .Stuck = stuck}, dt);
	};
	tick(0, false);
	feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.001f);
	tick(45, true);
	for (int attempt = 0; attempt < 2; ++attempt)
	{
		zassert_equal(feed.GetStatus().State, FeedState::Stuck);
		tick(45, false);
		zassert_equal(feed.GetOutput(), -45.0f);
		tick(0, false);
		zassert_equal(feed.GetStatus().State, FeedState::Reload);
		tick(45, true);
	}
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	zassert_equal(feed.GetOutput(), 0.0f);
	const FeedCmd single{.Command = FeedCommand::Single};
	feed.Update(ShootState::Running, single, {.Angle = 48, .Stuck = true}, 0.11f);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	zassert_equal(feed.GetOutput(), -3.0f);
	tick(48, false);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	feed.Update(ShootState::Running, single, {.Angle = 48}, 0.001f);
	zassert_equal(feed.GetStatus().State, FeedState::SingleShoot);
	zassert_equal(feed.GetOutput(), 42.0f);
}

ZTEST(shooter_feed, test_relative_retry_limit_holds_position)
{
	for (const bool reversed : {false, true})
	{
		auto config = Config();
		config.Direction = reversed ? MotorDirection::Reverse : MotorDirection::Forward;
		config.Position = RelativeFeedPosition{.Step = 90.0f, .Reset = {.ResetSpeed = reversed ? 20.0f : -20.0f, .ResetTimeOut = 50}};
		config.SpeedPid.Kp = 1.0f;
		Feed feed(config);
		const float sign = reversed ? -1.0f : 1.0f;
		auto tick = [&](float travel, bool stuck, float dt = 0.001f) {
			const float angle = std::fmod(sign * travel + 360.0f, 360.0f);
			feed.Update(ShootState::Running, {}, {.Angle = angle, .Stuck = stuck}, dt);
			return feed.GetOutput() * sign;
		};
		tick(0, false);
		tick(0, false, 0.06f);
		feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.001f);
		tick(40, true);
		zassert_equal(tick(40, true), -90.0f);
		zassert_equal(tick(-50, false), 90.0f);
		zassert_equal(tick(20, true), 0.0f);
		zassert_equal(feed.GetStatus().State, FeedState::Running);
		zassert_equal(tick(19, true), 1.0f);
		zassert_equal(tick(19, false), 1.0f);
		zassert_equal(feed.GetStatus().State, FeedState::Running);
	}
}

ZTEST(shooter_feed, test_timeout_preserves_full_turns)
{
	Feed feed(Config());
	auto update = [&](FeedCommand command, float angle, float dt = 0.001f) {
		feed.Update(ShootState::Running, {.Command = command}, {.Angle = angle}, dt);
	};
	update(FeedCommand::Hold, 0.0f);
	for (int i = 1; i <= 4; ++i)
	{
		update(FeedCommand::Single, 0.0f);
		update(FeedCommand::Hold, 0.0f, 0.006f);
		zassert_equal(feed.GetStatus().State, FeedState::SingleShoot);
		zassert_equal(feed.GetOutput(), i * 90.0f);
		update(FeedCommand::Hold, 0.0f, 0.006f);
		zassert_equal(feed.GetStatus().State, FeedState::Running);
	}
	zassert_equal(feed.GetOutput(), 360.0f);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	update(FeedCommand::Single, 0.0f);
	zassert_equal(feed.GetOutput(), 450.0f);
	update(FeedCommand::Hold, 120.0f);
	update(FeedCommand::Hold, 240.0f);
	update(FeedCommand::Hold, 0.0f);
	zassert_equal(feed.GetOutput(), 90.0f);
}

ZTEST(shooter_feed, test_single_preserves_position_integral)
{
	auto config = Config();
	config.PositionPid.Kp = 0.0f;
	config.PositionPid.Ki = 1.0f;
	Feed feed(config);
	feed.Update(ShootState::Running, {}, {}, 0.005f);
	feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.005f);
	feed.Update(ShootState::Running, {}, {}, 0.006f);
	feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.006f);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	zassert_within(feed.GetOutput(), 90.0f * 0.017f, 0.001f);
}

ZTEST(shooter_feed, test_repeat_after_timeout_requires_current_command)
{
	for (const bool keepRepeat : {false, true})
	{
		Feed feed(Config());
		const FeedCmd repeat{.Command = FeedCommand::Repeat, .TargetSpeed = 360.0f};
		feed.Update(ShootState::Running, {}, {}, 0.001f);
		feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.001f);
		feed.Update(ShootState::Running, repeat, {.Angle = 89.4f}, 0.005f);
		zassert_equal(feed.GetStatus().State, FeedState::SingleShoot);
		const FeedCmd command = keepRepeat ? repeat : FeedCmd{};
		feed.Update(ShootState::Running, command, {.Angle = 89.4f}, 0.006f);
		zassert_equal(feed.GetStatus().State, FeedState::Running);
		zassert_within(feed.GetOutput(), 0.6f, 0.001f);
		feed.Update(ShootState::Running, command, {.Angle = 89.4f}, 0.001f);
		zassert_equal(feed.GetStatus().State, keepRepeat ? FeedState::RepeatShoot : FeedState::Running);
	}
}

using Intent = breeze::models::FiringIntent;

ShooterConfig<2> MakeShooterConfig()
{
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER
	static constexpr ShootHeatLimitConfig heat{};
#endif
#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER
	static constexpr ShootSpeedAdaptConfig speed{.IdealSpeedMin = 24.0f, .IdealSpeedMax = 24.5f, .OverSpeedThreshold = 25.0f};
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
	}
	config.FeedConf = Config();
	config.FeedConf.SpeedPid.Kp = 1.0f;
	return config;
}

ZTEST(shooter_feed, test_relative_reset_consumes_stuck)
{
	auto config = Config();
	config.Position = RelativeFeedPosition{.Step = 90.0f, .Reset = {.ResetSpeed = -10.0f, .ResetTimeOut = 100}};
	Feed feed(config);
	auto tick = [&](bool stuck) {
		feed.Update(ShootState::Running, {}, {.Angle = 30.0f, .Stuck = stuck}, 0.001f);
	};
	tick(false);
	zassert_equal(feed.GetStatus().State, FeedState::Init);
	tick(true);
	tick(true);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	zassert_equal(feed.GetOutput(), 0.0f);
	tick(false);
	tick(true);
	zassert_equal(feed.GetStatus().State, FeedState::Stuck);
}

ZTEST(shooter_feed, test_reverse_timeout_consumes_stuck)
{
	for (const bool relative : {false, true})
	{
		auto config = Config();
		if (relative)
		{
			config.Position = RelativeFeedPosition{.Step = 90.0f, .Reset = {.ResetSpeed = -10.0f, .ResetTimeOut = 1}};
		}
		Feed feed(config);
		auto tick = [&](bool stuck, float dt = 0.001f) {
			feed.Update(ShootState::Running, {}, {.Angle = 40.0f, .Stuck = stuck}, dt);
		};
		feed.Update(ShootState::Running, {}, {}, 0.001f);
		feed.Update(ShootState::Running, {}, {}, 0.001f);
		feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.001f);
		tick(true);
		tick(true);
		tick(true, 0.11f);
		zassert_equal(feed.GetStatus().State, FeedState::Reload);
		// 退弹超时后角度发生变化, 重载尚未到位.
		feed.Update(ShootState::Running, {}, {.Angle = 35.0f, .Stuck = true}, 0.001f);
		zassert_equal(feed.GetStatus().State, FeedState::Reload);
		feed.Update(ShootState::Running, {}, {.Angle = 35.0f}, 0.001f);
		tick(true);
		zassert_equal(feed.GetStatus().State, FeedState::Running);
		zassert_equal(feed.GetOutput(), 0.0f);
	}
}

ZTEST(shooter_feed, test_absolute_alignment_timeout_holds_then_advances)
{
	auto config = MakeShooterConfig();
	config.FeedConf.PositionPid.InputDeadband = 5.0f;
	Shooter<2> shooter(config);
	ShooterInput<2> input{
	    .Command = Intent::Idle,
	    .FricTargetSpeeds = {100.0f, 100.0f},
	    .Feed = {.Angle = 3.31f},
	    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
	};
	shooter.Update(input, 0.001f);
	shooter.Update(input, 0.09f);
	zassert_equal(shooter.GetState(), ShootState::Init);
	shooter.Update(input, 0.011f);
	zassert_equal(shooter.GetState(), ShootState::Running);
	zassert_equal(shooter.GetFeedOutput(), 0.0f);
	input.Feed.Angle = 10.0f;
	shooter.Update(input, 0.001f);
	zassert_within(shooter.GetFeedOutput(), -6.69f, 0.001f);
	input.Command = Intent::Once;
	shooter.Update(input, 0.001f);
	zassert_within(shooter.GetFeedOutput(), 80.0f, 0.001f);
}

ZTEST(shooter_feed, test_repeat_waits_for_fric_ready_after_reverse)
{
	Shooter<2> shooter(MakeShooterConfig());
	ShooterInput<2> input{
	    .Command = Intent::Idle,
	    .FricTargetSpeeds = {100.0f, 100.0f},
	    .FeedTargetSpeed = 360.0f,
	    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
	};
	shooter.Update(input, 0.001f);
	input.Command = Intent::Continuosly;
	shooter.Update(input, 0.001f);
	input.FricFeedbacks[0].Stuck = true;
	input.Feed = {.Speed = 12.0f, .Angle = 30.0f};
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFeedStatus().State, FeedState::RepeatShoot);
	zassert_equal(shooter.GetFeedOutput(), -12.0f);
	input.FricFeedbacks[0] = {.Speed = 0.0f};
	input.Feed.Speed = 0.0f;
	for (int i = 0; i < 510; ++i)
	{
		shooter.Update(input, 0.001f);
		zassert_equal(shooter.GetFeedStatus().State, FeedState::RepeatShoot);
		zassert_equal(shooter.GetFeedOutput(), 0.0f);
	}
	input.FricFeedbacks[0].Speed = 100.0f;
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFeedOutput(), 360.0f);
	input.FricFeedbacks[0].Stuck = true;
	shooter.Update(input, 0.001f);
	input.Command = Intent::Idle;
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFeedOutput(), 60.0f);
}

ZTEST(shooter_feed, test_zero_speed_pauses_repeat_without_alignment)
{
	Shooter<2> shooter(MakeShooterConfig());
	ShooterInput<2> input{
	    .Command = Intent::Idle,
	    .FricTargetSpeeds = {100.0f, 100.0f},
	    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
	};
	shooter.Update(input, 0.001f);
	input.Command = Intent::Continuosly;
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFeedStatus().State, FeedState::Running);
	input.FeedTargetSpeed = 360.0f;
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFeedOutput(), 360.0f);
	input.FeedTargetSpeed = 0.0f;
	input.Feed = {.Speed = 12.0f, .Angle = 30.0f};
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFeedStatus().State, FeedState::RepeatShoot);
	zassert_equal(shooter.GetFeedOutput(), -12.0f);
	input.Command = Intent::Idle;
	input.Feed.Speed = 0.0f;
	shooter.Update(input, 0.001f);
	zassert_equal(shooter.GetFeedStatus().State, FeedState::Running);
	zassert_equal(shooter.GetFeedOutput(), 60.0f);
}

// 1 ms 控制周期, 一次按下持续多个周期. 用单位增益下的输出同时检查目标有没有多走一格.
ZTEST(shooter_feed, test_one_single_per_press)
{
	for (const bool relative : {false, true})
	{
		for (const bool reachesTarget : {false, true})
		{
			for (const int pressMs : {30, 80, 150, 300, 500})
			{
				auto config = MakeShooterConfig();
				config.FeedConf.Shoot.ShootTimeOut = 120;
				if (relative)
				{
					config.FeedConf.Position = RelativeFeedPosition{
					    .Step = 90.0f, .Reset = {.ResetSpeed = -10.0f, .ResetTimeOut = 1}
					};
				}
				Shooter<2> shooter(config);
				ShooterInput<2> input{
				    .FricTargetSpeeds = {100.0f, 100.0f},
				    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
				};
				int starts = 0;
				auto tick = [&](Intent command) {
					const auto previous = shooter.GetFeedStatus().State;
					input.Command = command;
					shooter.Update(input, 0.001f);
					if (previous == FeedState::Running && shooter.GetFeedStatus().State == FeedState::SingleShoot)
					{
						++starts;
					}
				};
				tick(Intent::Idle);
				tick(Intent::Idle);
				for (int ms = 0; ms < pressMs + 150; ++ms)
				{
					// 60 ms 后正常到位, 或停在容差外直到单发超时.
					input.Feed.Angle = (reachesTarget ? 90.0f : 85.0f) * std::min(ms, 60) / 60.0f;
					tick(ms < pressMs ? Intent::Once : Intent::Idle);
					zassert_equal(starts, 1, "press %d ms, tick %d", pressMs, ms);
					zassert_within(shooter.GetFeedOutput(), 90.0f - input.Feed.Angle, 0.001f);
				}
				zassert_equal(shooter.GetFeedStatus().State, FeedState::Running);
				tick(Intent::Once);
				zassert_equal(starts, 2);
				zassert_within(shooter.GetFeedOutput(), 180.0f - input.Feed.Angle, 0.001f);
			}
		}
	}
}

ZTEST(shooter_feed, test_busy_press_is_not_replayed_when_held)
{
	auto config = MakeShooterConfig();
	config.FeedConf.Shoot.ShootTimeOut = 120;
	Shooter<2> shooter(config);
	ShooterInput<2> input{
	    .FricTargetSpeeds = {100.0f, 100.0f},
	    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
	};
	for (int ms = 0; ms < 400; ++ms)
	{
		// 第一次按下 40 ms, 松开 30 ms, 第二次按下时第一发还未完成.
		input.Command = (ms >= 1 && ms <= 40) || ms >= 71 ? Intent::Once : Intent::Idle;
		shooter.Update(input, 0.001f);
		if (ms > 0)
		{
			zassert_equal(shooter.GetFeedOutput(), 90.0f);
		}
	}
	zassert_equal(shooter.GetFeedStatus().State, FeedState::Running);
}

ZTEST(shooter_feed, test_single_repeat_transitions_in_both_position_modes)
{
	constexpr float forward[]{0.0f, 70.0f, 210.0f, 300.0f};
	constexpr float reverse[]{0.0f, 290.0f, 150.0f, 60.0f};
	for (const bool relative : {false, true})
	{
		for (const bool reversed : {false, true})
		{
			auto config = MakeShooterConfig();
			auto& feed = config.FeedConf;
			feed.Direction = reversed ? MotorDirection::Reverse : MotorDirection::Forward;
			if (relative)
			{
				feed.Position = RelativeFeedPosition{.Step = 90.0f, .Reset = {.ResetSpeed = -10.0f, .ResetTimeOut = 1}};
			}
			else
			{
				feed.Position = AbsoluteFeedPosition{reversed ? reverse : forward};
			}
			Shooter<2> shooter(config);
			ShooterInput<2> input{
			    .FricTargetSpeeds = {100.0f, 100.0f},
			    .FeedTargetSpeed = 360.0f,
			    .FricFeedbacks = {{{.Speed = 100.0f}, {.Speed = 100.0f}}},
			};
			const float sign = reversed ? -1.0f : 1.0f;
			const float origin = relative ? 350.0f : 0.0f;
			const float first = relative ? 90.0f : 70.0f;
			const float second = relative ? 180.0f : 210.0f;
			auto update = [&](Intent command) {
				input.Command = command;
				shooter.Update(input, 0.001f);
				return sign * shooter.GetFeedOutput();
			};
			input.Feed.Angle = origin;
			update(Intent::Idle);
			update(Intent::Idle);
			zassert_equal(update(Intent::Once), first);
			zassert_equal(shooter.GetFeedStatus().State, FeedState::SingleShoot);
			zassert_equal(update(Intent::Idle), first);
			zassert_equal(update(Intent::Once), first);
			zassert_equal(update(Intent::Continuosly), first);
			zassert_equal(shooter.GetFeedStatus().State, FeedState::SingleShoot);
			input.Feed.Angle = std::fmod(origin + sign * (first - 0.5f) + 360.0f, 360.0f);
			zassert_equal(update(Intent::Continuosly), 0.5f);
			zassert_equal(shooter.GetFeedStatus().State, FeedState::Running);
			zassert_equal(update(Intent::Continuosly), 360.0f);
			zassert_equal(shooter.GetFeedStatus().State, FeedState::RepeatShoot);

			// 连发越过第一格后, 直接 Once 仅对齐第二格, Idle 后再点击推进第三格.
			const float third = relative ? 270.0f : 300.0f;
			const float travel = first + 20.0f;
			input.Feed.Angle = std::fmod(origin + sign * travel + 360.0f, 360.0f);
			zassert_equal(update(Intent::Once), second - travel);
			zassert_equal(update(Intent::Once), second - travel);
			zassert_equal(update(Intent::Idle), second - travel);
			zassert_equal(update(Intent::Once), third - travel);
		}
	}
}

ZTEST_SUITE(shooter_feed, nullptr, nullptr, nullptr, nullptr, nullptr);
} // namespace
