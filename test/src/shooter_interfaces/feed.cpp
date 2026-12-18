#include "feed.hpp"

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

ZTEST(shooter_feed, test_stuck_during_running_hold_after_single_timeout)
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
	hold(90.0f, false);
	zassert_equal(feed.GetStatus().State, FeedState::Reload);

	// 默认只重试一次, 同一次持续堵转不重复清堵.
	hold(90.0f, true);
	hold(90.0f, true);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	hold(90.0f, false);
	hold(90.0f, true);
	zassert_equal(feed.GetStatus().State, FeedState::Stuck);
	zassert_equal(feed.GetOutput(), 0.0f);
}

ZTEST(shooter_feed, test_repeated_edges_before_feedback_and_after_timeout)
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
		zassert_equal(feed.GetOutput(), i * 90.0f);
	}
	update(FeedCommand::Hold, 0.0f, 0.006f);
	zassert_equal(feed.GetOutput(), 360.0f);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	update(FeedCommand::Single, 0.0f);
	zassert_equal(feed.GetOutput(), 450.0f);
	update(FeedCommand::Hold, 120.0f);
	update(FeedCommand::Hold, 240.0f);
	update(FeedCommand::Hold, 0.0f);
	zassert_equal(feed.GetOutput(), 90.0f);
}

ZTEST(shooter_feed, test_timeout_preserves_position_integral)
{
	auto config = Config();
	config.PositionPid.Kp = 0.0f;
	config.PositionPid.Ki = 1.0f;
	Feed feed(config);
	feed.Update(ShootState::Running, {}, {}, 0.005f);
	feed.Update(ShootState::Running, {.Command = FeedCommand::Single}, {}, 0.005f);
	feed.Update(ShootState::Running, {}, {}, 0.006f);
	feed.Update(ShootState::Running, {}, {}, 0.006f);
	zassert_equal(feed.GetStatus().State, FeedState::Running);
	zassert_within(feed.GetOutput(), 90.0f * 0.017f, 0.001f);
}

ZTEST_SUITE(shooter_feed, nullptr, nullptr, nullptr, nullptr, nullptr);
} // namespace
