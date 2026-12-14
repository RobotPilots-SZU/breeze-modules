// NOLINTBEGIN(readability-magic-numbers)

#include <zephyr/ztest.h>

#include <breeze/models/device.hpp>
#include <breeze/models/unit.hpp>
#include <type_traits>

ZTEST(motors, angle_types_are_distinct)
{
	const breeze::models::Degree<float> single{90.0F};
	const breeze::models::MultiTurnDegree<float> multi{450.0F};
	zassert_equal(single.Value, 90.0F, "single-turn value changed");
	zassert_equal(multi.Value, 450.0F, "multi-turn value changed");
	zassert_false((std::is_same_v<decltype(single), decltype(multi)>), "angle types must differ");
}

ZTEST(motors, control_variant_selects_multi_turn_angle)
{
	breeze::models::MotorControl control = breeze::models::MultiTurnDegree<float>{720.0F};
	zassert_not_null(control.Angle(), "multi-turn angle was not selected");
	zassert_equal(control.Angle()->Value, 720.0F, "multi-turn target mismatch");
	zassert_is_null(control.Torque(), "torque alternative unexpectedly selected");
}

ZTEST_SUITE(motors, NULL, NULL, NULL, NULL, NULL);

// NOLINTEND(readability-magic-numbers)
