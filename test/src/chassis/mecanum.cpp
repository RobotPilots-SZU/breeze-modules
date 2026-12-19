#include <breeze/chassis/chassis_mecanum.hpp>
#include <zephyr/ztest.h>

#include <array>
#include <numbers>

namespace
{
using namespace breeze;

#pragma region motor

/**
 * @brief 模拟一台电机，通过标准 RAMEN 端口收指令、提供输出轴转速。
 * @note 测试只模拟速度跟随和卸力滑行，不实现电机模块内部的 PID。
 */
struct SimulatedMotor
{
	float SpeedRpm{};             // 当前输出轴反馈转速，单位 rpm。
	models::MotorControl Last{};  // 保留完整指令，区分在线停车和离线卸力。
	int FeedbackReads{};          // 反馈被拉取的次数。
	int Commands{};               // 收到控制指令的次数。

	/** @brief 只返回当前反馈，不把刚收到的目标当作实测转速。 */
	ramen::Pullable<models::MotorReport> Report = [this](models::MotorReport& report) {
		report = {};
		report.Speed.Value = SpeedRpm;
		++FeedbackReads;
	};

	/** @brief 保存本帧指令，等测试推进电机后再改变反馈。 */
	ramen::Pushable<models::MotorControl> Control = [this](const models::MotorControl& command) {
		Last = command;
		++Commands;
	};

	/** @brief 理想速度环在下一帧达到目标转速；零扭矩时忽略摩擦，保持原转速。 */
	void Advance()
	{
		if (const auto* speed = Last.Speed())
		{
			SpeedRpm = speed->Value;
		}
	}
};

#pragma endregion

#pragma region chassis

using chassis::mecanum::WheelPosition;
using enum WheelPosition;

// 测试底盘的轮子半径和旋转半径，单位 m。
constexpr chassis::Config CHASSIS_CONFIG{.WheelRadius = {0.076f}, .ChassisRadius = {0.4f}};

// 前进时左侧两轮顺时针、右侧两轮逆时针。
constexpr chassis::mecanum::WheelArray<chassis::MotorConfig> WHEEL_CONFIGS{[](WheelPosition position) {
	using enum chassis::PositiveDirection;
	return chassis::MotorConfig{.Direction = position == LeftFront || position == LeftBehind ? Clockwise
	                                                                                       : CounterClockwise};
}};

/** @brief 真实麦轮底盘调用流程，仅通过 RAMEN 端口与外部电机通信。 */
struct ChassisFlow
{
	chassis::mecanum::Module Chassis{CHASSIS_CONFIG, WHEEL_CONFIGS}; // 被测底盘。
	ramen::Pusher<models::ChassisCmd, models::Workstate> Target{};  // 更新目标和工作状态。
	ramen::Pusher<> Tick{};                                        // 触发一次底盘解算。
	models::ChassisCmd ReportedSpeed{};                             // 最新反馈车速，单位 m/s 和度/s。
	int SpeedReports{};                                            // 底盘发布车速的次数。

	/** @brief 接收底盘根据四轮反馈解算出的车速。 */
	ramen::Pushable<models::ChassisCmd> SpeedReceiver = [this](const models::ChassisCmd& speed) {
		ReportedSpeed = speed;
		++SpeedReports;
	};

	/** @brief 连接目标、周期触发和车速反馈端口。 */
	ChassisFlow()
	{
		Target >> Chassis.TargetPort;
		Tick >> Chassis.TickPort;
		Chassis.CurrentSpeedPort >> SpeedReceiver;
	}

	/** @brief 按轮位连接电机的反馈输出和控制输入。 */
	void Connect(
	    WheelPosition position,
	    ramen::Pullable<models::MotorReport>& report,
	    ramen::Pushable<models::MotorControl>& control
	)
	{
		Chassis.WheelReportPorts[position] >> report;
		Chassis.WheelControlPorts[position] >> control;
	}
};

#pragma endregion

#pragma region test

constexpr float RPM_TOLERANCE = 0.001f;   // 目标转速容差，单位 rpm。
constexpr float SPEED_TOLERANCE = 0.0001f; // 平移反馈容差，单位 m/s。
constexpr float TURN_TOLERANCE = 0.001f;   // 旋转反馈容差，单位度/s。

// 轮子每秒一圈（60 rpm）对应的线速度为一个轮周长每秒，单位 m/s。
constexpr float SPEED = 2.0f * std::numbers::pi_v<float> * CHASSIS_CONFIG.WheelRadius.Value;
// 四轮同为 +60 rpm 时，底盘每秒逆时针旋转轮半径与旋转半径之比所对应的圈数，单位度/s。
constexpr float TURN = 360.0f * CHASSIS_CONFIG.WheelRadius.Value / CHASSIS_CONFIG.ChassisRadius.Value;

/** @brief 生成标准底盘命令，依次为向右、向前的速度（m/s）和逆时针角速度（度/s）。 */
models::ChassisCmd Command(float right, float forward, float turn)
{
	return {.Speed = {.X = {right}, .Y = {forward}}, .Cycle = {turn}};
}

/** @brief 组装四个模拟电机与真实底盘，所有控制和反馈均经过 RAMEN。 */
struct Simulation
{
	std::array<SimulatedMotor, 4> Motors{}; // 驱动接口顺序与 WheelRpm 一致。
	ChassisFlow Flow{};                     // 本用例独立的底盘和端口。
	int Frames{};                           // 已触发的 Tick 数量。

	/** @brief 显式指定端口对应的物理轮位，期望值不依赖生产代码的枚举遍历顺序。 */
	Simulation()
	{
		Flow.Connect(LeftFront, Motors[0].Report, Motors[0].Control);
		Flow.Connect(LeftBehind, Motors[1].Report, Motors[1].Control);
		Flow.Connect(RightFront, Motors[2].Report, Motors[2].Control);
		Flow.Connect(RightBehind, Motors[3].Report, Motors[3].Control);
	}

	/** @brief 每帧应读取各轮反馈一次、发送各轮指令一次并发布一次车速。 */
	void CheckPorts() const
	{
		zassert_equal(Flow.SpeedReports, Frames, "Unexpected speed report count");
		for (const auto& motor : Motors)
		{
			zassert_equal(motor.FeedbackReads, Frames, "Unexpected motor feedback count");
			zassert_equal(motor.Commands, Frames, "Unexpected motor command count");
		}
	}

	/** @brief 触发一次真实解算，核对端口调用次数。 */
	void Tick()
	{
		Flow.Tick();
		++Frames;
		CheckPorts();
	}

	/** @brief 让四轮响应上一帧指令，然后只推送 Tick，复用已缓存的目标。 */
	void Step()
	{
		for (auto& motor : Motors)
		{
			motor.Advance();
		}
		Tick();
	}

	/** @brief 在线时逐轮检查指令类型和带符号的目标 rpm，包括目标为零的轮子。 */
	// 轮序固定为左前、左后、右前、右后，数值采用驱动接口方向。
	void CheckRpm(const std::array<float, 4>& expected) const
	{
		for (std::size_t i = 0; i < Motors.size(); ++i)
		{
			const auto* speed = Motors[i].Last.Speed(); // 非转速指令会返回空指针。
			zassert_not_null(speed, "Wheel %u expected rpm", static_cast<unsigned>(i));
			zassert_within(speed->Value, expected[i], RPM_TOLERANCE, "Wrong rpm at wheel %u", static_cast<unsigned>(i));
		}
	}

	/** @brief 离线必须发送零扭矩，不能用主动制动的零转速指令代替。 */
	void CheckReleased() const
	{
		for (const auto& motor : Motors)
		{
			const auto* torque = motor.Last.Torque(); // 非扭矩指令会返回空指针。
			zassert_not_null(torque, "Expected torque command when offline");
			zassert_equal(torque->Value, 0.0f, "Expected zero torque");
		}
	}

	/** @brief 将底盘发布的当前车速与本帧实际反馈对应的期望值比较。 */
	void CheckSpeed(const models::ChassisCmd& expected) const
	{
		const auto& actual = Flow.ReportedSpeed; // 当前帧的底盘反馈，单位 m/s 和度/s。
		zassert_within(actual.Speed.X.Value, expected.Speed.X.Value, SPEED_TOLERANCE, "Wrong X speed");
		zassert_within(actual.Speed.Y.Value, expected.Speed.Y.Value, SPEED_TOLERANCE, "Wrong Y speed");
		zassert_within(actual.Cycle.Value, expected.Cycle.Value, TURN_TOLERANCE, "Wrong turn rate");
	}
};

/** @brief 首帧从静止下发目标，下一帧反馈到位后仍须下发相同的绝对转速。 */
void CheckDirection(const models::ChassisCmd& target, const std::array<float, 4>& expected)
{
	Simulation simulation; // 每个方向都从四轮静止开始。
	simulation.Flow.Target(target, models::Workstate::Online);
	simulation.Tick();
	simulation.CheckSpeed({});
	simulation.CheckRpm(expected);
	simulation.Step();
	simulation.CheckSpeed(target);
	simulation.CheckRpm(expected);
}
} // namespace

/** @brief 前进，左侧负转速，右侧正转速。 */
ZTEST(mecanum, test_forward) { CheckDirection(Command(0, SPEED, 0), {-60, -60, 60, 60}); }

/** @brief 后退，四轮转向与前进相反。 */
ZTEST(mecanum, test_backward) { CheckDirection(Command(0, -SPEED, 0), {60, 60, -60, -60}); }

/** @brief 右移，前轮正转、后轮反转。 */
ZTEST(mecanum, test_right) { CheckDirection(Command(SPEED, 0, 0), {60, -60, 60, -60}); }

/** @brief 左移，前轮反转、后轮正转。 */
ZTEST(mecanum, test_left) { CheckDirection(Command(-SPEED, 0, 0), {-60, 60, -60, 60}); }

/** @brief 逆时针自转，四轮均为正转速。 */
ZTEST(mecanum, test_counterclockwise) { CheckDirection(Command(0, 0, TURN), {60, 60, 60, 60}); }

/** @brief 顺时针自转，四轮均为负转速。 */
ZTEST(mecanum, test_clockwise) { CheckDirection(Command(0, 0, -TURN), {-60, -60, -60, -60}); }

/** @brief 右前斜移，左前和右后收到零转速。 */
ZTEST(mecanum, test_forward_right) { CheckDirection(Command(SPEED, SPEED, 0), {0, -120, 120, 0}); }

/** @brief 左前斜移，左后和右前收到零转速。 */
ZTEST(mecanum, test_forward_left) { CheckDirection(Command(-SPEED, SPEED, 0), {-120, 0, 0, 120}); }

/** @brief 横移、前进和旋转分别贡献 60、120、30 rpm，四轮数值互异，可识别端口错接。 */
ZTEST(mecanum, test_mixed) { CheckDirection(Command(SPEED, 2 * SPEED, TURN / 2), {-30, -150, 210, 90}); }

/** @brief 运动中反向，反馈仍在前进时就应发送完整的后退目标。 */
ZTEST(mecanum, test_reverse_while_moving)
{
	Simulation simulation; // 两个阶段共用同一组电机。
	const auto forward = Command(0, SPEED, 0);   // 前进目标。
	const auto backward = Command(0, -SPEED, 0); // 后退目标。
	simulation.Flow.Target(forward, models::Workstate::Online);
	simulation.Tick();
	simulation.Step();
	simulation.Flow.Target(backward, models::Workstate::Online);
	simulation.Tick();
	simulation.CheckSpeed(forward);
	simulation.CheckRpm({60, 60, -60, -60});
	simulation.Step();
	simulation.CheckSpeed(backward);
}

/** @brief 在线停车仍下发零转速；单轮反馈只影响实测车速，不改变指令。 */
ZTEST(mecanum, test_independent_motor_feedback)
{
	Simulation simulation; // 只让左前轮以 +60 rpm 转动。
	simulation.Motors[0].SpeedRpm = 60.0f;
	simulation.Flow.Target({}, models::Workstate::Online);
	simulation.Tick();
	simulation.CheckRpm({0, 0, 0, 0});
	simulation.CheckSpeed(Command(SPEED / 4, -SPEED / 4, TURN / 4));
}

/** @brief 推送目标只更新缓存，修改原对象不影响后续 Tick。 */
ZTEST(mecanum, test_target_is_cached_until_tick)
{
	Simulation simulation; // 首次 Tick 前所有端口计数都应为零。
	auto target = Command(0, SPEED, 0); // 推送后修改原对象，验证缓存是独立副本。
	simulation.Flow.Target(target, models::Workstate::Online);
	target.Speed.Y.Value = -SPEED;
	simulation.CheckPorts();
	simulation.Tick();
	simulation.CheckRpm({-60, -60, 60, 60});
	simulation.Tick();
	simulation.CheckRpm({-60, -60, 60, 60});
}

/** @brief 在同一周期内多次更新目标和工作状态，下一帧使用最后一组。 */
ZTEST(mecanum, test_latest_target_wins)
{
	Simulation simulation; // 两次推送之间没有 Tick。
	simulation.Flow.Target(Command(0, SPEED, 0), models::Workstate::Offline);
	simulation.Flow.Target(Command(SPEED, 0, 0), models::Workstate::Online);
	simulation.CheckPorts();
	simulation.Tick();
	simulation.CheckRpm({60, -60, 60, -60});
}

/** @brief 上电默认卸力，主动离线仍发布滑行车速，恢复在线首帧立即发送目标转速。 */
ZTEST(mecanum, test_offline_and_resume)
{
	Simulation simulation; // 全程使用同一套电机，离线时保留已有转速。
	const auto forward = Command(0, SPEED, 0); // 先让四轮达到前进目标。
	const auto right = Command(SPEED, 0, 0);   // 离线期间更新为右移目标。
	simulation.Tick();
	simulation.CheckReleased();
	simulation.Flow.Target(forward, models::Workstate::Online);
	simulation.Tick();
	simulation.Step();
	simulation.Flow.Target(right, models::Workstate::Offline);
	simulation.Tick();
	simulation.CheckReleased();
	simulation.Step();
	simulation.CheckReleased();
	simulation.CheckSpeed(forward);
	simulation.Flow.Target(right, models::Workstate::Online);
	simulation.Tick();
	simulation.CheckRpm({60, -60, 60, -60});
	simulation.Step();
	simulation.CheckSpeed(right);
}

// 注册麦轮底盘测试，每个用例独立构造模拟环境。
ZTEST_SUITE(mecanum, nullptr, nullptr, nullptr, nullptr, nullptr);

#pragma endregion
