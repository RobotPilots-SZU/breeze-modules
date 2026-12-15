#include "breeze/chassis/chassis_omni.hpp"
#include "internal_config.hpp"
#include <algorithm>
#include <cmath>
#include <new>
#include <numbers>
#include <zephyr/kernel.h>

namespace breeze::chassis::omni
{

#pragma region config

// 秒与分钟换算
constexpr float SECONDS_PER_MINUTE = 60.0f;
// 度与弧度换算
constexpr float RADIANS_PER_DEGREE = std::numbers::pi_v<float> / 180.0f;

#pragma endregion

#pragma region control

struct Module::Impl
{
	Module& ChassisModule;        // 外层底盘模块的引用，用于拉取反馈和推送控制输出
	Config ChassisConfig;         // 底盘配置
	MotorConfig MotorsConfig;     // 底盘电机配置
	std::int64_t LastPidTime{-1}; // 上一次 pid 调用时间，-1 表示尚未建立计时基准（ms）
	models::ChassisCmd Target{};  // 底盘目标值缓存
	// TODO 除了加锁或许还有别的办法，但加锁是可用的
	k_mutex TargetMutex{};                                   // 保护目标值缓存读写
	models::Workstate WorkState{models::Workstate::Offline}; // 工作状态缓存

	struct Pid // 底盘电机pid控制器
	{
		robotpilots::algorithm::Pid<float> LeftFront;
		robotpilots::algorithm::Pid<float> LeftBehind;
		robotpilots::algorithm::Pid<float> RightFront;
		robotpilots::algorithm::Pid<float> RightBehind;

		void Reset()
		{
			LeftFront.Reset();
			LeftBehind.Reset();
			RightFront.Reset();
			RightBehind.Reset();
		}
	} PidControllers;

	struct WheelSpeed // 底盘轮子速度（以推动底盘前进为正）
	{
		models::Meter<float> LeftFront;
		models::Meter<float> LeftBehind;
		models::Meter<float> RightFront;
		models::Meter<float> RightBehind;
	};
	struct MotorRpmError // 底盘电机转速误差（rpm）
	{
		models::Rpm<float> LeftFront;
		models::Rpm<float> LeftBehind;
		models::Rpm<float> RightFront;
		models::Rpm<float> RightBehind;
	};

	struct MotorReport // 底盘电机反馈
	{
		models::MotorReport LeftFront;   // 左前
		models::MotorReport LeftBehind;  // 左后
		models::MotorReport RightFront;  // 右前
		models::MotorReport RightBehind; // 右后
	};
	struct MotorOutput // 底盘电机输出（N*m）
	{
		models::NewtonMeter<float> LeftFront;   // 左前
		models::NewtonMeter<float> LeftBehind;  // 左后
		models::NewtonMeter<float> RightFront;  // 右前
		models::NewtonMeter<float> RightBehind; // 右后
	};

	Impl(Module& module, const Config& chassisConfig, const MotorConfig& motorConfig);
	void SetTarget(const models::ChassisCmd& target, models::Workstate workState);
	void Update();
	void Reset();

	MotorOutput PidUpdate(const MotorRpmError& error); // 底盘pid解算

	WheelSpeed OmniSolve(const breeze::models::ChassisCmd& target) const; // 全向轮解算

	models::ChassisCmd CurrentSpeedSolve(const MotorReport& report) const; // 底盘当前速度解算

	void OutputUpdate(const models::ChassisCmd& target, const models::Workstate& workState); // 底盘电机输出更新
};

Module::Impl::Impl(Module& module, const Config& chassisConfig, const MotorConfig& motorConfig)
    : ChassisModule(module),
      ChassisConfig(chassisConfig),
      MotorsConfig(motorConfig),
      PidControllers{
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.LeftFront.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.LeftBehind.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.RightFront.SpeedPid)},
          robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig.RightBehind.SpeedPid)},
      }
{
	k_mutex_init(&TargetMutex);
}

void Module::Impl::SetTarget(const models::ChassisCmd& target, models::Workstate workState)
{
	k_mutex_lock(&TargetMutex, K_FOREVER);
	Target = target;
	WorkState = workState;
	k_mutex_unlock(&TargetMutex);
}

void Module::Impl::Update()
{
	k_mutex_lock(&TargetMutex, K_FOREVER);
	const auto target = Target;
	const auto workState = WorkState;
	k_mutex_unlock(&TargetMutex);
	OutputUpdate(target, workState);
}

/**
 * @brief 初始化底盘配置，PID控制器，控制输入
 *
 * @param chassisConfig 底盘基本信息
 * @param motorConfig 底盘电机配置
 */
// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
Module::Module(const Config& chassisConfig, const MotorConfig& motorConfig)
    : Target([this](const auto& target, const auto& workState) { _impl.SetTarget(target, workState); }),
      InTick([this]() { _impl.Update(); }),
      _impl(*new (_storage) Impl{*this, chassisConfig, motorConfig})
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(std::max_align_t));
}

Module::~Module() { _impl.~Impl(); }

void Module::Reset() { _impl.Reset(); }

/**
 * @brief 重置底盘Pid
 *
 */
void Module::Impl::Reset()
{
	PidControllers.Reset();
	LastPidTime = -1;
}

/**
 * @brief 底盘pid解算
 *
 * @param error 底盘电机转速误差（rpm）
 * @return Module::Impl::MotorOutput 四个电机的输出扭矩（N*m）
 */
Module::Impl::MotorOutput Module::Impl::PidUpdate(const MotorRpmError& error)
{
	// 首帧及 Reset 后首帧建立时间基准并输出零扭矩
	if (LastPidTime < 0)
	{
		LastPidTime = k_uptime_get();
		return {};
	}

	// 距离上次调用间隔的时间
	const std::int64_t deltaTime = k_uptime_delta(&LastPidTime);

	// 避免传入 dt == 0。
	if (deltaTime <= 0)
	{
		return {};
	}

	// 换算为秒
	const float dt = static_cast<float>(deltaTime) / 1000.0f;

	const auto update =
	    [dt](robotpilots::algorithm::Pid<float>& pid, const PidConfig& config, models::Rpm<float> errorRpm) {
		    float speedError = errorRpm.Value;
		    // 死区内误差置零，继续更新 PID，保留积分和历史状态。
		    if (config.InputDeadband > 0.0f && std::abs(speedError) <= config.InputDeadband)
		    {
			    speedError = 0.0f;
		    }
		    const float torque = pid.Update(speedError, dt);
		    return config.MaxOutput > 0.0f ? std::clamp(torque, -config.MaxOutput, config.MaxOutput) : torque;
	    };

	return {
	    .LeftFront = {update(PidControllers.LeftFront, MotorsConfig.LeftFront.SpeedPid, error.LeftFront)},
	    .LeftBehind = {update(PidControllers.LeftBehind, MotorsConfig.LeftBehind.SpeedPid, error.LeftBehind)},
	    .RightFront = {update(PidControllers.RightFront, MotorsConfig.RightFront.SpeedPid, error.RightFront)},
	    .RightBehind = {update(PidControllers.RightBehind, MotorsConfig.RightBehind.SpeedPid, error.RightBehind)},
	};
}

/**
 * @brief 底盘当前速度解算
 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
 *
 * @param report 电机反馈
 * @return models::ChassisCmd
 */
models::ChassisCmd Module::Impl::CurrentSpeedSolve(const MotorReport& report) const
{
	// Rpm 转换为 米/秒 的系数
	const float meterPerRpm = 2.0f * std::numbers::pi_v<float> * ChassisConfig.WheelRadius.Value / SECONDS_PER_MINUTE;

	// 计算轮缘线速度
	const auto linearSpeed = [meterPerRpm](const breeze::models::MotorReport& feedback, const WheelConfig& config) {
		// 反馈已是输出轴 rpm，转换为轮缘线速度并统一到前进方向，无需再换算减速比。
		return models::Meter<float>{feedback.Speed.Value * meterPerRpm * DirectionScale(config.Direction)};
	};

	// 计算底盘各个轮子的轮缘线速度
	const WheelSpeed wheel{
	    .LeftFront = linearSpeed(report.LeftFront, MotorsConfig.LeftFront),
	    .LeftBehind = linearSpeed(report.LeftBehind, MotorsConfig.LeftBehind),
	    .RightFront = linearSpeed(report.RightFront, MotorsConfig.RightFront),
	    .RightBehind = linearSpeed(report.RightBehind, MotorsConfig.RightBehind),
	};

	// 逆解算
	constexpr float SQRT2 = std::numbers::sqrt2_v<float>;

	return {
	    .Speed =
	        {
	            .X =
	                {SQRT2 *
					 (wheel.LeftFront.Value - wheel.RightFront.Value - wheel.LeftBehind.Value +
					  wheel.RightBehind.Value) /
					 4.0f},
	            .Y =
	                {SQRT2 *
					 (wheel.LeftFront.Value + wheel.RightFront.Value + wheel.LeftBehind.Value +
					  wheel.RightBehind.Value) /
					 4.0f},
	        },
	    .Cycle = {
	        (-wheel.LeftFront.Value + wheel.RightFront.Value - wheel.LeftBehind.Value + wheel.RightBehind.Value) /
	        (4.0f * ChassisConfig.ChassisRadius.Value * RADIANS_PER_DEGREE)
	    },
	};
}

/**
 * @brief 全向轮解算
 * @note 单位：米/秒
 */
Module::Impl::WheelSpeed Module::Impl::OmniSolve(const breeze::models::ChassisCmd& target) const
{
	const float vx = target.Speed.X.Value;
	const float vy = target.Speed.Y.Value;
	const float cycle = target.Cycle.Value * RADIANS_PER_DEGREE * ChassisConfig.ChassisRadius.Value;

	constexpr float SQRT2 = std::numbers::sqrt2_v<float>;

	return {
	    .LeftFront = {(vx + vy) / SQRT2 - cycle},
	    .LeftBehind = {(-vx + vy) / SQRT2 - cycle},
	    .RightFront = {(-vx + vy) / SQRT2 + cycle},
	    .RightBehind = {(vx + vy) / SQRT2 + cycle},
	};
}

/**
 * @brief 底盘电机输出更新
 *
 * @param target 底盘目标速度
 * @param workState 底盘应有的工作状态
 */
void Module::Impl::OutputUpdate(const breeze::models::ChassisCmd& target, const models::Workstate& workState)
{
	// 拉取底盘电机反馈
	MotorReport report{};
	ChassisModule.LeftFrontReport(report.LeftFront);
	ChassisModule.LeftBehindReport(report.LeftBehind);
	ChassisModule.RightFrontReport(report.RightFront);
	ChassisModule.RightBehindReport(report.RightBehind);

	// 全向轮解算
	const WheelSpeed wheelTarget = OmniSolve(target);

	// 将四轮目标线速度换算为 rpm
	const float rpmPerMeter = SECONDS_PER_MINUTE / (2.0f * std::numbers::pi_v<float> * ChassisConfig.WheelRadius.Value);

	const auto speedError = [rpmPerMeter](
	                            models::Meter<float> targetSpeed, const breeze::models::MotorReport& feedback,
	                            const WheelConfig& config
	                        ) {
		// 目标统一到驱动接口方向后，与对应轮子的输出轴反馈直接相减
		const float targetRpm = targetSpeed.Value * rpmPerMeter * DirectionScale(config.Direction);
		return models::Rpm<float>{targetRpm - feedback.Speed.Value};
	};

	// 计算电机转速误差
	const MotorRpmError error{
	    .LeftFront = speedError(wheelTarget.LeftFront, report.LeftFront, MotorsConfig.LeftFront),
	    .LeftBehind = speedError(wheelTarget.LeftBehind, report.LeftBehind, MotorsConfig.LeftBehind),
	    .RightFront = speedError(wheelTarget.RightFront, report.RightFront, MotorsConfig.RightFront),
	    .RightBehind = speedError(wheelTarget.RightBehind, report.RightBehind, MotorsConfig.RightBehind),
	};

	MotorOutput output{}; // 初始化为0
	if (workState == models::Workstate::Offline)
	{
		Reset();
	}
	else if (workState == models::Workstate::Online)
	{
		// 底盘Pid解算
		output = PidUpdate(error);
	}

	// 底盘当前速度解算
	const breeze::models::ChassisCmd speed = CurrentSpeedSolve(report);

	// 推送底盘当前速度
	ChassisModule.CurrentSpeed(speed);

	// 推送电机输出扭矩
	ChassisModule.LeftFrontTorque(models::MotorControl{output.LeftFront});
	ChassisModule.LeftBehindTorque(models::MotorControl{output.LeftBehind});
	ChassisModule.RightFrontTorque(models::MotorControl{output.RightFront});
	ChassisModule.RightBehindTorque(models::MotorControl{output.RightBehind});
}

#pragma endregion

} // namespace breeze::chassis::omni
