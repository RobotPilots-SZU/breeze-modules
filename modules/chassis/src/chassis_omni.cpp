#include "breeze/chassis/chassis_omni.hpp"
#include "breeze/models/unit.hpp"
#include "breeze/models/utils.hpp"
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

/**
 * @brief Module类 的 private成员
 *
 */
struct Module::Impl
{
	// 底盘电机pid控制器
	using PidControl = models::IndexedEnumArray<MotorPosition, robotpilots::algorithm::Pid<float>, MOTOR_POSITIONS>;

	// 底盘轮子速度（以推动底盘前进为正）
	using WheelSpeeds = models::IndexedEnumArray<MotorPosition, models::Meter<float>, MOTOR_POSITIONS>;

	// 底盘电机转速误差（rpm）
	using MotorRpmErrors = models::IndexedEnumArray<MotorPosition, models::Rpm<float>, MOTOR_POSITIONS>;

	// 底盘电机反馈
	using MotorReports = models::IndexedEnumArray<MotorPosition, models::MotorReport, MOTOR_POSITIONS>;

	// 底盘电机输出（N*m）
	using MotorOutputs = models::IndexedEnumArray<MotorPosition, models::NewtonMeter<float>, MOTOR_POSITIONS>;

	Module& ChassisModule;        // 外层底盘模块的引用，用于拉取反馈和推送控制输出
	Config ChassisConfig;         // 底盘配置
	MotorConfig MotorConfigs;     // 底盘电机配置
	PidControl PidControllers;    // Pid控制器
	std::int64_t LastPidTime{-1}; // 上一次 pid 调用时间，-1 表示尚未建立计时基准（ms）
	models::ChassisCmd Target{};  // 底盘目标值缓存

	// TODO 除了加锁或许还有别的办法，但加锁是可用的
	k_mutex TargetMutex{};                                   // 保护目标值缓存读写
	models::Workstate WorkState{models::Workstate::Offline}; // 工作状态缓存

	// 构造函数
	Impl(Module& module, const Config& chassisConfig, const MotorConfig& motorConfig);

	// 底盘pid解算
	MotorOutputs PidUpdate(const MotorRpmErrors& error);

	// 全向轮解算
	WheelSpeeds OmniSolve(const breeze::models::ChassisCmd& target) const;

	// 底盘当前速度解算
	models::ChassisCmd CurrentSpeedSolve(const MotorReports& report) const;

	// 底盘电机输出更新
	void OutputUpdate(const models::ChassisCmd& target, const models::Workstate& workState);
};

/**
 * @brief 构造 Module类 的 private成员
 *
 * @param module Module类
 * @param chassisConfig 底盘基本信息
 * @param motorConfig 底盘电机配置
 */
Module::Impl::Impl(Module& module, const Config& chassisConfig, const MotorConfig& motorConfig)
    : ChassisModule(module),
      ChassisConfig(chassisConfig),
      MotorConfigs(motorConfig),
      PidControllers{[&motorConfig](MotorPosition position) {
	      return robotpilots::algorithm::Pid<float>{MotorPidConfig(motorConfig[position].SpeedPid)};
      }}
{
	k_mutex_init(&TargetMutex);
}

/**
 * @brief 初始化底盘配置，PID控制器，控制输入
 *
 * @param chassisConfig 底盘基本信息
 * @param motorConfig 底盘电机配置
 */
// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
Module::Module(const Config& chassisConfig, const MotorConfig& motorConfig)
    : TargetPort([this](const auto& target, const auto& workState) {
	      k_mutex_lock(&_impl.TargetMutex, K_FOREVER);
	      _impl.Target = target;
	      _impl.WorkState = workState;
	      k_mutex_unlock(&_impl.TargetMutex);
      }),
      InTickPort([this]() {
	      k_mutex_lock(&_impl.TargetMutex, K_FOREVER);
	      const auto target = _impl.Target;
	      const auto workState = _impl.WorkState;
	      k_mutex_unlock(&_impl.TargetMutex);
	      _impl.OutputUpdate(target, workState);
      }),
      _impl(*new (_storage) Impl{*this, chassisConfig, motorConfig})
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(std::max_align_t));
}

/**
 * @brief 析构函数
 *
 */
Module::~Module() { _impl.~Impl(); }

/**
 * @brief 重置底盘Pid
 *
 */
void Module::Reset()
{
	for (const auto position : MOTOR_POSITIONS)
	{
		_impl.PidControllers[position].Reset();
	}
	_impl.LastPidTime = -1;
}

/**
 * @brief 底盘pid解算
 *
 * @param error 底盘电机转速误差（rpm）
 * @return Module::Impl::MotorOutput 四个电机的输出扭矩（N*m）
 */
Module::Impl::MotorOutputs Module::Impl::PidUpdate(const MotorRpmErrors& error)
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

	MotorOutputs output{};
	for (const auto position : MOTOR_POSITIONS)
	{
		output[position] = {update(PidControllers[position], MotorConfigs[position].SpeedPid, error[position])};
	}
	return output;
}

/**
 * @brief 底盘当前速度解算
 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
 *
 * @param report 电机反馈
 * @return models::ChassisCmd
 */
models::ChassisCmd Module::Impl::CurrentSpeedSolve(const MotorReports& report) const
{
	// Rpm 转换为 米/秒 的系数
	const float meterPerRpm = 2.0f * std::numbers::pi_v<float> * ChassisConfig.WheelRadius.Value / SECONDS_PER_MINUTE;

	// 计算轮缘线速度
	const auto linearSpeed = [meterPerRpm](const models::MotorReport& report, const WheelConfig& config) {
		// 反馈已是输出轴 rpm，转换为轮缘线速度并统一到前进方向，无需再换算减速比。
		return models::Meter<float>{report.Speed.Value * meterPerRpm * DirectionScale(config.Direction)};
	};

	// 计算底盘各个轮子的轮缘线速度
	WheelSpeeds wheel{};
	for (const auto position : MOTOR_POSITIONS)
	{
		wheel[position] = linearSpeed(report[position], MotorConfigs[position]);
	}

	// 逆解算
	using enum MotorPosition;
	constexpr float SQRT2 = std::numbers::sqrt2_v<float>;
	return {
	    .Speed =
	        {
	            .X =
	                {SQRT2 *
	                 (wheel[LeftFront].Value - wheel[RightFront].Value - wheel[LeftBehind].Value +
	                  wheel[RightBehind].Value) /
	                 4.0f},
	            .Y =
	                {SQRT2 *
	                 (wheel[LeftFront].Value + wheel[RightFront].Value + wheel[LeftBehind].Value +
	                  wheel[RightBehind].Value) /
	                 4.0f},
	        },
	    .Cycle = {
	        (-wheel[LeftFront].Value + wheel[RightFront].Value - wheel[LeftBehind].Value + wheel[RightBehind].Value) /
	        (4.0f * ChassisConfig.ChassisRadius.Value * RADIANS_PER_DEGREE)
	    },
	};
}

/**
 * @brief 全向轮解算
 * @note 单位：米/秒
 */
Module::Impl::WheelSpeeds Module::Impl::OmniSolve(const breeze::models::ChassisCmd& target) const
{
	const float vx = target.Speed.X.Value;
	const float vy = target.Speed.Y.Value;
	const float cycle = target.Cycle.Value * RADIANS_PER_DEGREE * ChassisConfig.ChassisRadius.Value;
	constexpr float SQRT2 = std::numbers::sqrt2_v<float>;
	using enum MotorPosition;
	WheelSpeeds wheel{};
	wheel[LeftFront] = {(vx + vy) / SQRT2 - cycle};
	wheel[LeftBehind] = {(-vx + vy) / SQRT2 - cycle};
	wheel[RightFront] = {(-vx + vy) / SQRT2 + cycle};
	wheel[RightBehind] = {(vx + vy) / SQRT2 + cycle};
	return wheel;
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
	MotorReports report{};
	for (const auto position : MOTOR_POSITIONS)
	{
		ChassisModule.ReportPorts[position](report[position]);
	}

	// 全向轮解算
	const WheelSpeeds wheelTarget = OmniSolve(target);

	// 将四轮目标线速度换算为 rpm
	const float rpmPerMeter = SECONDS_PER_MINUTE / (2.0f * std::numbers::pi_v<float> * ChassisConfig.WheelRadius.Value);

	const auto speedError = [rpmPerMeter](
	                            models::Meter<float> targetSpeed, const breeze::models::MotorReport& report,
	                            const WheelConfig& config
	                        ) {
		// 目标统一到驱动接口方向后，与对应轮子的输出轴反馈直接相减
		const float targetRpm = targetSpeed.Value * rpmPerMeter * DirectionScale(config.Direction);
		return models::Rpm<float>{targetRpm - report.Speed.Value};
	};

	// 计算电机转速误差
	MotorRpmErrors error{};
	for (const auto position : MOTOR_POSITIONS)
	{
		error[position] = speedError(wheelTarget[position], report[position], MotorConfigs[position]);
	}

	MotorOutputs output{}; // 初始化为0
	if (workState == models::Workstate::Offline)
	{
		ChassisModule.Reset();
	}
	else if (workState == models::Workstate::Online)
	{
		// 底盘Pid解算
		output = PidUpdate(error);
	}

	// 底盘当前速度解算
	const breeze::models::ChassisCmd speed = CurrentSpeedSolve(report);

	// 推送底盘当前速度
	ChassisModule.CurrentSpeedPort(speed);

	// 推送电机输出扭矩
	for (const auto position : MOTOR_POSITIONS)
	{
		ChassisModule.ControlPorts[position](models::MotorControl{output[position]});
	}
}

#pragma endregion

} // namespace breeze::chassis::omni
