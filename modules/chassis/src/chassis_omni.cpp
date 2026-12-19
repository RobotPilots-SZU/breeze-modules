#include "breeze/chassis/chassis_omni.hpp"
#include "breeze/models/unit.hpp"
#include "internal_config.hpp"
#include <new>
#include <numbers>
#include <zephyr/kernel.h>
#include <zephyr/sys/__assert.h>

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
	Module& ChassisModule;       // 外层底盘模块的引用，用于拉取反馈和推送控制输出
	Config ChassisConfig;        // 底盘配置

	/**
	 * @brief 底盘轮毂电机配置
	 *
	 */
	WheelArray<MotorConfig> WheelConfigs; // 底盘电机配置
	models::ChassisCmd Target{}; // 底盘目标值缓存

	// TODO 除了加锁或许还有别的办法，但加锁是可用的
	k_mutex TargetMutex{};                                   // 保护目标值缓存读写
	models::Workstate WorkState{models::Workstate::Offline}; // 工作状态缓存

	// 构造函数
	Impl(Module& module, const Config& chassisConfig, const WheelArray<MotorConfig>& wheelConfig);

	// 全向轮解算
	WheelArray<models::Meter<float>> OmniSolve(const breeze::models::ChassisCmd& target) const;

	// 底盘当前速度解算
	models::ChassisCmd CurrentSpeedSolve(const WheelArray<models::MotorReport>& report) const;

	// 底盘电机输出更新
	void OutputUpdate(const models::ChassisCmd& target, const models::Workstate& workState);
};

/**
 * @brief 构造 Module类 的 private成员
 *
 * @param module Module类
 * @param chassisConfig 底盘基本信息
 * @param wheelConfig 底盘轮毂电机配置
 */
Module::Impl::Impl(Module& module, const Config& chassisConfig, const WheelArray<MotorConfig>& wheelConfig)
    : ChassisModule(module),
      ChassisConfig(chassisConfig),
      WheelConfigs(wheelConfig)
{
	k_mutex_init(&TargetMutex);
}

/**
 * @brief 初始化底盘配置，控制输入
 *
 * @param chassisConfig 底盘基本信息
 * @param wheelConfig 底盘轮毂电机配置
 */
// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init)
Module::Module(const Config& chassisConfig, const WheelArray<MotorConfig>& wheelConfig)
    : TargetPort([this](const auto& target, const auto& workState) {
	      k_mutex_lock(&_impl.TargetMutex, K_FOREVER);
	      _impl.Target = target;
	      _impl.WorkState = workState;
	      k_mutex_unlock(&_impl.TargetMutex);
      }),
      TickPort([this]() {
	      k_mutex_lock(&_impl.TargetMutex, K_FOREVER);
	      const auto target = _impl.Target;
	      const auto workState = _impl.WorkState;
	      k_mutex_unlock(&_impl.TargetMutex);
	      _impl.OutputUpdate(target, workState);
      }),
      _impl(*new (_storage) Impl{*this, chassisConfig, wheelConfig})
{
	static_assert(sizeof(Impl) <= IMPL_SIZE);
	static_assert(alignof(Impl) <= alignof(std::max_align_t));

	__ASSERT(chassisConfig.ChassisRadius.Value > 0.0F, "Invalid chassis radius");
	__ASSERT(chassisConfig.WheelRadius.Value > 0.0F, "Invalid wheel radius");
}

/**
 * @brief 析构函数
 *
 */
Module::~Module() { _impl.~Impl(); }

/**
 * @brief 底盘当前速度解算
 * @note 坐标系为相对于底盘的坐标系，与云台坐标系不同
 *
 * @param report 电机反馈
 * @return models::ChassisCmd
 */
models::ChassisCmd Module::Impl::CurrentSpeedSolve(const WheelArray<models::MotorReport>& report) const
{
	// Rpm 转换为 米/秒 的系数
	const float meterPerRpm = 2.0f * std::numbers::pi_v<float> * ChassisConfig.WheelRadius.Value / SECONDS_PER_MINUTE;

	// 计算轮缘线速度
	const auto linearSpeed = [meterPerRpm](const models::MotorReport& report, const MotorConfig& wheelConfig) {
		// 反馈已是输出轴 rpm，转换为轮缘线速度并统一到前进方向，无需再换算减速比。
		return models::Meter<float>{report.Speed.Value * meterPerRpm * DirectionScale(wheelConfig.Direction)};
	};

	// 计算底盘各个轮子的轮缘线速度
	WheelArray<models::Meter<float>> wheel{};
	for (const auto position : WHEEL_POSITIONS)
	{
		wheel[position] = linearSpeed(report[position], WheelConfigs[position]);
	}

	// 逆解算
	using enum WheelPosition;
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
 *
 */
WheelArray<models::Meter<float>> Module::Impl::OmniSolve(const breeze::models::ChassisCmd& target) const
{
	const float vx = target.Speed.X.Value;
	const float vy = target.Speed.Y.Value;
	const float cycle = target.Cycle.Value * RADIANS_PER_DEGREE * ChassisConfig.ChassisRadius.Value;
	constexpr float SQRT2 = std::numbers::sqrt2_v<float>;
	using enum WheelPosition;
	// 底盘轮子速度（以推动底盘前进为正）
	WheelArray<models::Meter<float>> wheelSpeeds{};
	wheelSpeeds[LeftFront] = {(vx + vy) / SQRT2 - cycle};
	wheelSpeeds[LeftBehind] = {(-vx + vy) / SQRT2 - cycle};
	wheelSpeeds[RightFront] = {(-vx + vy) / SQRT2 + cycle};
	wheelSpeeds[RightBehind] = {(vx + vy) / SQRT2 + cycle};
	return wheelSpeeds;
}

/**
 * @brief 底盘电机输出更新
 *
 * @param target 底盘目标速度
 * @param workState 底盘应有的工作状态
 */
void Module::Impl::OutputUpdate(const breeze::models::ChassisCmd& target, const models::Workstate& workState)
{
	// 底盘轮毂电机反馈
	WheelArray<models::MotorReport> wheelReports{};
	// 拉取底盘电机反馈
	for (const auto position : WHEEL_POSITIONS)
	{
		ChassisModule.WheelReportPorts[position](wheelReports[position]);
	}

	// 全向轮解算
	const WheelArray<models::Meter<float>> wheelTarget = OmniSolve(target);

	// 将四轮目标线速度换算为 rpm
	const float rpmPerMeter = SECONDS_PER_MINUTE / (2.0f * std::numbers::pi_v<float> * ChassisConfig.WheelRadius.Value);

	// 轮毂电机控制指令（在线为目标 rpm，离线为零扭矩）
	WheelArray<models::MotorControl> output{}; // 初始化为0
	// 填写轮毂电机输出
	for (const auto position : WHEEL_POSITIONS)
	{
		if (workState != models::Workstate::Online)
		{
			output[position] = models::NewtonMeter<float>{0.0f};
			continue;
		}

		// 按电机安装方向换算输出轴目标转速
		const float direction = DirectionScale(WheelConfigs[position].Direction);
		const float targetRpm = wheelTarget[position].Value * rpmPerMeter * direction;

		output[position] = models::Rpm<float>{targetRpm};
	}

	// 底盘当前速度解算
	const breeze::models::ChassisCmd speed = CurrentSpeedSolve(wheelReports);

	// 推送底盘当前速度
	ChassisModule.CurrentSpeedPort(speed);

	// 推送轮毂电机输出
	for (const auto position : WHEEL_POSITIONS)
	{
		ChassisModule.WheelControlPorts[position](output[position]);
	}
}

#pragma endregion

} // namespace breeze::chassis::omni
