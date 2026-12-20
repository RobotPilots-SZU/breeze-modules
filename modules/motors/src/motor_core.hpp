#pragma once

#include "angle_unwrapper.hpp"
#include "motor_output.hpp"

#include <cassert>
#include <cstdint>
#include <optional>
#include <robotpilots/algorithm/pid.hpp>

namespace breeze::motors::detail
{

enum class PidLoop : std::uint8_t
{
	Speed,
	Position
};

/// 本轮软件环实际产生的限幅后目标。未执行的环没有输出。
struct StepResult
{
	std::optional<models::Rpm<float>> PositionOutput{};
	std::optional<models::NewtonMeter<float>> SpeedOutput{};
	bool Reset = false;
};

class MotorCore
{
public:
	MotorCore(const device* dev, const Module::Config& config);

	int OnControl(const models::MotorControl& command);
	StepResult OnTick();
	void Reset();

	const models::MotorReport& Report() const { return _report; }
	bool Online() const { return _online; }
	bool Available() const { return _online && !_unrecoverable; }
	bool Fault() const { return _fault; }
	std::uint32_t FaultCode() const { return _faultCode; }
	std::uint32_t Valid() const { return _valid; }
	const ControlPlan& Plan() const { return _plan; }

	/// 仅返回实际选用的软件环配置。调用方在同一临界区内读取、修改后再写回。
	std::optional<PidConfig> GetPid(PidLoop loop) const;
	void SetPid(PidLoop loop, const PidConfig& config);

private:
	void RefreshFeedback();
	void HandleFaultState();
	StepResult StepSoftwareControl();
	int CheckWrite(int rc);

	const device* _dev;
	Module::Config _settings;
	const motor_config_t* _limits;
	const ControlPlan _plan;
	MotorOutput _output;
	robotpilots::algorithm::Pid<float> _speedPid, _positionPid;

	// 直接输出由驱动保持，只存储需要周期计算的目标。
	models::MotorControl _target = models::NewtonMeter<float>{0};
	std::optional<std::int64_t> _lastTick;
	models::MotorReport _report{};
	AngleUnwrapper _angleUnwrapper{};
	bool _online = false;
	bool _fault = false;
	bool _unrecoverable = false;
	bool _faultActionDone = false;
	std::uint32_t _faultCode = 0;
	std::uint8_t _faultRetryCount = 0;
	std::int64_t _lastRecoveryMs = 0;
	std::uint32_t _valid = 0;
};

} // namespace breeze::motors::detail
