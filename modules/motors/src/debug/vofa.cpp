#include "debug.hpp"

#include <SEGGER_RTT.h>
#include <array>
#include <bit>
#include <limits>
#include <zephyr/kernel.h>

namespace breeze::motors::debug
{
namespace
{

constexpr unsigned RTT_CHANNEL = CONFIG_BREEZE_MODULE_MOTORS_VOFA_RTT_CHANNEL;
constexpr unsigned RTT_BUFFER_SIZE = 1024;
constexpr unsigned STACK_SIZE = 1536;

static_assert(
    RTT_CHANNEL > 0 && RTT_CHANNEL < CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS,
    "VOFA+ needs a nonzero RTT channel below CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS"
);
#if defined(CONFIG_SHELL_BACKEND_RTT)
static_assert(RTT_CHANNEL != CONFIG_SHELL_BACKEND_RTT_BUFFER, "VOFA+ and Shell must use different RTT channels");
#endif
#if defined(CONFIG_LOG_BACKEND_RTT)
static_assert(RTT_CHANNEL != CONFIG_LOG_BACKEND_RTT_BUFFER, "VOFA+ and logging must use different RTT channels");
#endif

struct Telemetry
{
	std::int64_t TimestampMs;
	ControlSource Source;
	std::optional<models::MotorControl> Command;
	detail::StepResult Step;
	models::MotorReport Report;
	bool Online;
	std::uint32_t FeedbackValid;
};

// 流锁串行化切换和发送。快照锁只保护选中标识和数据副本。
K_MUTEX_DEFINE(streamMutex);
K_SEM_DEFINE(sampleReady, 0, 1);
k_spinlock snapshotLock{};
const Instance* selected = nullptr; // 仅比较地址，发送线程不解引用
std::optional<Telemetry> pending;

bool TakeTelemetry(Telemetry& sample)
{
	bool ready = false;
	K_SPINLOCK(&snapshotLock)
	{
		if (pending)
		{
			sample = *pending;
			pending.reset();
			ready = true;
		}
	}
	return ready;
}

std::array<float, 14> Encode(const Telemetry& sample)
{
	static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
	static_assert(std::endian::native == std::endian::little);

	float mode = -1.0F;
	float angle = 0.0F;
	float rpm = 0.0F;
	float nm = 0.0F;
	std::uint32_t targets = 0;
	if (const auto& command = sample.Command)
	{
		if (const auto* torque = command->Torque())
		{
			mode = 0.0F;
			nm = torque->Value;
			targets |= MOTOR_REPORT_VALID_TORQUE;
		}
		else if (const auto* speed = command->Speed())
		{
			mode = 1.0F;
			rpm = speed->Value;
			targets |= MOTOR_REPORT_VALID_SPEED;
		}
		else if (const auto* position = command->Angle())
		{
			mode = 2.0F;
			angle = position->Value;
			targets |= MOTOR_REPORT_VALID_ANGLE;
		}
	}
	if (sample.Step.PositionOutput)
	{
		rpm = sample.Step.PositionOutput->Value;
		targets |= MOTOR_REPORT_VALID_SPEED;
	}
	if (sample.Step.SpeedOutput)
	{
		nm = sample.Step.SpeedOutput->Value;
		targets |= MOTOR_REPORT_VALID_TORQUE;
	}

	const auto valid = sample.FeedbackValid;
	const auto& report = sample.Report;
	return {
	    static_cast<float>(sample.TimestampMs) / 1000.0F,
	    mode,
	    sample.Command ? static_cast<float>(sample.Source) : -1.0F,
	    angle,
	    (valid & MOTOR_REPORT_VALID_ANGLE) ? report.Angle.Value : 0.0F,
	    rpm,
	    (valid & MOTOR_REPORT_VALID_SPEED) ? report.Speed.Value : 0.0F,
	    nm,
	    (valid & MOTOR_REPORT_VALID_TORQUE) ? report.Torque.Value : 0.0F,
	    (valid & MOTOR_REPORT_VALID_TEMPERATURE) ? static_cast<float>(report.Temperature.Value) : 0.0F,
	    sample.Online ? 1.0F : 0.0F,
	    static_cast<float>(valid),
	    static_cast<float>(targets),
	    std::numeric_limits<float>::infinity() // JustFloat 帧尾 00 00 80 7F
	};
}

void SendThread(void*, void*, void*)
{
	static std::uint8_t buffer[RTT_BUFFER_SIZE];
	if (SEGGER_RTT_ConfigUpBuffer(RTT_CHANNEL, "motors", buffer, sizeof(buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP) < 0)
	{
		return;
	}

	Telemetry sample{};
	while (true)
	{
		k_sem_take(&sampleReady, K_FOREVER);
		{
			Guard stream(&streamMutex);
			if (!TakeTelemetry(sample))
			{
				continue;
			}
			const auto frame = Encode(sample);
			// 整帧写入，缓冲区不足时连同帧尾一起丢弃。
			SEGGER_RTT_Write(RTT_CHANNEL, frame.data(), frame.size() * sizeof(float));
		}
		k_sleep(K_MSEC(CONFIG_BREEZE_MODULE_MOTORS_VOFA_PERIOD_MS));
	}
}

K_THREAD_DEFINE(motors_vofa, STACK_SIZE, SendThread, nullptr, nullptr, nullptr, K_LOWEST_APPLICATION_THREAD_PRIO, 0, 0);

} // namespace

void SelectVofa(const Instance& instance)
{
	Guard stream(&streamMutex);
	K_SPINLOCK(&snapshotLock)
	{
		selected = &instance;
		pending.reset();
	}
}

bool IsVofaSelected(const Instance& instance)
{
	bool active = false;
	K_SPINLOCK(&snapshotLock)
	{
		active = selected == &instance;
	}
	return active;
}

void StopVofa(const Instance* owner)
{
	Guard stream(&streamMutex);
	K_SPINLOCK(&snapshotLock)
	{
		if (!owner || owner == selected)
		{
			selected = nullptr;
			pending.reset();
		}
	}
}

void Instance::RecordControl(const models::MotorControl& command, ControlSource source, int rc)
{
	if (!_name)
	{
		return;
	}
	if (rc == 0)
	{
		_command = command;
		_source = source;
	}
	else if (_motor.Plan().Supports(command))
	{
		// 驱动写入失败时核心已复位。被拒绝的模式不影响原目标。
		ClearControl();
	}
}

void Instance::Capture(const detail::StepResult& result)
{
	if (result.Reset)
	{
		ClearControl();
	}
	if (!_name || !IsVofaSelected(*this))
	{
		return;
	}

	const Telemetry sample{
	    k_uptime_get(), _source, _command, result, _motor.Report(), _motor.Online(), _motor.Valid()
	};
	bool notify = false;
	K_SPINLOCK(&snapshotLock)
	{
		// 生成快照期间可能已切换观测对象。
		if (selected == this)
		{
			notify = !pending;
			pending = sample;
		}
	}
	if (notify)
	{
		k_sem_give(&sampleReady);
	}
}

} // namespace breeze::motors::debug
