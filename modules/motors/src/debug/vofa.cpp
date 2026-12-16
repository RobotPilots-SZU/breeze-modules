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

// 流锁只串行化发送和切换。控制线程仅持有自己的实例锁，永远不等待 RTT。
K_MUTEX_DEFINE(streamMutex);
K_SEM_DEFINE(sampleReady, 0, 1);
Instance* selected = nullptr;
std::optional<Telemetry> pending;

// 持有流锁时才切换。先停止旧实例的发布，再将快照写入权交给新实例。
void Select(Instance* next)
{
	if (selected)
	{
		Guard previous(selected->Mutex);
		selected->State.VofaEnabled = false;
		pending.reset();
	}
	selected = next;
	if (selected)
	{
		Guard current(selected->Mutex);
		selected->State.VofaEnabled = true;
	}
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
	if (sample.PositionPidOutput)
	{
		rpm = sample.PositionPidOutput->Value;
		targets |= MOTOR_REPORT_VALID_SPEED;
	}
	if (sample.SpeedPidOutput)
	{
		nm = sample.SpeedPidOutput->Value;
		targets |= MOTOR_REPORT_VALID_TORQUE;
	}

	const auto valid = sample.FeedbackValid;
	const auto& report = sample.Report;
	return {
	    sample.Timestamp.Value,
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
			Guard stream(streamMutex);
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

void SelectVofa(Instance& instance)
{
	Guard stream(streamMutex);
	Select(&instance);
}

void StopVofa(const Instance* owner)
{
	Guard stream(streamMutex);
	if (!owner || owner == selected)
	{
		Select(nullptr);
	}
}

void Instance::Capture(const models::MotorReport& report, bool online, std::uint32_t valid)
{
	Sample.Timestamp.Value = static_cast<float>(k_uptime_get()) / 1000.0F;
	Sample.Report = report;
	Sample.Online = online;
	Sample.FeedbackValid = valid;
	PublishTelemetry(*this, Sample);
	// 中间目标只对这次计算有效。下一次 Tick 可能没有可用的反馈或时间增量。
	Sample.PositionPidOutput.reset();
	Sample.SpeedPidOutput.reset();
}

// 发布和取样均在当前观测实例的锁下完成。慢速发送时只保留最新快照。
void PublishTelemetry(const Instance& instance, const Telemetry& sample)
{
	__ASSERT_NO_MSG(instance.State.VofaEnabled);
	const bool notify = !pending;
	pending = sample;
	if (notify)
	{
		k_sem_give(&sampleReady);
	}
}

bool TakeTelemetry(Telemetry& out)
{
	if (!selected)
	{
		return false;
	}
	Guard active(selected->Mutex);
	if (!pending)
	{
		return false;
	}
	out = *pending;
	pending.reset();
	return true;
}

} // namespace breeze::motors::debug
