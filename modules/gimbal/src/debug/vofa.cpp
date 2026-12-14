// Copyright (c) 2026 RobotPilots-SZU
// SPDX-License-Identifier: Apache-2.0

#include <breeze/gimbal/debug.hpp>
#include <array>
#include <bit>
#include <cmath>
#include <limits>
#include <zephyr/init.h>
#include <zephyr/sys/byteorder.h>
#include <SEGGER_RTT.h>

namespace breeze::gimbal
{
namespace
{
constexpr unsigned RTT_CHANNEL = CONFIG_BREEZE_MODULE_GIMBAL_VOFA_CHANNEL;
constexpr unsigned RTT_BUFFER_SIZE = CONFIG_BREEZE_MODULE_GIMBAL_VOFA_BUFFER_SIZE;
constexpr std::uint32_t JUSTFLOAT_TAIL = 0x7F800000U;

static_assert(RTT_CHANNEL > 0 && RTT_CHANNEL < CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS, "Invalid VOFA+ RTT channel");
#ifdef CONFIG_SHELL_BACKEND_RTT
static_assert(RTT_CHANNEL != CONFIG_SHELL_BACKEND_RTT_BUFFER, "VOFA+ and Shell RTT channels overlap");
#endif
#ifdef CONFIG_LOG_BACKEND_RTT
static_assert(RTT_CHANNEL != CONFIG_LOG_BACKEND_RTT_BUFFER, "VOFA+ and log RTT channels overlap");
#endif
#ifdef CONFIG_SEGGER_SYSTEMVIEW
static_assert(RTT_CHANNEL != CONFIG_SEGGER_SYSVIEW_RTT_CHANNEL, "VOFA+ and SystemView RTT channels overlap");
#endif
static_assert(sizeof(float) == sizeof(std::uint32_t) && std::numeric_limits<float>::is_iec559);

struct Field
{
	Debug::VofaChannel Channel;
	float (*Read)(const Debug::Snapshot&);
};

float AngleTarget(const detail::AxisSample& axis)
{
	return axis.Target.Source == detail::InputSource::Speed ? 0.0F : axis.Target.Value;
}

constexpr auto FIELDS = std::to_array<Field>({
    {{"time", "s"}, [](const auto& s) { return static_cast<float>(s.TimeMs) / 1000.0F; }},
    {{"dt", "s"}, [](const auto& s) { return s.Cycle.DeltaSeconds; }},
    {{"sequence", ""}, [](const auto& s) { return static_cast<float>(s.Sequence); }},
    {{"mode", ""}, [](const auto& s) { return static_cast<float>(s.Mode); }},
    {{"param_revision", ""}, [](const auto& s) { return static_cast<float>(s.ParamRevision); }},
    {{"active", ""}, [](const auto& s) { return s.Mode == models::GimbalControlMode::None ? 0.0F : 1.0F; }},
    {{"yaw.source", ""}, [](const auto& s) { return static_cast<float>(s.Cycle.Yaw.Target.Source); }},
    {{"yaw.target_angle", "deg"}, [](const auto& s) { return AngleTarget(s.Cycle.Yaw); }},
    {{"yaw.feedback_angle", "deg"}, [](const auto& s) { return s.Cycle.Yaw.FeedbackAngle; }},
    {{"yaw.angle_error", "deg"}, [](const auto& s) { return s.Cycle.Yaw.AngleError; }},
    {{"yaw.target_speed", "deg/s"}, [](const auto& s) { return s.Cycle.Yaw.TargetSpeed; }},
    {{"yaw.feedback_speed", "deg/s"}, [](const auto& s) { return s.Cycle.Yaw.FeedbackSpeed; }},
    {{"yaw.speed_error", "deg/s"}, [](const auto& s) { return s.Cycle.Yaw.SpeedError; }},
    {{"yaw.torque", "N.m"}, [](const auto& s) { return s.Cycle.Yaw.Torque; }},
    {{"pitch.source", ""}, [](const auto& s) { return static_cast<float>(s.Cycle.Pitch.Target.Source); }},
    {{"pitch.target_angle", "deg"}, [](const auto& s) { return AngleTarget(s.Cycle.Pitch); }},
    {{"pitch.feedback_angle", "deg"}, [](const auto& s) { return s.Cycle.Pitch.FeedbackAngle; }},
    {{"pitch.angle_error", "deg"}, [](const auto& s) { return s.Cycle.Pitch.AngleError; }},
    {{"pitch.target_speed", "deg/s"}, [](const auto& s) { return s.Cycle.Pitch.TargetSpeed; }},
    {{"pitch.feedback_speed", "deg/s"}, [](const auto& s) { return s.Cycle.Pitch.FeedbackSpeed; }},
    {{"pitch.speed_error", "deg/s"}, [](const auto& s) { return s.Cycle.Pitch.SpeedError; }},
    {{"pitch.torque", "N.m"}, [](const auto& s) { return s.Cycle.Pitch.Torque; }},
});

constexpr auto CHANNELS = [] {
	std::array<Debug::VofaChannel, FIELDS.size()> channels{};
	for (std::size_t i = 0; i < channels.size(); ++i)
	{
		channels[i] = FIELDS[i].Channel;
	}
	return channels;
}();

constexpr auto FRAME_SIZE = (FIELDS.size() + 1) * sizeof(float);
static_assert(RTT_BUFFER_SIZE > FRAME_SIZE, "VOFA+ RTT buffer must fit a full frame and one ring-buffer byte");

int InitVofaRtt()
{
#ifdef SEGGER_RTT_SECTION
	static std::uint8_t buffer[RTT_BUFFER_SIZE] __attribute__((section(SEGGER_RTT_SECTION)));
#else
	static std::uint8_t buffer[RTT_BUFFER_SIZE];
#endif
	return SEGGER_RTT_ConfigUpBuffer(RTT_CHANNEL, "gimbal_vofa", buffer, sizeof(buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
}

// Reserve the channel after SEGGER RTT initialization, before other RTT consumers start.
SYS_INIT(InitVofaRtt, PRE_KERNEL_2, 0);

bool WriteFrame(const Debug::Snapshot& sample)
{
	std::array<std::uint8_t, FRAME_SIZE> frame;
	auto* out = frame.data();
	for (const auto& field : FIELDS)
	{
		const auto value = field.Read(sample);
		// +Inf is the JustFloat delimiter; keep non-finite samples out of the payload.
		sys_put_le32(std::bit_cast<std::uint32_t>(std::isfinite(value) ? value : 0.0F), out);
		out += sizeof(float);
	}
	sys_put_le32(JUSTFLOAT_TAIL, out);
	return SEGGER_RTT_Write(RTT_CHANNEL, frame.data(), frame.size()) == frame.size();
}
} // namespace

void Debug::EnableVofa(bool enable)
{
	K_SPINLOCK(&_lock)
	{
		_vofa.Enabled = enable;
		_vofaCountdown = 0;
	}
}

bool Debug::SetVofaDecimation(unsigned decimation)
{
	if (decimation == 0 || decimation > MAX_VOFA_DECIMATION)
	{
		return false;
	}
	K_SPINLOCK(&_lock)
	{
		_vofa.Decimation = decimation;
		_vofaCountdown = 0;
	}
	return true;
}

Debug::VofaStatus Debug::ReadVofaStatus() const
{
	VofaStatus status;
	K_SPINLOCK(&_lock)
	{
		status = _vofa;
	}
	return status;
}

std::span<const Debug::VofaChannel> Debug::VofaChannels() { return CHANNELS; }

void Debug::StreamVofa(const Snapshot& sample)
{
	bool send = false;
	K_SPINLOCK(&_lock)
	{
		if (_vofa.Enabled)
		{
			if (_vofaCountdown == 0)
			{
				_vofaCountdown = _vofa.Decimation - 1;
				send = true;
			}
			else
			{
				--_vofaCountdown;
				++_vofa.Skipped;
			}
		}
	}
	if (send)
	{
		const auto written = WriteFrame(sample);
		K_SPINLOCK(&_lock)
		{
			++(written ? _vofa.Sent : _vofa.Dropped);
		}
	}
}

} // namespace breeze::gimbal
