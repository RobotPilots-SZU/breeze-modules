#include "transport.hpp"

#include <SEGGER_RTT.h>
#include <array>

namespace breeze::tuning::detail
{
namespace
{

#ifdef CONFIG_BREEZE_MODULE_TUNING_RTT
constexpr unsigned RTT_CHANNEL = CONFIG_BREEZE_MODULE_TUNING_RTT_CHANNEL;
constexpr unsigned RTT_BUFFER_SIZE = CONFIG_BREEZE_MODULE_TUNING_RTT_BUFFER_SIZE;

static_assert(
    RTT_CHANNEL > 0 && RTT_CHANNEL < CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS,
    "Tuning RTT needs a nonzero channel below CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS"
);
#if defined(CONFIG_SHELL_BACKEND_RTT)
static_assert(RTT_CHANNEL != CONFIG_SHELL_BACKEND_RTT_BUFFER, "Tuning RTT and Shell must use different RTT channels");
#endif
#if defined(CONFIG_LOG_BACKEND_RTT)
static_assert(RTT_CHANNEL != CONFIG_LOG_BACKEND_RTT_BUFFER, "Tuning RTT and logging must use different RTT channels");
#endif

class RttTransport final : public ITransport
{
public:
	bool Init() override
	{
		if (_initialized)
		{
			return true;
		}
		if (SEGGER_RTT_ConfigUpBuffer(
		        RTT_CHANNEL, "tuning", _buffer.data(), _buffer.size(), SEGGER_RTT_MODE_NO_BLOCK_SKIP
		    ) < 0)
		{
			return false;
		}
		_initialized = true;
		return true;
	}

	std::size_t Write(std::span<const std::uint8_t> data) override
	{
		if (!_initialized || data.empty())
		{
			return 0;
		}
		return SEGGER_RTT_Write(RTT_CHANNEL, data.data(), data.size());
	}

	const char* Name() const override { return "rtt"; }

private:
	std::array<std::uint8_t, RTT_BUFFER_SIZE> _buffer{};
	bool _initialized = false;
};

RttTransport rttTransport;
#endif // CONFIG_BREEZE_MODULE_TUNING_RTT

#ifdef CONFIG_BREEZE_MODULE_TUNING_PROTO
constexpr unsigned PROTO_RTT_CHANNEL = CONFIG_BREEZE_MODULE_TUNING_PROTO_RTT_CHANNEL;
constexpr unsigned PROTO_RTT_UP_BUFFER_SIZE = CONFIG_BREEZE_MODULE_TUNING_PROTO_RTT_UP_BUFFER_SIZE;
constexpr unsigned PROTO_RTT_DOWN_BUFFER_SIZE = CONFIG_BREEZE_MODULE_TUNING_PROTO_RTT_DOWN_BUFFER_SIZE;

static_assert(
    PROTO_RTT_CHANNEL > 0 && PROTO_RTT_CHANNEL < CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS,
    "Tuning Proto RTT needs a nonzero channel below CONFIG_SEGGER_RTT_MAX_NUM_UP_BUFFERS"
);
static_assert(
    PROTO_RTT_CHANNEL < CONFIG_SEGGER_RTT_MAX_NUM_DOWN_BUFFERS,
    "Tuning Proto RTT needs a down-buffer channel below CONFIG_SEGGER_RTT_MAX_NUM_DOWN_BUFFERS"
);
#if defined(CONFIG_SHELL_BACKEND_RTT)
static_assert(
    PROTO_RTT_CHANNEL != CONFIG_SHELL_BACKEND_RTT_BUFFER,
    "Tuning Proto RTT and Shell must use different RTT channels"
);
#endif
#if defined(CONFIG_LOG_BACKEND_RTT)
static_assert(
    PROTO_RTT_CHANNEL != CONFIG_LOG_BACKEND_RTT_BUFFER,
    "Tuning Proto RTT and logging must use different RTT channels"
);
#endif
#if defined(CONFIG_BREEZE_MODULE_TUNING_RTT)
static_assert(
    PROTO_RTT_CHANNEL != CONFIG_BREEZE_MODULE_TUNING_RTT_CHANNEL,
    "Tuning Proto RTT and VOFA RTT must use different RTT channels"
);
#endif

class RttProtoTransport final : public ITransport
{
public:
	bool Init() override
	{
		if (_initialized)
		{
			return true;
		}
		if (SEGGER_RTT_ConfigUpBuffer(
		        PROTO_RTT_CHANNEL,
		        "tuning_proto",
		        _upBuffer.data(),
		        _upBuffer.size(),
		        SEGGER_RTT_MODE_NO_BLOCK_SKIP
		    ) < 0)
		{
			return false;
		}
		if (SEGGER_RTT_ConfigDownBuffer(
		        PROTO_RTT_CHANNEL,
		        "tuning_proto",
		        _downBuffer.data(),
		        _downBuffer.size(),
		        SEGGER_RTT_MODE_NO_BLOCK_SKIP
		    ) < 0)
		{
			return false;
		}
		_initialized = true;
		return true;
	}

	std::size_t Write(std::span<const std::uint8_t> data) override
	{
		if (!_initialized || data.empty())
		{
			return 0;
		}
		return SEGGER_RTT_Write(PROTO_RTT_CHANNEL, data.data(), data.size());
	}

	std::size_t Read(std::span<std::uint8_t> out) override
	{
		if (!_initialized || out.empty())
		{
			return 0;
		}
		return SEGGER_RTT_Read(PROTO_RTT_CHANNEL, out.data(), out.size());
	}

	const char* Name() const override { return "rtt_proto"; }

private:
	std::array<std::uint8_t, PROTO_RTT_UP_BUFFER_SIZE> _upBuffer{};
	std::array<std::uint8_t, PROTO_RTT_DOWN_BUFFER_SIZE> _downBuffer{};
	bool _initialized = false;
};

RttProtoTransport rttProtoTransport;
#endif // CONFIG_BREEZE_MODULE_TUNING_PROTO

} // namespace

#ifdef CONFIG_BREEZE_MODULE_TUNING_RTT
ITransport* GetTransport()
{
	return &rttTransport;
}
#endif

#ifdef CONFIG_BREEZE_MODULE_TUNING_PROTO
ITransport* GetProtoTransport()
{
	return &rttProtoTransport;
}
#endif

} // namespace breeze::tuning::detail
