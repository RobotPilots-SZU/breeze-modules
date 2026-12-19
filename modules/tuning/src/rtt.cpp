#include "transport.hpp"

#include <SEGGER_RTT.h>
#include <array>

namespace breeze::tuning::detail
{
namespace
{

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

} // namespace

ITransport* GetTransport()
{
	return &rttTransport;
}

} // namespace breeze::tuning::detail
