#include "vofa.hpp"

#include "service.hpp"
#include "transport.hpp"

#include <array>
#include <bit>
#include <cerrno>
#include <cstring>
#include <limits>
#include <optional>
#include <zephyr/kernel.h>

namespace breeze::tuning::detail
{
namespace
{

constexpr std::size_t MAX_CHANNELS = CONFIG_BREEZE_MODULE_TUNING_VOFA_MAX_CHANNELS;
constexpr std::uint32_t PERIOD_MS = CONFIG_BREEZE_MODULE_TUNING_VOFA_PERIOD_MS;
constexpr std::size_t STACK_SIZE = CONFIG_BREEZE_MODULE_TUNING_VOFA_STACK_SIZE;

struct InspectChannel
{
	ResolvedTarget Target{};
};

K_MUTEX_DEFINE(inspectMutex);
K_SEM_DEFINE(inspectWakeup, 0, 1);

bool inspectActive = false;
std::array<std::optional<InspectChannel>, MAX_CHANNELS> slots{};

class MutexGuard
{
public:
	explicit MutexGuard(k_mutex* mutex) : _mutex(mutex) { k_mutex_lock(_mutex, K_FOREVER); }
	~MutexGuard() { k_mutex_unlock(_mutex); }
	MutexGuard(const MutexGuard&) = delete;
	MutexGuard& operator=(const MutexGuard&) = delete;

private:
	k_mutex* _mutex;
};

void SenderThread(void*, void*, void*)
{
	std::array<float, MAX_CHANNELS> values{};
	std::array<std::uint8_t, (MAX_CHANNELS + 1) * sizeof(float)> frameBytes{};

	while (true)
	{
		k_sem_take(&inspectWakeup, K_FOREVER);

		while (true)
		{
			std::size_t count = 0;
			{
				MutexGuard lock(&inspectMutex);
				if (!inspectActive)
				{
					break;
				}
				std::optional<std::size_t> maxChannel;
				for (std::size_t i = 0; i < MAX_CHANNELS; ++i)
				{
					if (slots[i].has_value())
					{
						maxChannel = i;
					}
				}
				if (!maxChannel)
				{
					break;
				}
				count = *maxChannel + 1;
				for (std::size_t i = 0; i < count; ++i)
				{
					float v = 0.0F;
					if (slots[i].has_value())
					{
						if (!ReadAsFloat(slots[i]->Target, v))
						{
							v = 0.0F;
						}
					}
					values[i] = v;
				}
			}

			if (auto* transport = GetTransport())
			{
				const std::size_t bytes =
				    EncodeJustFloat(std::span<const float>{values.data(), count}, frameBytes);
				if (bytes > 0)
				{
					transport->Write(std::span<const std::uint8_t>{frameBytes.data(), bytes});
				}
			}

			k_sleep(K_MSEC(PERIOD_MS));
		}
	}
}

K_THREAD_DEFINE(tuning_vofa, STACK_SIZE, SenderThread, nullptr, nullptr, nullptr, K_LOWEST_APPLICATION_THREAD_PRIO, 0, 0);

} // namespace

std::size_t EncodeJustFloat(std::span<const float> channelValues, std::span<std::uint8_t> outBytes)
{
	static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
	static_assert(std::endian::native == std::endian::little);

	const std::size_t required = (channelValues.size() + 1) * sizeof(float);
	if (channelValues.empty() || outBytes.size() < required)
	{
		return 0;
	}

	std::memcpy(outBytes.data(), channelValues.data(), channelValues.size() * sizeof(float));
	const float tail = std::numeric_limits<float>::infinity(); // JustFloat 帧尾: 00 00 80 7F
	std::memcpy(outBytes.data() + channelValues.size() * sizeof(float), &tail, sizeof(float));
	return required;
}

int SetInspectEnabled(bool enabled)
{
	if (enabled)
	{
		auto* transport = GetTransport();
		if (!transport)
		{
			return -ENODEV;
		}
		if (!transport->Init())
		{
			return -EIO;
		}
	}

	{
		MutexGuard lock(&inspectMutex);
		inspectActive = enabled;
	}
	if (enabled)
	{
		k_sem_give(&inspectWakeup);
	}
	return 0;
}

int BindInspectChannel(std::size_t channel, std::string_view target)
{
	if (channel >= MAX_CHANNELS)
	{
		return -EINVAL;
	}

	ResolvedTarget resolved{};
	const int rc = ResolveTarget(target, resolved);
	if (rc != 0)
	{
		return rc;
	}

	bool wake = false;
	{
		MutexGuard lock(&inspectMutex);
		slots[channel] = InspectChannel{.Target = resolved};
		wake = inspectActive;
	}
	if (wake)
	{
		k_sem_give(&inspectWakeup);
	}
	return 0;
}

int UnbindInspectChannel(std::size_t channel)
{
	if (channel >= MAX_CHANNELS)
	{
		return -EINVAL;
	}
	MutexGuard lock(&inspectMutex);
	slots[channel].reset();
	return 0;
}

void ClearInspectChannels()
{
	MutexGuard lock(&inspectMutex);
	for (auto& slot : slots)
	{
		slot.reset();
	}
}

} // namespace breeze::tuning::detail
