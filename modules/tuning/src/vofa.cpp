#include "vofa.hpp"

#include "service.hpp"
#include "transport.hpp"

#include <bit>
#include <cerrno>
#include <cstring>
#include <limits>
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
	const char* InstanceName = nullptr;
	ResolvedTarget Target{};
};

K_MUTEX_DEFINE(inspectMutex);
K_SEM_DEFINE(inspectWakeup, 0, 1);

bool inspectActive = false;
std::size_t channelCount = 0;
std::array<InspectChannel, MAX_CHANNELS> channels{};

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
				if (!inspectActive || channelCount == 0)
				{
					break;
				}
				count = channelCount;
				for (std::size_t i = 0; i < count; ++i)
				{
					float v = 0.0F;
					if (!ReadAsFloat(channels[i].Target, v))
					{
						v = 0.0F;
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

// NOLINTNEXTLINE
K_THREAD_DEFINE(tuning_vofa, STACK_SIZE, SenderThread, nullptr, nullptr, nullptr, K_LOWEST_APPLICATION_THREAD_PRIO, 0, 0);

} // namespace

//NOLINTNEXTLINE(readability-inconsistent-declaration-parameter-name)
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

int StartInspect(std::span<const std::string_view> targets)
{
	if (targets.empty() || targets.size() > MAX_CHANNELS)
	{
		return -EINVAL;
	}

	auto* transport = GetTransport();
	if (!transport)
	{
		return -ENODEV;
	}
	if (!transport->Init())
	{
		return -EIO;
	}

	std::array<InspectChannel, MAX_CHANNELS> next{};
	for (std::size_t i = 0; i < targets.size(); ++i)
	{
		const auto dot = targets[i].find('.');
		if (dot == std::string_view::npos || dot == 0 || dot + 1 >= targets[i].size())
		{
			return -EINVAL;
		}
		models::InstanceDescriptor inst{};
		if (!FindInstance(targets[i].substr(0, dot), inst))
		{
			return -ENOENT;
		}
		ResolvedTarget resolved{};
		const int rc = ResolveTarget(targets[i], resolved);
		if (rc != 0)
		{
			return rc;
		}
		next[i] = {
		    .InstanceName = inst.Name,
		    .Target = resolved,
		};
	}

	{
		MutexGuard lock(&inspectMutex);
		for (std::size_t i = 0; i < targets.size(); ++i)
		{
			channels[i] = next[i];
		}
		channelCount = targets.size();
		inspectActive = true;
	}
	k_sem_give(&inspectWakeup);
	return 0;
}

void StopInspect()
{
	MutexGuard lock(&inspectMutex);
	inspectActive = false;
	channelCount = 0;
}

void GetInspectStatus(InspectStatus& out)
{
	out = {};
	out.PeriodMs = PERIOD_MS;
	if (const auto* transport = GetTransport())
	{
		out.TransportName = transport->Name();
	}

	MutexGuard lock(&inspectMutex);
	out.Active = inspectActive;
	out.ChannelCount = channelCount;
	for (std::size_t i = 0; i < channelCount; ++i)
	{
		out.Channels[i] = {
		    .InstanceName = channels[i].InstanceName,
		    .PropertyName = channels[i].Target.Prop ? channels[i].Target.Prop->Name : nullptr,
		};
	}
}

} // namespace breeze::tuning::detail
