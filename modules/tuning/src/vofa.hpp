#pragma once

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace breeze::tuning::detail
{

struct InspectChannelInfo
{
	const char* InstanceName = nullptr;
	const char* PropertyName = nullptr;
};

struct InspectStatus
{
	bool Active = false;
	const char* TransportName = "none";
	std::uint32_t PeriodMs = 0;
	std::size_t ChannelCount = 0;
#ifdef CONFIG_BREEZE_MODULE_TUNING_VOFA
	std::array<InspectChannelInfo, CONFIG_BREEZE_MODULE_TUNING_VOFA_MAX_CHANNELS> Channels{};
#endif
};

#ifdef CONFIG_BREEZE_MODULE_TUNING_VOFA
int StartInspect(std::span<const std::string_view> targets);
void StopInspect();
void GetInspectStatus(InspectStatus& out);
std::size_t EncodeJustFloat(std::span<const float> channels, std::span<std::uint8_t> outBytes);
#else
inline int StartInspect(std::span<const std::string_view>)
{
	return -ENOTSUP;
}
inline void StopInspect() {}
inline void GetInspectStatus(InspectStatus& out)
{
	out = {};
}
#endif

} // namespace breeze::tuning::detail
