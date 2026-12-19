#pragma once

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace breeze::tuning::detail
{

#ifdef CONFIG_BREEZE_MODULE_TUNING_VOFA
int SetInspectEnabled(bool enabled);
int BindInspectChannel(std::size_t channel, std::string_view target);
int UnbindInspectChannel(std::size_t channel);
void ClearInspectChannels();
std::size_t EncodeJustFloat(std::span<const float> channels, std::span<std::uint8_t> outBytes);
#else
inline int SetInspectEnabled(bool)
{
	return -ENOTSUP;
}
inline int BindInspectChannel(std::size_t, std::string_view)
{
	return -ENOTSUP;
}
inline int UnbindInspectChannel(std::size_t)
{
	return -ENOTSUP;
}
inline void ClearInspectChannels() {}
#endif

} // namespace breeze::tuning::detail
