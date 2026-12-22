#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace breeze::tuning::detail
{

class ITransport
{
public:
	virtual ~ITransport() = default;
	virtual bool Init() = 0;
	virtual std::size_t Write(std::span<const std::uint8_t> data) = 0;
	virtual std::size_t Read(std::span<std::uint8_t> /*out*/) { return 0; }
	virtual const char* Name() const = 0;
};

#ifdef CONFIG_BREEZE_MODULE_TUNING_RTT
ITransport* GetTransport();
#else
inline ITransport* GetTransport()
{
	return nullptr;
}
#endif

#ifdef CONFIG_BREEZE_MODULE_TUNING_PROTO
ITransport* GetProtoTransport();
#else
inline ITransport* GetProtoTransport()
{
	return nullptr;
}
#endif

} // namespace breeze::tuning::detail
