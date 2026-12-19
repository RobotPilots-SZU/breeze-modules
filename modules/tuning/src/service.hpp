#pragma once

#include <breeze/models/tuning.hpp>
#include <cstdint>
#include <string_view>
#include <variant>

namespace breeze::tuning::detail
{

using PropertyValue = std::variant<float, std::int32_t, std::uint32_t, bool, std::uint8_t>;

struct ResolvedTarget
{
	void* Instance = nullptr;
	const models::PropertyDescriptor* Prop = nullptr;
	void* Lock = nullptr;
	models::LockType LockKind = models::LockType::None;
};

int GetProperty(
    std::string_view instName,
    std::string_view propName,
    models::PropertyType& outType,
    PropertyValue& outValue
);

int SetProperty(std::string_view instName, std::string_view propName, const PropertyValue& value);

int FindPropertyType(std::string_view instName, std::string_view propName, models::PropertyType& outType);

int ResolveTarget(std::string_view path, ResolvedTarget& out);

bool ReadAsFloat(const ResolvedTarget& target, float& out);

bool ReadProperty(const models::InstanceDescriptor& inst, const models::PropertyDescriptor& prop, PropertyValue& out);

bool ReadProperty(const ResolvedTarget& target, PropertyValue& out);

std::size_t GetInstanceCount();

bool GetInstanceById(std::size_t instId, models::InstanceDescriptor& out);

int GetPropertyById(
    std::size_t instId,
    std::size_t propId,
    models::PropertyType& outType,
    PropertyValue& outValue
);

int SetPropertyById(std::size_t instId, std::size_t propId, const PropertyValue& value);

int ResolveTargetById(std::size_t instId, std::size_t propId, ResolvedTarget& out);

bool FindInstance(std::string_view name, models::InstanceDescriptor& out);

void VisitInstances(void (*visitor)(const models::InstanceDescriptor& inst, void* ctx), void* ctx);

const char* TypeName(models::PropertyType type);

} // namespace breeze::tuning::detail
