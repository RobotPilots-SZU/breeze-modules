#include "service.hpp"

#include <array>
#include <breeze/tuning.hpp>
#include <cerrno>
#include <cstring>
#include <zephyr/kernel.h>

namespace breeze::tuning
{
namespace
{

K_MUTEX_DEFINE(registryMutex);
std::array<models::InstanceDescriptor, CONFIG_BREEZE_MODULE_TUNING_MAX_INSTANCES> registry{};
std::size_t registryCount = 0;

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

template <typename Fn>
bool WithInstanceLock(void* lock, models::LockType kind, Fn&& fn)
{
	switch (kind)
	{
	case models::LockType::None:
		return fn();
	case models::LockType::Mutex:
	{
		if (!lock)
		{
			return false;
		}
		MutexGuard guard(static_cast<k_mutex*>(lock));
		return fn();
	}
	case models::LockType::Spinlock:
	{
		if (!lock)
		{
			return false;
		}
		bool ok = false;
		K_SPINLOCK(static_cast<k_spinlock*>(lock))
		{
			ok = fn();
		}
		return ok;
	}
	}
	return false;
}

bool DirectAccessUnlocked(const models::PropertyDescriptor& prop, void* value, models::PropertyOperation op)
{
	if (!prop.Address || !value)
	{
		return false;
	}
	if (op == models::PropertyOperation::Set && prop.ReadOnly)
	{
		return false;
	}

	std::size_t size = 0;
	switch (prop.Type)
	{
	case models::PropertyType::F32:
		size = sizeof(float);
		break;
	case models::PropertyType::I32:
		size = sizeof(std::int32_t);
		break;
	case models::PropertyType::U32:
		size = sizeof(std::uint32_t);
		break;
	case models::PropertyType::BOOL:
		size = sizeof(bool);
		break;
	case models::PropertyType::ENUM8:
		size = sizeof(std::uint8_t);
		break;
	default:
		return false;
	}

	if (op == models::PropertyOperation::Get)
	{
		std::memcpy(value, prop.Address, size);
		return true;
	}
	if (op == models::PropertyOperation::Set)
	{
		std::memcpy(prop.Address, value, size);
		return true;
	}
	return false;
}

bool AccessProperty(
    void* instance,
    void* lock,
    models::LockType lockKind,
    const models::PropertyDescriptor& prop,
    void* value,
    models::PropertyOperation op
)
{
	if (op == models::PropertyOperation::Set && prop.ReadOnly)
	{
		return false;
	}

	return WithInstanceLock(lock, lockKind, [&]() -> bool {
		if (prop.Access == models::PropertyAccess::Direct)
		{
			return DirectAccessUnlocked(prop, value, op);
		}
		if (prop.Access == models::PropertyAccess::Callback)
		{
			if (!prop.Operation || !instance)
			{
				return false;
			}
			return prop.Operation(value, instance, op);
		}
		return false;
	});
}

const models::InstanceDescriptor* FindInstanceLocked(std::string_view name)
{
	for (std::size_t i = 0; i < registryCount; ++i)
	{
		if (std::string_view{registry[i].Name} == name)
		{
			return &registry[i];
		}
	}
	return nullptr;
}

const models::PropertyDescriptor* FindPropertyLocked(const models::InstanceDescriptor& inst, std::string_view name)
{
	for (const auto& prop : inst.Props)
	{
		if (prop.Name && std::string_view{prop.Name} == name)
		{
			return &prop;
		}
	}
	return nullptr;
}

bool ValidateDescriptor(const models::InstanceDescriptor& ins)
{
	if (!ins.Name || !*ins.Name)
	{
		return false;
	}
	if (ins.LockKind != models::LockType::None && !ins.Lock)
	{
		return false;
	}
	for (const auto& prop : ins.Props)
	{
		if (!prop.Name || !*prop.Name)
		{
			return false;
		}
		if (prop.Access == models::PropertyAccess::Direct)
		{
			if (!prop.Address)
			{
				return false;
			}
		}
		else if (prop.Access == models::PropertyAccess::Callback)
		{
			if (!prop.Operation || !ins.Instance)
			{
				return false;
			}
		}
		else
		{
			return false;
		}
	}
	return true;
}

} // namespace

bool Register(models::InstanceDescriptor ins)
{
	if (!ValidateDescriptor(ins))
	{
		return false;
	}

	MutexGuard lock(&registryMutex);
	if (registryCount >= registry.size() || FindInstanceLocked(ins.Name) != nullptr)
	{
		return false;
	}
	registry[registryCount++] = ins;
	return true;
}

namespace detail
{

bool ReadProperty(const models::InstanceDescriptor& inst, const models::PropertyDescriptor& prop, PropertyValue& out)
{
	switch (prop.Type)
	{
	case models::PropertyType::F32:
	{
		float v{};
		if (!AccessProperty(inst.Instance, inst.Lock, inst.LockKind, prop, &v, models::PropertyOperation::Get))
		{
			return false;
		}
		out = v;
		return true;
	}
	case models::PropertyType::I32:
	{
		std::int32_t v{};
		if (!AccessProperty(inst.Instance, inst.Lock, inst.LockKind, prop, &v, models::PropertyOperation::Get))
		{
			return false;
		}
		out = v;
		return true;
	}
	case models::PropertyType::U32:
	{
		std::uint32_t v{};
		if (!AccessProperty(inst.Instance, inst.Lock, inst.LockKind, prop, &v, models::PropertyOperation::Get))
		{
			return false;
		}
		out = v;
		return true;
	}
	case models::PropertyType::BOOL:
	{
		bool v{};
		if (!AccessProperty(inst.Instance, inst.Lock, inst.LockKind, prop, &v, models::PropertyOperation::Get))
		{
			return false;
		}
		out = v;
		return true;
	}
	case models::PropertyType::ENUM8:
	{
		std::uint8_t v{};
		if (!AccessProperty(inst.Instance, inst.Lock, inst.LockKind, prop, &v, models::PropertyOperation::Get))
		{
			return false;
		}
		out = v;
		return true;
	}
	}
	return false;
}

int GetProperty(
    std::string_view instName,
    std::string_view propName,
    models::PropertyType& outType,
    PropertyValue& outValue
)
{
	models::InstanceDescriptor inst{};
	const models::PropertyDescriptor* prop = nullptr;
	{
		MutexGuard lock(&registryMutex);
		const auto* found = FindInstanceLocked(instName);
		if (!found)
		{
			return -ENOENT;
		}
		prop = FindPropertyLocked(*found, propName);
		if (!prop)
		{
			return -ENOENT;
		}
		inst = *found;
	}

	outType = prop->Type;
	return ReadProperty(inst, *prop, outValue) ? 0 : -ENOTSUP;
}

int FindPropertyType(std::string_view instName, std::string_view propName, models::PropertyType& outType)
{
	MutexGuard lock(&registryMutex);
	const auto* found = FindInstanceLocked(instName);
	if (!found)
	{
		return -ENOENT;
	}
	const auto* prop = FindPropertyLocked(*found, propName);
	if (!prop)
	{
		return -ENOENT;
	}
	outType = prop->Type;
	return 0;
}

int SetProperty(std::string_view instName, std::string_view propName, const PropertyValue& value)
{
	models::InstanceDescriptor inst{};
	const models::PropertyDescriptor* prop = nullptr;
	{
		MutexGuard lock(&registryMutex);
		const auto* found = FindInstanceLocked(instName);
		if (!found)
		{
			return -ENOENT;
		}
		prop = FindPropertyLocked(*found, propName);
		if (!prop)
		{
			return -ENOENT;
		}
		inst = *found;
	}

	switch (prop->Type)
	{
	case models::PropertyType::F32:
	{
		const auto* p = std::get_if<float>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		float v = *p;
		return AccessProperty(inst.Instance, inst.Lock, inst.LockKind, *prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	case models::PropertyType::I32:
	{
		const auto* p = std::get_if<std::int32_t>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		std::int32_t v = *p;
		return AccessProperty(inst.Instance, inst.Lock, inst.LockKind, *prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	case models::PropertyType::U32:
	{
		const auto* p = std::get_if<std::uint32_t>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		std::uint32_t v = *p;
		return AccessProperty(inst.Instance, inst.Lock, inst.LockKind, *prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	case models::PropertyType::BOOL:
	{
		const auto* p = std::get_if<bool>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		bool v = *p;
		return AccessProperty(inst.Instance, inst.Lock, inst.LockKind, *prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	case models::PropertyType::ENUM8:
	{
		const auto* p = std::get_if<std::uint8_t>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		std::uint8_t v = *p;
		return AccessProperty(inst.Instance, inst.Lock, inst.LockKind, *prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	}
	return -EINVAL;
}

int ResolveTarget(std::string_view path, ResolvedTarget& out)
{
	const auto dot = path.find('.');
	if (dot == std::string_view::npos || dot == 0 || dot + 1 >= path.size())
	{
		return -EINVAL;
	}
	const auto instName = path.substr(0, dot);
	const auto propName = path.substr(dot + 1);

	MutexGuard lock(&registryMutex);
	const auto* inst = FindInstanceLocked(instName);
	if (!inst)
	{
		return -ENOENT;
	}
	const auto* prop = FindPropertyLocked(*inst, propName);
	if (!prop)
	{
		return -ENOENT;
	}
	out.Instance = inst->Instance;
	out.Prop = prop;
	out.Lock = inst->Lock;
	out.LockKind = inst->LockKind;
	return 0;
}

bool ReadAsFloat(const ResolvedTarget& target, float& out)
{
	if (!target.Prop)
	{
		return false;
	}
	switch (target.Prop->Type)
	{
	case models::PropertyType::F32:
	{
		float v{};
		if (!AccessProperty(
		        target.Instance, target.Lock, target.LockKind, *target.Prop, &v, models::PropertyOperation::Get
		    ))
		{
			return false;
		}
		out = v;
		return true;
	}
	case models::PropertyType::I32:
	{
		std::int32_t v{};
		if (!AccessProperty(
		        target.Instance, target.Lock, target.LockKind, *target.Prop, &v, models::PropertyOperation::Get
		    ))
		{
			return false;
		}
		out = static_cast<float>(v);
		return true;
	}
	case models::PropertyType::U32:
	{
		std::uint32_t v{};
		if (!AccessProperty(
		        target.Instance, target.Lock, target.LockKind, *target.Prop, &v, models::PropertyOperation::Get
		    ))
		{
			return false;
		}
		out = static_cast<float>(v);
		return true;
	}
	case models::PropertyType::BOOL:
	{
		bool v{};
		if (!AccessProperty(
		        target.Instance, target.Lock, target.LockKind, *target.Prop, &v, models::PropertyOperation::Get
		    ))
		{
			return false;
		}
		out = v ? 1.0F : 0.0F;
		return true;
	}
	case models::PropertyType::ENUM8:
	{
		std::uint8_t v{};
		if (!AccessProperty(
		        target.Instance, target.Lock, target.LockKind, *target.Prop, &v, models::PropertyOperation::Get
		    ))
		{
			return false;
		}
		out = static_cast<float>(v);
		return true;
	}
	}
	return false;
}

bool ReadProperty(const ResolvedTarget& target, PropertyValue& out)
{
	if (!target.Prop)
	{
		return false;
	}
	models::InstanceDescriptor inst{};
	inst.Instance = target.Instance;
	inst.Lock = target.Lock;
	inst.LockKind = target.LockKind;
	return ReadProperty(inst, *target.Prop, out);
}

std::size_t GetInstanceCount()
{
	MutexGuard lock(&registryMutex);
	return registryCount;
}

bool GetInstanceById(std::size_t instId, models::InstanceDescriptor& out)
{
	MutexGuard lock(&registryMutex);
	if (instId >= registryCount)
	{
		return false;
	}
	out = registry[instId];
	return true;
}

int ResolveTargetById(std::size_t instId, std::size_t propId, ResolvedTarget& out)
{
	MutexGuard lock(&registryMutex);
	if (instId >= registryCount)
	{
		return -ENOENT;
	}
	const auto& inst = registry[instId];
	if (propId >= inst.Props.size())
	{
		return -ENOENT;
	}
	out.Instance = inst.Instance;
	out.Prop = &inst.Props[propId];
	out.Lock = inst.Lock;
	out.LockKind = inst.LockKind;
	return 0;
}

int GetPropertyById(
    std::size_t instId,
    std::size_t propId,
    models::PropertyType& outType,
    PropertyValue& outValue
)
{
	ResolvedTarget target{};
	const int rc = ResolveTargetById(instId, propId, target);
	if (rc != 0)
	{
		return rc;
	}
	outType = target.Prop->Type;
	return ReadProperty(target, outValue) ? 0 : -ENOTSUP;
}

int SetPropertyById(std::size_t instId, std::size_t propId, const PropertyValue& value)
{
	ResolvedTarget target{};
	const int rc = ResolveTargetById(instId, propId, target);
	if (rc != 0)
	{
		return rc;
	}

	const auto& prop = *target.Prop;
	if (prop.ReadOnly)
	{
		return -EACCES;
	}

	switch (prop.Type)
	{
	case models::PropertyType::F32:
	{
		const auto* p = std::get_if<float>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		float v = *p;
		return AccessProperty(target.Instance, target.Lock, target.LockKind, prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	case models::PropertyType::I32:
	{
		const auto* p = std::get_if<std::int32_t>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		std::int32_t v = *p;
		return AccessProperty(target.Instance, target.Lock, target.LockKind, prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	case models::PropertyType::U32:
	{
		const auto* p = std::get_if<std::uint32_t>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		std::uint32_t v = *p;
		return AccessProperty(target.Instance, target.Lock, target.LockKind, prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	case models::PropertyType::BOOL:
	{
		const auto* p = std::get_if<bool>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		bool v = *p;
		return AccessProperty(target.Instance, target.Lock, target.LockKind, prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	case models::PropertyType::ENUM8:
	{
		const auto* p = std::get_if<std::uint8_t>(&value);
		if (!p)
		{
			return -EINVAL;
		}
		std::uint8_t v = *p;
		return AccessProperty(target.Instance, target.Lock, target.LockKind, prop, &v, models::PropertyOperation::Set)
		           ? 0
		           : -ENOTSUP;
	}
	}
	return -EINVAL;
}

bool FindInstance(std::string_view name, models::InstanceDescriptor& out)
{
	MutexGuard lock(&registryMutex);
	const auto* found = FindInstanceLocked(name);
	if (!found)
	{
		return false;
	}
	out = *found;
	return true;
}

void VisitInstances(void (*visitor)(const models::InstanceDescriptor& inst, void* ctx), void* ctx)
{
	if (!visitor)
	{
		return;
	}
	MutexGuard lock(&registryMutex);
	for (std::size_t i = 0; i < registryCount; ++i)
	{
		visitor(registry[i], ctx);
	}
}

const char* TypeName(models::PropertyType type)
{
	switch (type)
	{
	case models::PropertyType::F32:
		return "f32";
	case models::PropertyType::I32:
		return "i32";
	case models::PropertyType::U32:
		return "u32";
	case models::PropertyType::BOOL:
		return "bool";
	case models::PropertyType::ENUM8:
		return "enum8";
	}
	return "unknown";
}

} // namespace detail
} // namespace breeze::tuning
