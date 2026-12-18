/**
 * @file tuning.hpp
 * @author vix_hentx (w1084349470@outlook.com)
 * @brief 调参总入口, 通过全局单例访问内容
 * @version 0.1
 * @date 2026-12-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include "_tuning_detail.hpp"
#include <breeze/models/tuning.hpp>
#include <span>
#include <type_traits>
#include <zephyr/kernel.h>

namespace breeze::tuning
{

// == 主接口

/**
 * @brief 根据实例描述信息注册调试功能
 *
 * @param ins 实例描述信息. 生命周期必须为整个程序.
 * @return true 注册成功
 * @return false 注册失败. 应该使用断言截获该错误
 */
[[nodiscard]]
bool Register(models::InstanceDescriptor ins);

// == 辅助函数

/**
 * @brief 通过裸指针直接读写内存构造属性描述 (零 thunk 函数开销)
 *
 * @tparam T 变量类型 (需符合 PropertyTypeOf 约束)
 * @param name 属性名 (生命周期须覆盖整个程序)
 * @param address 目标变量地址 (生命周期须覆盖整个程序)
 * @param readOnly 是否为只读属性
 */
template <typename T>
    requires(!std::is_const_v<T>)
constexpr models::PropertyDescriptor MkProp(const char* name, T* address, bool readOnly = false)
{
	return {
	    .Name = name,
	    .Type = detail::PropertyTypeOf<T>(),
	    .Access = models::PropertyAccess::Direct,
	    .ReadOnly = readOnly,
	    .Address = static_cast<void*>(address),
	};
}

/**
 * @brief 通过常量指针构造只读直接内存属性描述 (零 thunk 函数开销)
 *
 * @tparam T 变量类型 (需符合 PropertyTypeOf 约束)
 * @param name 属性名 (生命周期须覆盖整个程序)
 * @param address 目标只读变量地址 (生命周期须覆盖整个程序)
 */
template <typename T>
constexpr models::PropertyDescriptor MkProp(const char* name, const T* address)
{
	return {
	    .Name = name,
	    .Type = detail::PropertyTypeOf<T>(),
	    .Access = models::PropertyAccess::Direct,
	    .ReadOnly = true,
	    .Address = const_cast<void*>(static_cast<const void*>(address)),
	};
}

/**
 * @brief 通过成员变量指针构造只读或可写的属性描述 (多实例可共享同一份 constexpr 表)
 *
 * @tparam MemberPtr 成员变量指针 (如 &MyModule::Kp)
 * @param name 属性名 (生命周期须覆盖整个程序)
 * @param readOnly 是否为只读属性
 */
template <auto MemberPtr>
    requires std::is_member_object_pointer_v<decltype(MemberPtr)>
consteval models::PropertyDescriptor MkProp(const char* name, bool readOnly = false)
{
	using Traits = detail::MemberTraits<decltype(MemberPtr)>;
	using ClassType = typename Traits::ClassType;
	using ValueType = typename Traits::ValueType;
	static_assert(!std::is_const_v<ValueType>, "Use readOnly=true for const members");

	return {
	    .Name = name,
	    .Type = detail::PropertyTypeOf<ValueType>(),
	    .Access = models::PropertyAccess::Callback,
	    .ReadOnly = readOnly,
	    .Operation = readOnly ? +[](void* value, void* instance, models::PropertyOperation op) -> bool {
		    if (!value || !instance || op != models::PropertyOperation::Get)
		    {
			    return false;
		    }
		    detail::ReadToWire(value, static_cast<const ClassType*>(instance)->*MemberPtr);
		    return true;
	    } : +[](void* value, void* instance, models::PropertyOperation op) -> bool {
		    if (!value || !instance)
		    {
			    return false;
		    }
		    auto* obj = static_cast<ClassType*>(instance);
		    if (op == models::PropertyOperation::Get)
		    {
			    detail::ReadToWire(value, obj->*MemberPtr);
			    return true;
		    }
		    if (op == models::PropertyOperation::Set)
		    {
			    detail::WriteFromWire(value, obj->*MemberPtr);
			    return true;
		    }
		    return false;
	    },
	};
}

/**
 * @brief 通过成员 Getter (及可选 Setter) 构造属性描述
 *
 * @tparam Getter 成员读取函数指针 (TValue (TClass::*)() [const])
 * @tparam Setter 可选成员写入函数指针 (void (TClass::*)(TValue))，默认 nullptr 表示只读
 * @param name 属性名 (生命周期须覆盖整个程序)
 */
template <auto Getter, auto Setter = nullptr>
    requires std::is_member_function_pointer_v<decltype(Getter)>
consteval models::PropertyDescriptor MkProp(const char* name)
{
	using GTraits = detail::GetterTraits<decltype(Getter)>;
	using ClassType = typename GTraits::ClassType;
	using ValueType = typename GTraits::ValueType;

	if constexpr (std::is_null_pointer_v<decltype(Setter)>)
	{
		return {
		    .Name = name,
		    .Type = detail::PropertyTypeOf<ValueType>(),
		    .Access = models::PropertyAccess::Callback,
		    .ReadOnly = true,
		    .Operation = +[](void* value, void* instance, models::PropertyOperation op) -> bool {
			    if (!value || !instance || op != models::PropertyOperation::Get)
			    {
				    return false;
			    }
			    const ValueType v = (static_cast<ClassType*>(instance)->*Getter)();
			    detail::ReadToWire(value, v);
			    return true;
		    },
		};
	}
	else
	{
		using STraits = detail::SetterTraits<decltype(Setter)>;
		static_assert(std::is_same_v<ClassType, typename STraits::ClassType>, "Getter and Setter class mismatch");
		static_assert(std::is_same_v<ValueType, typename STraits::ArgType>, "Getter and Setter value type mismatch");

		return {
		    .Name = name,
		    .Type = detail::PropertyTypeOf<ValueType>(),
		    .Access = models::PropertyAccess::Callback,
		    .ReadOnly = false,
		    .Operation = +[](void* value, void* instance, models::PropertyOperation op) -> bool {
			    if (!value || !instance)
			    {
				    return false;
			    }
			    auto* obj = static_cast<ClassType*>(instance);
			    if (op == models::PropertyOperation::Get)
			    {
				    const ValueType v = (obj->*Getter)();
				    detail::ReadToWire(value, v);
				    return true;
			    }
			    if (op == models::PropertyOperation::Set)
			    {
				    ValueType v{};
				    detail::WriteFromWire(value, v);
				    (obj->*Setter)(v);
				    return true;
			    }
			    return false;
		    },
		};
	}
}

/**
 * @brief 构造无锁实例描述信息
 */
template <typename T>
constexpr models::InstanceDescriptor MakeInstance(
    const char* name,
    T& instance,
    std::span<const models::PropertyDescriptor> props
)
{
	return {
	    .Name = name,
	    .Instance = &instance,
	    .Props = props,
	    .Lock = nullptr,
	    .LockKind = models::LockType::None,
	};
}

/**
 * @brief 构造带 k_mutex 保护的实例描述信息
 */
template <typename T>
constexpr models::InstanceDescriptor MakeInstance(
    const char* name,
    T& instance,
    std::span<const models::PropertyDescriptor> props,
    k_mutex* mutex
)
{
	return {
	    .Name = name,
	    .Instance = &instance,
	    .Props = props,
	    .Lock = mutex,
	    .LockKind = mutex ? models::LockType::Mutex : models::LockType::None,
	};
}

/**
 * @brief 构造带 k_spinlock 保护的实例描述信息
 */
template <typename T>
constexpr models::InstanceDescriptor MakeInstance(
    const char* name,
    T& instance,
    std::span<const models::PropertyDescriptor> props,
    k_spinlock* spinlock
)
{
	return {
	    .Name = name,
	    .Instance = &instance,
	    .Props = props,
	    .Lock = spinlock,
	    .LockKind = spinlock ? models::LockType::Spinlock : models::LockType::None,
	};
}

/**
 * @brief 构造纯 Direct 裸指针属性组的实例描述信息 (可选 k_mutex)
 */
constexpr models::InstanceDescriptor MakeInstance(
    const char* name,
    std::span<const models::PropertyDescriptor> props,
    k_mutex* mutex = nullptr
)
{
	return {
	    .Name = name,
	    .Instance = nullptr,
	    .Props = props,
	    .Lock = mutex,
	    .LockKind = mutex ? models::LockType::Mutex : models::LockType::None,
	};
}

/**
 * @brief 构造纯 Direct 裸指针属性组的实例描述信息 (带 k_spinlock)
 */
constexpr models::InstanceDescriptor MakeInstance(
    const char* name,
    std::span<const models::PropertyDescriptor> props,
    k_spinlock* spinlock
)
{
	return {
	    .Name = name,
	    .Instance = nullptr,
	    .Props = props,
	    .Lock = spinlock,
	    .LockKind = spinlock ? models::LockType::Spinlock : models::LockType::None,
	};
}

} // namespace breeze::tuning

