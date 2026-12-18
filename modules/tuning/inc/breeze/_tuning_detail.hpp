#pragma once

#include <breeze/models/tuning.hpp>
namespace breeze::tuning::detail
{

template <typename T>
consteval models::PropertyType PropertyTypeOf()
{
	using Bare = std::remove_cvref_t<T>;
	if constexpr (std::is_same_v<Bare, float>)
	{
		return models::PropertyType::F32;
	}
	else if constexpr (std::is_same_v<Bare, std::int32_t>)
	{
		return models::PropertyType::I32;
	}
	else if constexpr (std::is_same_v<Bare, std::uint32_t>)
	{
		return models::PropertyType::U32;
	}
	else if constexpr (std::is_same_v<Bare, bool>)
	{
		return models::PropertyType::BOOL;
	}
	else if constexpr (std::is_enum_v<Bare> && std::is_same_v<std::underlying_type_t<Bare>, std::uint8_t>)
	{
		return models::PropertyType::ENUM8;
	}
	else
	{
		static_assert(!sizeof(Bare), "Unsupported tuning property type");
	}
}

template <typename T>
struct MemberTraits;

template <typename TClass, typename TValue>
struct MemberTraits<TValue TClass::*>
{
	using ClassType = TClass;
	using ValueType = TValue;
};

template <typename T>
struct GetterTraits;

template <typename TClass, typename TValue>
struct GetterTraits<TValue (TClass::*)() const>
{
	using ClassType = TClass;
	using ValueType = std::remove_cvref_t<TValue>;
};

template <typename TClass, typename TValue>
struct GetterTraits<TValue (TClass::*)()>
{
	using ClassType = TClass;
	using ValueType = std::remove_cvref_t<TValue>;
};

template <typename T>
struct SetterTraits;

template <typename TClass, typename TArg>
struct SetterTraits<void (TClass::*)(TArg)>
{
	using ClassType = TClass;
	using ArgType = std::remove_cvref_t<TArg>;
};

template <typename TStorage, typename TWire = std::conditional_t<std::is_enum_v<TStorage>, std::uint8_t, TStorage>>
void ReadToWire(void* value, const TStorage& src)
{
	*static_cast<TWire*>(value) = static_cast<TWire>(src);
}

template <typename TStorage, typename TWire = std::conditional_t<std::is_enum_v<TStorage>, std::uint8_t, TStorage>>
void WriteFromWire(const void* value, TStorage& dst)
{
	dst = static_cast<TStorage>(*static_cast<const TWire*>(value));
}

// namespace detail
} // namespace breeze::tuning::detail
