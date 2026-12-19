/**
 * @file tuning.hpp
 * @author vix_hentx (w1084349470@outlook.com)
 * @brief 调参框架的语义模型
 * @note 关于辅助函数与注册实例, 请看tuning模块
 * @version 0.1
 * @date 2026-12-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include <cstdint>
#include <span>

namespace breeze::models
{

enum class PropertyType : std::uint8_t
{
	F32,
	I32,
	U32,
	BOOL,
	ENUM8
};

enum class PropertyOperation : std::uint8_t
{
	Get, ///< 读取
	Set ///< 写入
};

enum class PropertyAccess : std::uint8_t
{
	Callback, ///< 通过 Operation 回调读写
	Direct    ///< 通过 Address 裸指针直接读写内存
};

enum class LockType : std::uint8_t
{
	None,
	Mutex,   ///< Zephyr k_mutex*
	Spinlock ///< Zephyr k_spinlock*
};

/**
 * @brief 属性声明(类型擦除)
 *
 */
struct PropertyDescriptor
{
	const char* Name;
	PropertyType Type;
	PropertyAccess Access = PropertyAccess::Callback;
	bool ReadOnly = false;
	union
	{
		/**
		 * @brief 读写操作.
		 * @param value 接受读写的类型, 读取会将结果放在value, 写入会将value结果写入目标
		 * @param instance 绑定的实例指针
		 * @param operation 读取或写入
		 * @return 操作是否支持
		 *
		 */
		bool (*Operation)(void* value, void* instance, PropertyOperation operation);
		///< 直接内存访问地址 (当 Access == PropertyAccess::Direct 时有效)
		void* Address;
	};
};

/**
 * @brief 实例声明(类型擦除)
 *
 */
struct InstanceDescriptor
{
	const char* Name;
	void* Instance;
	std::span<const PropertyDescriptor> Props;
	void* Lock = nullptr;
	LockType LockKind = LockType::None;
};

} // namespace breeze::models
