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

#include <breeze/models/tuning.hpp>

namespace breeze::tuning
{
	
/**
 * @brief 根据实例描述信息注册调试功能
 * 
 * @param ins 实例描述信息. 生命周期必须为整个程序.
 * @return true 注册成功
 * @return false 注册失败. 应该使用断言截获该错误
 */
[[nodiscard]]
bool Register(models::InstanceDescriptor ins);
// TODO: Descriptor辅助函数

}

