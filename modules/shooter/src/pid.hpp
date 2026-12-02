/**
 * @file pid.hpp
 * @author haito-Xiao (2565975695@qq.com)
 * @brief 发射模块的 PID 输入输出适配
 * @version 0.8
 * @date 2026-12-01
 *
 * @note PID 本体与增益都在 PidConfig::Pid 里, 运行期直接使用配置中的对象,
 *       因此在线修改配置中的增益即可生效.
 *       此处只负责周期单位换算与输出限幅.
 *
 * @copyright Copyright (c)  2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 *
 */

#pragma once

#include <algorithm>
#include <breeze/shooter/config.hpp>

namespace breeze::shooter
{

/**
 * @brief 用配置中的 PID 计算输出并限幅
 * @param config PID 配置, 其中的 Pid 对象同时保存增益与积分/微分状态, 计算后会更新
 * @param error 本周期误差
 * @param dtMs 采样周期(ms), 调用方保证大于零
 * @return 限幅后的输出
 */
inline float UpdatePid(PidConfig& config, float error, float dtMs)
{
	float output = config.Pid.Update(error, dtMs * 0.001f);
	if (config.MaxOutput > 0.0f)
	{
		output = std::clamp(output, -config.MaxOutput, config.MaxOutput);
	}
	return output;
}

} // namespace breeze::shooter
