/**
 * @brief 根据逐发弹速反馈修正摩擦轮转速
 * @copyright Copyright (c) 2026 RobotPilots-SZU.
 * @license SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <atomic>
#include <breeze/models/game.hpp>
#include <breeze/shooter/config.hpp>
#include <etl/array.h>
#include <etl/span.h>
#include <zephyr/spinlock.h>

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER_DEBUG
#include <cstdint>
#include <etl/circular_buffer.h>
#endif

namespace breeze::shooter
{

class SpeedAdapter
{
public:
	/**
	 * @brief 复制自适应配置，初始状态为休眠。
	 */
	explicit SpeedAdapter(const ShootSpeedAdaptConfig& config);

	/**
	 * @brief 重置累计修正量及各运行轮的公共修正范围。
	 * @param baseline 唤醒时传入各轮固定基准转速（rpm），留空或全零表示休眠。
	 * @note 控制线程调用。调试模式下，唤醒后的首发有效反馈会清空旧历史。
	 */
	void Reset(etl::span<const float> baseline = {});

	/**
	 * @brief 处理单发初速反馈（m/s），忽略休眠期间的反馈及无效值。
	 * @note 单一测速源串行调用，相同数值的独立反馈分别处理。
	 */
	void RecordShot(breeze::models::BulletSpeed speed);

	/**
	 * @brief 控制线程使用同一修正量原地更新各轮目标，零目标保持停轮。
	 * @param[in,out] targets 各轮基准转速的副本（rpm）。
	 */
	void ApplyTo(etl::span<float> targets) const;

	/**
	 * @brief 返回修正后的各轮目标转速（rpm），保留原数组。
	 */
	template <std::size_t N>
	[[nodiscard]] etl::array<float, N> Apply(etl::array<float, N> targets) const
	{
		ApplyTo(targets);
		return targets;
	}

private:
	friend struct SpeedAdapterTest;

	/**
	 * @brief 检查单轮基准转速并限制上限。
	 * @return 有效转速（rpm），非有限值、非正值或低于下限时返回零。
	 */
	[[nodiscard]] float LimitBaseline(float rpm) const;
	/**
	 * @brief 按单发初速误差分段调节累计修正量，不高于 MinFeedbackSpeed 时保持原修正量。
	 * @pre 调用方持有 _lock。
	 */
	void UpdateOffset(float speed);

#ifdef CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER_DEBUG
	struct SpeedStatistics
	{
		float Latest{};                 ///< 最新初速（m/s）
		float Mean{};                   ///< 平均初速（m/s）
		float Variance{};               ///< 样本方差（m²/s²）
		float StdDev{};                 ///< 样本标准差（m/s）
		float Minimum{};                ///< 最低初速（m/s）
		float Maximum{};                ///< 最高初速（m/s）
		float Range{};                  ///< 初速极差（m/s）
		std::uint16_t SampleCount{};    ///< 窗口内有效样本数
		std::uint16_t OverSpeedCount{}; ///< 窗口内达到或超过超速阈值的发数
	} _statistics{};                    ///< 最近一次有效反馈后的统计结果

	/**
	 * @brief 根据当前历史窗口计算调试统计量，不参与控制决策。
	 */
	void UpdateStatistics(float latest);

	static constexpr std::size_t HISTORY_SIZE = 50;     ///< 调试历史窗口容量（发）
	etl::circular_buffer<float, HISTORY_SIZE> _history; ///< 仅由串行测速回调维护的初速记录
	bool _clearHistory{};                               ///< 锁内置位，下一发有效反馈开始新窗口
#endif

	const ShootSpeedAdaptConfig _config; ///< 构造时复制的配置
	k_spinlock _lock{};                  ///< 保护重置和逐发修正
	bool _running{};                     ///< 至少一轮具有有效的非零基准转速
	float _minOffset{};                  ///< 各运行轮公共修正下限（rpm）
	float _maxOffset{};                  ///< 各运行轮公共修正上限（rpm）

	std::atomic<float> _offsetRpm{0.0f}; ///< 累计修正量（rpm），控制线程每周期读取一次
};
} // namespace breeze::shooter
