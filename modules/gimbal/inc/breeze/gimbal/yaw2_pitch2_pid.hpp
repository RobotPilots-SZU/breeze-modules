/**
 * @file yaw2_pitch2_pid.hpp
 * @author banalele (w1084349470@outlook.com)
 * @brief 云台模块双Yaw双Pitch构型pid实现
 * @version 0.1
 * @date 2026-12-13
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <breeze/models/control.hpp>
#include <breeze/models/device.hpp>
#include <breeze/models/unit.hpp>
#include <cstddef>
#include <ramen.hpp>

namespace breeze::gimbal
{

struct PidParam
{
	/**
	 * @brief 比例参数
	 *
	 */
	float Kp;
	/**
	 * @brief 积分参数
	 *
	 */
	float Ki;
	/**
	 * @brief 微分参数
	 *
	 */
	float Kd;
	/**
	 * @brief 积分累积值限幅, <= 0 表示不限幅
	 *
	 */
	float LimitI;
	/**
	 * @brief 积分分离值
	 *
	 */
	float InteralSeperation;
	/**
	 * @brief 输出绝对值限幅, <= 0 表示不限幅
	 *
	 */
	float MaxOutput;
	/**
	 * @brief 输入误差死区, <= 0 表示不启用; 区内误差归零, 保留积分
	 *
	 */
	float InputDeadband;
	/**
	 * @brief 最近一次送入 PID 的误差
	 *
	 */
	float Error = 0.0F;
};
struct MotorParam
{
	// 角度环: 输入为度, 输出为度/秒; 速度环: 输入为度/秒, 输出为牛米。
	PidParam Angle, Speed;
};
struct ModedMotorParam
{
	MotorParam  Gyro, Mechanical,Hole;
};
struct DoubleYawZero
{
	models::Degree<float> HeadZero, BodyZero;
	bool operator==(const DoubleYawZero&) const = default;
};
struct HoleParm
{
	models::Degree<float> DownPitch, UpPitch;
	bool operator==(const HoleParm&) const = default;
};

/**
 * @brief Pid实现的云台姿态双Yaw, 双Pitch控制模块
 * @note 用于英雄机器人的头部控制
 *
 */
class Yaw2Pitch2PidModule
{
public:
	/**
	 * @brief 云台控制命令 (控制模式 + 目标姿态), 目标姿态的 Roll 被忽略
	 * @note 仅更新内部缓存, 解算在 InTick 中执行
	 *
	 */
	ramen::Pushable<models::GimbalCmd> InMachTarget;
	/**
	 * @brief 周期性更新接口, 使用缓存的命令执行解算并推送电机输出
	 *
	 */
	ramen::Pushable<> InTick;
	/**
	 * @brief 头的Imu数据
	 *
	 */
	ramen::Puller<models::ImuAngularReport> InHeadImu;
	/**
	 * @brief 头的Imu数据
	 *
	 */
	ramen::Puller<models::ImuAngularReport> InBodyImu;

	/**
	 * @brief Yaw电机反馈
	 *
	 */
	ramen::Puller<models::MotorReport> InHeadYawMotor;
	/**
	 * @brief Yaw电机反馈
	 *
	 */
	ramen::Puller<models::MotorReport> InBodyYawMotor;
	/**
	 * @brief Pitch电机反馈
	 *
	 */
	ramen::Puller<models::MotorReport> InHeadPitchMotor;
	/**
	 * @brief Pitch电机反馈
	 *
	 */
	ramen::Puller<models::MotorReport> InBodyPitchMotor;
	/**
	 * @brief Yaw电机输出
	 *
	 */
	ramen::Pusher<models::MotorControl> OutHeadYawMotor;
	/**
	 * @brief Yaw电机输出
	 *
	 */
	ramen::Pusher<models::MotorControl> OutBodyYawMotor;
	/**
	 * @brief Pitch电机输出
	 *
	 */
	ramen::Pusher<models::MotorControl> OutHeadPitchMotor;
	/**
	 * @brief Pitch电机输出
	 *
	 */
	ramen::Pusher<models::MotorControl> OutBodyPitchMotor;
	struct Param
	{
		/**
		 * @brief Yaw电机参数 (控制模式 -> 电机参数)
		 *
		 */
		ModedMotorParam HeadYaw;
		/**
		 * @brief Yaw电机参数 (控制模式 -> 电机参数)
		 *
		 */
		ModedMotorParam BodyYaw;
		/**
		 * @brief Pitch电机参数 (控制模式 -> 电机参数)
		 *
		 */
		ModedMotorParam HeadPitch;
		/**
		 * @brief Pitch电机参数 (控制模式 -> 电机参数)
		 *
		 */
		ModedMotorParam BodyPitch;

		/**
		 * @brief 大yaw跟随小yaw的零点
		 *
		 */
		DoubleYawZero YawZero;
		/**
		 * @brief 狗洞抬头和低头的零点
		 *
		 */
		HoleParm BodyPitchZero;
	};
	Yaw2Pitch2PidModule(Param& param);
	~Yaw2Pitch2PidModule();

	/** @brief 初始化控制周期计时 */
	void Start();
	/** @brief 清除两轴所有PID状态 */
	void Reset();

private:
	struct Impl;
	static constexpr int IMPL_SIZE = 1792;
	alignas(std::max_align_t) std::byte _storage[IMPL_SIZE];
	Impl& _impl;
};

} // namespace breeze::gimbal
