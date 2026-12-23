#pragma once

#include <breeze/models/device.hpp>
#include <cmath>
#include <numbers>
#include <robotpilots/proto/module/chassis.pb.h>

namespace breeze::communicator::internal::fusion
{

/**
 * @brief 融合 ChassisReport (云台系速度) 与 GimbalReport (上电系 YawImu + YawEncoder),
 *        生成上位机所需的上电系 ChassisReport.
 *
 * @note 极性假设 (请在实车标定时核对):
 *       - YawImu: 相对 IMU 上电坐标系, 逆时针 (左转) 为正, 单位 deg.
 *       - ChassisReport.Speed: 相对云台方向 (X 向右+, Y 向前+), 单位 m/s.
 *       - chassis_report.yaw = YawImu - YawEncoder
 *         (假设 YawEncoder 为云台相对底盘, 左转为正; 若为底盘相对云台, 应改为 YawImu + YawEncoder).
 */
inline robotpilots_proto_module_ChassisReport FuseChassisReport(
    const models::ChassisReport& chassis,
    const models::GimbalReport& gimbal
)
{
	constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0F;
	const float rad = gimbal.YawImu.Value * DEG_TO_RAD;
	const float cosYaw = std::cos(rad);
	const float sinYaw = std::sin(rad);

	return {
	    .speed_x = chassis.Speed.X.Value * cosYaw - chassis.Speed.Y.Value * sinYaw,
	    .speed_y = chassis.Speed.X.Value * sinYaw + chassis.Speed.Y.Value * cosYaw,
	    .yaw = gimbal.YawImu.Value - gimbal.YawEncoder.Value,
	    .spin = chassis.Spin,
	};
}

} // namespace breeze::communicator::internal::fusion
