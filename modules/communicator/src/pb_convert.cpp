#include "pb_convert.hpp"
#include "conversion/direct.hpp"
#include "conversion/fusion.hpp"
#include <pb_decode.h>
#include <pb_encode.h>

namespace breeze::communicator::internal
{

void PbDecoder::Accept(std::span<const std::uint8_t> data)
{
	robotpilots_proto_toplevel_UniversalMessage message = robotpilots_proto_toplevel_UniversalMessage_init_zero;
	auto stream = pb_istream_from_buffer(data.data(), data.size());
	if (!pb_decode(&stream, robotpilots_proto_toplevel_UniversalMessage_fields, &message))
	{
		return;
	}
	if (message.has_command_request)
	{
		const auto& req = message.command_request;
		if (req.has_deploy_cmd)
		{
			Out.DeployCommand(direct::FromProto(req.deploy_cmd));
		}
		if (req.has_shoot_cmd)
		{
			if (auto cmd = direct::FromProto(req.shoot_cmd))
			{
				Out.ShootCmd(*cmd);
			}
		}
		if (req.has_gimbal_posture_cmd)
		{
			Out.GimbalPrecisePostureCmd(direct::FromProto(req.gimbal_posture_cmd));
		}
		if (req.has_gimbal_mode_cmd)
		{
			Out.GimbalModeCmd(direct::FromProto(req.gimbal_mode_cmd));
		}
		if (req.has_chassis_control_cmd)
		{
			Out.ChassisControlCmd(direct::FromProto(req.chassis_control_cmd));
		}
	}
	if (message.has_motion_mode)
	{
		Out.MotionMode(direct::FromProto(message.motion_mode));
	}
}

void PbEncoder::Emit()
{
	robotpilots_proto_toplevel_UniversalMessage message = robotpilots_proto_toplevel_UniversalMessage_init_zero;
	if (In.Id)
	{
		message.has_id = true;
		message.id = direct::ToProto(*In.Id);
	}
	if (In.Modules)
	{
		for (const auto type : messages::MODULE_TYPE_VALUES)
		{
			const auto* info = In.Modules->At(type);
			if (!info || !*info || message.modules_count >= std::size(message.modules))
			{
				continue;
			}
			message.modules[message.modules_count++] = direct::ToProto(type, **info);
		}
	}
	if (In.ChassisReport && In.GimbalReport)
	{
		message.has_chassis_report = true;
		message.chassis_report = fusion::FuseChassisReport(*In.ChassisReport, *In.GimbalReport);
	}
	if (In.GimbalReport)
	{
		message.has_gimbal_report = true;
		message.gimbal_report = direct::ToProto(*In.GimbalReport);
	}
	if (In.LegReport)
	{
		message.has_leg_report = true;
		message.leg_report = direct::ToProto(*In.LegReport);
	}
	if (In.MotionMode)
	{
		message.has_motion_mode = true;
		message.motion_mode = direct::ToProto(*In.MotionMode);
	}
	const auto allyTeam = In.Id ? In.Id->Team : models::TeamKind::Neutral;
	const auto enemyTeam = allyTeam == models::TeamKind::Red    ? models::TeamKind::Blue
	                       : allyTeam == models::TeamKind::Blue ? models::TeamKind::Red
	                                                            : models::TeamKind::Neutral;
	if (In.AllyRobotInfos)
	{
		direct::ToProto(
		    *In.AllyRobotInfos, allyTeam, message.robot_infos, message.robot_infos_count, std::size(message.robot_infos)
		);
	}
	if (In.EnemyRobotInfos)
	{
		direct::ToProto(
		    *In.EnemyRobotInfos, enemyTeam, message.robot_infos, message.robot_infos_count,
		    std::size(message.robot_infos)
		);
	}
	auto stream = pb_ostream_from_buffer(Buffer.data(), Buffer.size());
	if (!pb_encode(&stream, robotpilots_proto_toplevel_UniversalMessage_fields, &message))
	{
		return;
	}
	Out(std::span<const std::uint8_t>{Buffer.data(), stream.bytes_written});
}

} // namespace breeze::communicator::internal
