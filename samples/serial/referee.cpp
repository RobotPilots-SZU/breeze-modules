// SPDX-License-Identifier: Apache-2.0
#include "loopback.hpp"

#if SERIAL_TEST_REFEREE
#include "referee.h"
#include <array>
#include <bit>
#include <breeze/referee/module.h>
#include <cstring>
#include <robotpilots/algorithm/crc.hpp>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>

namespace
{
namespace protocol = breeze::referee::protocol;
namespace models = breeze::models;
breeze::referee::Module referee;

// 常规链路：5 字节帧头 + 2 字节命令码 + 紧凑载荷 + 2 字节 CRC16。
template <typename Payload>
bool Send(std::uint8_t seq, const Payload& payload)
{
	static_assert(std::endian::native == std::endian::little);
	std::array<std::uint8_t, sizeof(Payload) + 9> frame{};
	frame[0] = protocol::SOF;
	sys_put_le16(sizeof(Payload), &frame[1]);
	frame[3] = seq;
	frame[4] = robotpilots::algorithm::Crc8Calculate({frame.data(), 4});
	sys_put_le16(Payload::ID, &frame[5]);
	std::memcpy(&frame[7], &payload, sizeof(payload));
	auto* tail = &frame[frame.size() - 2];
	sys_put_le16(robotpilots::algorithm::Crc16Calculate({frame.data(), frame.size() - 2}), tail);
	return Loopback(frame, &referee.InReferee);
}
} // namespace

bool RunTest(unsigned round)
{
	const auto step = (round - 1) % 10;
	static std::uint8_t seq = 0;
	const protocol::rx::GameStatus game{
	    .GameType = 1,
	    .GameProgress = 4,
	    .StageRemainTime = static_cast<std::uint16_t>(123 - step),
	    .SyncTimeStamp = 0
	};
	const bool gameRx = Send(seq++, game);
	models::messages::GameState state{};
	referee.Out.GameState(state);
	const bool gameOk = gameRx && state.Mode == models::GameMode::UC && state.Stage == models::GameStage::InMatch &&
	                    state.Remain.Value == game.StageRemainTime;
	printk(
	    "0x0001 mode=%u stage=%u remain=%u s %s\n", unsigned(state.Mode), unsigned(state.Stage),
	    unsigned(state.Remain.Value), gameOk ? "PASS" : "FAIL"
	);

	// 先建立红方 3 号步兵的身份，后续热量按本机 ID 写入。
	const protocol::rx::RobotStatus robot{
	    .RobotId = 3,
	    .RobotLevel = 2,
	    .CurrentHp = static_cast<std::uint16_t>(180 - step * 5),
	    .MaximumHp = 200,
	    .ShooterBarrelCoolingValue = 20,
	    .ShooterBarrelHeatLimit = 150,
	    .ChassisPowerLimit = static_cast<std::uint16_t>(60 + step * 2),
	    .BulletSpeedLimit = 25.0F,
	    .PowerManagementGimbalOutput = 1,
	    .PowerManagementChassisOutput = 1,
	    .PowerManagementShooterOutput = 1
	};
	const bool robotRx = Send(seq++, robot);
	constexpr auto id = models::RobotShortId::Infantry3;
	models::RobotId self{};
	models::RobotHealths hp{};
	models::RobotLevels levels{};
	models::RobotPowers powers{};
	referee.Out.SelfId(self);
	referee.Out.AllyHealths(hp);
	referee.Out.AllyLevels(levels);
	referee.Out.AllyPowers(powers);
	const bool robotOk = robotRx && self.ShortId == id && self.Team == models::TeamKind::Red &&
	                     hp[id].Value == robot.CurrentHp && levels[id].Value == robot.RobotLevel &&
	                     powers[id].Value == robot.ChassisPowerLimit;
	printk(
	    "0x0201 HP=%u level=%u power=%u W %s\n", unsigned(hp[id].Value), unsigned(levels[id].Value),
	    unsigned(powers[id].Value), robotOk ? "PASS" : "FAIL"
	);

	protocol::rx::PowerHeatData heat{};
	heat.BufferEnergy = 45;
	heat.Shooter17mmBarrelHeat = 86 + step * 4;
	serialWatch.remain = game.StageRemainTime;
	serialWatch.hp = robot.CurrentHp;
	serialWatch.power = robot.ChassisPowerLimit;
	serialWatch.heat = heat.Shooter17mmBarrelHeat;
	const bool heatRx = Send(seq++, heat);
	models::RobotHeats heats{};
	referee.Out.AllyHeats(heats);
	const bool heatOk = heatRx && heats[id].Value == heat.Shooter17mmBarrelHeat;
	printk("0x0202 17mm heat=%u %s\n", unsigned(heats[id].Value), heatOk ? "PASS" : "FAIL");

	const protocol::rx::RobotPos pos{.X = 1.0F + step, .Y = 12.0F - step, .Angle = 30.0F * step};
	const bool posRx = Send(seq++, pos);
	models::RobotPoses poses{};
	referee.Out.AllyPoses(poses);
	const auto& pose = poses[id];
	const bool posOk = posRx && pose.Pos.X == pos.X && pose.Pos.Y == pos.Y && pose.Orientation.Value == pos.Angle;
	serialWatch.x = pos.X;
	serialWatch.y = pos.Y;
	serialWatch.angle = pos.Angle;
	printk("0x0203 x=%d y=%d angle=%d deg %s\n", int(pose.Pos.X), int(pose.Pos.Y), int(pose.Orientation.Value),
	       posOk ? "PASS" : "FAIL");

	protocol::rx::Buff buff{};
	buff.CoolingBuff = 10 + step;
	buff.AttackBuff = 5 + step * 5;
	const bool buffRx = Send(seq++, buff);
	models::RobotBuffs buffs{};
	referee.Out.AllyBuffs(buffs);
	const bool buffOk = buffRx && buffs[id].Cooling.Value == buff.CoolingBuff &&
	                    buffs[id].Attack.Value == buff.AttackBuff;
	serialWatch.cooling = buff.CoolingBuff;
	serialWatch.attack = buff.AttackBuff;
	printk("0x0204 cooling=%u attack=%d%% %s\n", unsigned(buffs[id].Cooling.Value), int(buffs[id].Attack.Value),
	       buffOk ? "PASS" : "FAIL");

	protocol::rx::ProjectileAllowance allowance{};
	allowance.ProjectileAllowance17mm = 200 - step * 10;
	allowance.RemainingGoldCoin = 100 + step * 20;
	const bool ammoRx = Send(seq++, allowance);
	models::RobotAmmos ammos{};
	models::messages::LogisticsInfo logistics{};
	referee.Out.AllyAmmos(ammos);
	referee.Out.LogisticsInfo(logistics);
	const bool ammoOk = ammoRx && ammos[id].Value == allowance.ProjectileAllowance17mm &&
	                    logistics.Economy.Value == allowance.RemainingGoldCoin;
	serialWatch.ammo = allowance.ProjectileAllowance17mm;
	serialWatch.gold = allowance.RemainingGoldCoin;
	printk("0x0208 ammo=%u gold=%u %s\n", unsigned(ammos[id].Value), unsigned(logistics.Economy.Value),
	       ammoOk ? "PASS" : "FAIL");

	printk("TX remain=%u hp=%u power=%u heat=%u\n", serialWatch.remain, serialWatch.hp, serialWatch.power,
	       serialWatch.heat);
	printk("TX x=%d y=%d angle=%d cooling=%u attack=%u ammo=%u gold=%u\n", int(pos.X), int(pos.Y), int(pos.Angle),
	       serialWatch.cooling, serialWatch.attack, serialWatch.ammo, serialWatch.gold);
	return gameOk && robotOk && heatOk && posOk && buffOk && ammoOk;
}
#endif
