// Copyright (c) 2026 RobotPilots-SZU
// SPDX-License-Identifier: Apache-2.0

#include <breeze/gimbal/debug.hpp>
#include <algorithm>
#include <array>
#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <cstdlib>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_string_conv.h>

namespace breeze::gimbal
{

__weak Debug* ShellDebugTarget() { return nullptr; }

namespace
{
using detail::InputSource;

const char* ModeName(models::GimbalControlMode mode)
{
	using enum models::GimbalControlMode;
	switch (mode)
	{
	case Gyro: return "gyro";
	case Mechanical: return "mechanical";
	default: return "none";
	}
}

const char* SourceName(InputSource source)
{
	switch (source)
	{
	case InputSource::Angle: return "angle";
	case InputSource::Speed: return "speed";
	default: return "app";
	}
}

template <auto Command>
int WithTarget(const shell* sh, std::size_t argc, char** argv)
{
	if (auto* debug = ShellDebugTarget())
	{
		return Command(*debug, sh, argc, argv);
	}
	shell_error(sh, "No camera gimbal bound");
	return -ENODEV;
}

#if defined(CONFIG_BREEZE_MODULE_GIMBAL_TUNING) || defined(CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT)
std::optional<float> ParseFloat(const char* text)
{
	char* end;
	errno = 0;
	const auto value = std::strtof(text, &end);
	if (errno != 0 || end == text || *end != '\0' || !std::isfinite(value))
	{
		return std::nullopt;
	}
	return value;
}
#endif

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
template <typename MemberPointer>
struct NamedMember
{
	const char* Name;
	MemberPointer Member;
};

using Param = Yaw1Pitch1PidModule::Param;
constexpr std::array AXES{NamedMember{"yaw", &Param::Yaw}, NamedMember{"pitch", &Param::Pitch}};
constexpr std::array MODES{
    NamedMember{"gyro", &ModedMotorParam::Gyro}, NamedMember{"mechanical", &ModedMotorParam::Mechanical}
};
constexpr std::array LOOPS{NamedMember{"angle", &MotorParam::Angle}, NamedMember{"speed", &MotorParam::Speed}};
constexpr std::array FIELDS{
    NamedMember{"kp", &PidParam::Kp},
    NamedMember{"ki", &PidParam::Ki},
    NamedMember{"kd", &PidParam::Kd},
    NamedMember{"limit_i", &PidParam::LimitI},
    NamedMember{"separation", &PidParam::InteralSeperation},
    NamedMember{"max_output", &PidParam::MaxOutput},
    NamedMember{"deadband", &PidParam::InputDeadband},
};

template <typename Member, std::size_t N>
Member FindMember(std::string_view name, const std::array<NamedMember<Member>, N>& entries)
{
	for (const auto& entry : entries)
	{
		if (name == entry.Name)
		{
			return entry.Member;
		}
	}
	return nullptr;
}

void PrintRevision(const shell* sh, std::uint32_t submitted, std::uint32_t applied)
{
	shell_print(sh, "PID revision: submitted=%" PRIu32 " applied=%" PRIu32, submitted, applied);
}

void PrintGroup(const shell* sh, const char* axis, const char* mode, const char* loop, const PidParam& param)
{
	shell_fprintf_normal(sh, "%s %s %s:", axis, mode, loop);
	for (const auto& field : FIELDS)
	{
		shell_fprintf_normal(sh, " %s=%.9g", field.Name, static_cast<double>(param.*(field.Member)));
	}
	shell_fprintf_normal(sh, "\n");
}
#endif // CONFIG_BREEZE_MODULE_GIMBAL_TUNING

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_VOFA
void PrintVofaStatus(const shell* sh, const Debug::VofaStatus& status)
{
	shell_print(sh, "VOFA+ %s RTT %d decimation=%u sent=%" PRIu32 " dropped=%" PRIu32 " skipped=%" PRIu32,
	            status.Enabled ? "on" : "off", CONFIG_BREEZE_MODULE_GIMBAL_VOFA_CHANNEL, status.Decimation,
	            status.Sent, status.Dropped, status.Skipped);
}
#endif
} // namespace

namespace detail
{
struct ShellCommands
{
	static int Status(Debug& debug, const shell* sh, std::size_t, char**)
	{
		const auto sample = debug.LastSample();
		if (sample.TimeMs < 0)
		{
			shell_print(sh, "Camera gimbal bound; no control update yet");
		}
		else
		{
			shell_print(sh, "mode=%s update=%" PRIu32 " age=%" PRId64 " ms yaw=%s pitch=%s",
			            ModeName(sample.Mode), sample.Sequence, k_uptime_get() - sample.TimeMs,
			            SourceName(sample.Cycle.Yaw.Target.Source), SourceName(sample.Cycle.Pitch.Target.Source));
		}
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
		const auto tuning = debug.ReadTuning();
		PrintRevision(sh, tuning.Submitted, tuning.Applied);
#endif
#ifdef CONFIG_BREEZE_MODULE_GIMBAL_VOFA
		PrintVofaStatus(sh, debug.ReadVofaStatus());
#endif
		return 0;
	}

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
	static std::optional<Debug::ParamGroup> ParseGroup(const shell* sh, char** args)
	{
		const auto axis = FindMember(args[0], AXES);
		const auto mode = FindMember(args[1], MODES);
		const auto loop = FindMember(args[2], LOOPS);
		if (!axis || !mode || !loop)
		{
			shell_error(sh, "Expected <yaw|pitch> <gyro|mechanical> <angle|speed>");
			return std::nullopt;
		}
		return Debug::ParamGroup{axis, mode, loop};
	}

	static int ParamGet(Debug& debug, const shell* sh, std::size_t, char** argv)
	{
		const auto group = ParseGroup(sh, argv + 1);
		if (!group)
		{
			return -EINVAL;
		}
		const auto tuning = debug.ReadTuning();
		PrintRevision(sh, tuning.Submitted, tuning.Applied);
		PrintGroup(sh, argv[1], argv[2], argv[3], group->Get(tuning.Requested));
		return 0;
	}

	static int ParamList(Debug& debug, const shell* sh, std::size_t, char**)
	{
		const auto tuning = debug.ReadTuning();
		PrintRevision(sh, tuning.Submitted, tuning.Applied);
		for (const auto& axis : AXES)
		{
			for (const auto& mode : MODES)
			{
				for (const auto& loop : LOOPS)
				{
					const Debug::ParamGroup group{axis.Member, mode.Member, loop.Member};
					PrintGroup(sh, axis.Name, mode.Name, loop.Name, group.Get(tuning.Requested));
				}
			}
		}
		return 0;
	}

	static int ParamSet(Debug& debug, const shell* sh, std::size_t argc, char** argv)
	{
		const auto group = ParseGroup(sh, argv + 1);
		if (!group)
		{
			return -EINVAL;
		}
		std::array<Debug::ParamField, FIELDS.size()> fields;
		std::size_t count = 0;
		for (std::size_t i = 4; i < argc; ++i)
		{
			const std::string_view token{argv[i]};
			const auto separator = token.find('=');
			const auto member = FindMember(token.substr(0, separator), FIELDS);
			const auto value = separator == std::string_view::npos ? std::nullopt : ParseFloat(argv[i] + separator + 1);
			const auto repeated = std::any_of(fields.begin(), fields.begin() + count,
			                                 [member](const auto& field) { return field.Member == member; });
			if (!member || !value || repeated)
			{
				shell_error(sh, "Invalid or repeated PID field: %s", argv[i]);
				return -EINVAL;
			}
			fields[count++] = {member, *value};
		}
		debug.Tune(*group, std::span{fields}.first(count));
		shell_print(sh, "PID parameters queued for the next update");
		return 0;
	}

	static int ParamRestore(Debug& debug, const shell* sh, std::size_t argc, char** argv)
	{
		if (argc == 2 && std::string_view{argv[1]} == "all")
		{
			debug.Restore(std::nullopt);
		}
		else if (argc == 4)
		{
			const auto group = ParseGroup(sh, argv + 1);
			if (!group)
			{
				return -EINVAL;
			}
			debug.Restore(group);
		}
		else
		{
			shell_error(sh, "Expected all or <axis> <mode> <loop>");
			return -EINVAL;
		}
		shell_print(sh, "PID restore queued for the next update");
		return 0;
	}
#endif // CONFIG_BREEZE_MODULE_GIMBAL_TUNING

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT
	static int TestSet(Debug& debug, const shell* sh, std::size_t argc, char** argv)
	{
		if (argc != 4 && argc != 7)
		{
			shell_error(sh, "Specify one or two <axis> <angle|speed> <value> triples");
			return -EINVAL;
		}
		std::optional<AxisTarget> yaw, pitch;
		for (std::size_t i = 1; i < argc; i += 3)
		{
			const std::string_view axis{argv[i]}, kind{argv[i + 1]};
			auto& entry = axis == "yaw" ? yaw : pitch;
			const auto value = ParseFloat(argv[i + 2]);
			if ((axis != "yaw" && axis != "pitch") || (kind != "angle" && kind != "speed") || !value || entry)
			{
				shell_error(sh, "Invalid or repeated axis input: %s %s %s", argv[i], argv[i + 1], argv[i + 2]);
				return -EINVAL;
			}
			entry = AxisTarget{*value, kind == "angle" ? InputSource::Angle : InputSource::Speed};
		}
		if (!debug.SetTestTargets(yaw, pitch))
		{
			shell_error(sh, "Update the gimbal in gyro or mechanical mode first");
			return -EAGAIN;
		}
		shell_print(sh, "Test input queued for the next update");
		return 0;
	}

	static int TestRelease(Debug& debug, const shell* sh, std::size_t, char** argv)
	{
		const std::string_view axis{argv[1]};
		const auto yaw = axis == "yaw" || axis == "all";
		const auto pitch = axis == "pitch" || axis == "all";
		if (!yaw && !pitch)
		{
			shell_error(sh, "Expected yaw, pitch or all");
			return -EINVAL;
		}
		debug.ReleaseTestTargets(yaw, pitch);
		shell_print(sh, "Application input resumes on the next update");
		return 0;
	}

	static int TestStatus(Debug& debug, const shell* sh, std::size_t, char**)
	{
		const auto requested = debug.RequestedTestTargets();
		const auto cycle = debug.LastSample().Cycle;
		const auto print = [sh](const char* axis, AxisTarget expect, AxisTarget last) {
			shell_print(sh, "%s: requested=%s %.9g last=%s %.9g", axis,
			            SourceName(expect.Source), static_cast<double>(expect.Value),
			            SourceName(last.Source), static_cast<double>(last.Value));
		};
		print("yaw", requested.Yaw, cycle.Yaw.Target);
		print("pitch", requested.Pitch, cycle.Pitch.Target);
		return 0;
	}
#endif // CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_VOFA
	template <bool Enable>
	static int VofaEnable(Debug& debug, const shell* sh, std::size_t, char**)
	{
		debug.EnableVofa(Enable);
		PrintVofaStatus(sh, debug.ReadVofaStatus());
		return 0;
	}

	static int VofaStatus(Debug& debug, const shell* sh, std::size_t, char**)
	{
		PrintVofaStatus(sh, debug.ReadVofaStatus());
		return 0;
	}

	static int VofaChannels(Debug&, const shell* sh, std::size_t, char**)
	{
		unsigned index = 0;
		for (const auto& channel : Debug::VofaChannels())
		{
			shell_print(sh, "%2u %s %s", index++, channel.Name, channel.Unit);
		}
		return 0;
	}

	static int VofaDecimation(Debug& debug, const shell* sh, std::size_t, char** argv)
	{
		int error = 0;
		const auto value = shell_strtol(argv[1], 10, &error);
		if (error || !std::in_range<unsigned>(value) || !debug.SetVofaDecimation(static_cast<unsigned>(value)))
		{
			shell_error(sh, "Expected a decimation between 1 and %u", Debug::MAX_VOFA_DECIMATION);
			return -EINVAL;
		}
		PrintVofaStatus(sh, debug.ReadVofaStatus());
		return 0;
	}
#endif // CONFIG_BREEZE_MODULE_GIMBAL_VOFA
};
} // namespace detail

namespace
{
using detail::ShellCommands;

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TUNING
SHELL_STATIC_SUBCMD_SET_CREATE(
    param_commands,
    SHELL_CMD_ARG(get, NULL, "Read <axis> <mode> <loop>.", WithTarget<ShellCommands::ParamGet>, 4, 0),
    SHELL_CMD_ARG(list, NULL, "List all PID groups and values.", WithTarget<ShellCommands::ParamList>, 1, 0),
    SHELL_CMD_ARG(set, NULL, "Set <axis> <mode> <loop> <key=value> [...].", WithTarget<ShellCommands::ParamSet>,
                  5, FIELDS.size() - 1),
    SHELL_CMD_ARG(restore, NULL, "Restore all or <axis> <mode> <loop>.", WithTarget<ShellCommands::ParamRestore>, 2, 2),
    SHELL_SUBCMD_SET_END
);
constexpr const shell_cmd_entry* PARAM_COMMANDS = &param_commands;
#else
constexpr const shell_cmd_entry* PARAM_COMMANDS = nullptr;
#endif

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT
SHELL_STATIC_SUBCMD_SET_CREATE(
    test_commands,
    SHELL_CMD_ARG(status, NULL, "Show requested and last used test inputs.", WithTarget<ShellCommands::TestStatus>, 1, 0),
    SHELL_CMD_ARG(set, NULL, "Set <axis> <angle|speed> <value> [<axis> <angle|speed> <value>].",
                  WithTarget<ShellCommands::TestSet>, 4, 3),
    SHELL_CMD_ARG(release, NULL, "Release <yaw|pitch|all>.", WithTarget<ShellCommands::TestRelease>, 2, 0),
    SHELL_SUBCMD_SET_END
);
constexpr const shell_cmd_entry* TEST_COMMANDS = &test_commands;
#else
constexpr const shell_cmd_entry* TEST_COMMANDS = nullptr;
#endif

#ifdef CONFIG_BREEZE_MODULE_GIMBAL_VOFA
SHELL_STATIC_SUBCMD_SET_CREATE(
    vofa_commands,
    SHELL_CMD_ARG(start, NULL, "Start VOFA+ streaming.", WithTarget<ShellCommands::VofaEnable<true>>, 1, 0),
    SHELL_CMD_ARG(stop, NULL, "Stop VOFA+ streaming.", WithTarget<ShellCommands::VofaEnable<false>>, 1, 0),
    SHELL_CMD_ARG(status, NULL, "Show VOFA+ stream counters.", WithTarget<ShellCommands::VofaStatus>, 1, 0),
    SHELL_CMD_ARG(channels, NULL, "List JustFloat fields in wire order.", WithTarget<ShellCommands::VofaChannels>, 1, 0),
    SHELL_CMD_ARG(decimation, NULL, "Output every <n> updates.", WithTarget<ShellCommands::VofaDecimation>, 2, 0),
    SHELL_SUBCMD_SET_END
);
constexpr const shell_cmd_entry* VOFA_COMMANDS = &vofa_commands;
#else
constexpr const shell_cmd_entry* VOFA_COMMANDS = nullptr;
#endif

SHELL_STATIC_SUBCMD_SET_CREATE(
    gimbal_commands,
    SHELL_CMD_ARG(status, NULL, "Show camera gimbal status.", WithTarget<ShellCommands::Status>, 1, 0),
    SHELL_COND_CMD(CONFIG_BREEZE_MODULE_GIMBAL_TUNING, param, PARAM_COMMANDS, "Runtime PID parameters.", NULL),
    SHELL_COND_CMD(CONFIG_BREEZE_MODULE_GIMBAL_TEST_INPUT, test, TEST_COMMANDS, "Camera test inputs.", NULL),
    SHELL_COND_CMD(CONFIG_BREEZE_MODULE_GIMBAL_VOFA, vofa, VOFA_COMMANDS, "VOFA+ observation.", NULL),
    SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(gimbal, &gimbal_commands, "Camera gimbal diagnostics", NULL);
} // namespace
} // namespace breeze::gimbal
