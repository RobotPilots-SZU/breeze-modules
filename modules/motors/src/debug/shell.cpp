#include "debug.hpp"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <string_view>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util_macro.h>

namespace breeze::motors::debug
{
namespace
{

int Result(const shell* sh, int rc)
{
	switch (rc)
	{
	case 0:
		break;
	case -ENOENT:
		shell_error(sh, "Unknown motor debug name");
		break;
	case -ENOTSUP:
		shell_error(sh, "Unsupported by this motor's control plan");
		break;
	case -EINVAL:
		shell_error(sh, "Invalid arguments");
		break;
	default:
		shell_error(sh, "Motor command failed (%d)", rc);
	}
	return rc;
}

bool ParseFloat(const char* text, float& value)
{
	char* end = nullptr;
	value = std::strtof(text, &end);
	return end != text && *end == '\0';
}

int CmdShow(const shell* sh, std::size_t, char** argv)
{
	Status status{};
	const int rc = Instance::GetStatus(argv[1], status);
	if (rc != 0)
	{
		return Result(sh, rc);
	}

	static constexpr const char* torque[] = {"unsupported", "native", "mit_feedforward"};
	static constexpr const char* speed[] = {"unsupported", "native", "mit_damping", "software_pid"};
	static constexpr const char* position[] = {"unsupported", "native", "mit_impedance", "via_speed"};
	shell_print(sh, "%s: app=%s vofa=%s", argv[1], status.AppEnabled ? "on" : "off", status.VofaEnabled ? "on" : "off");
	shell_print(
	    sh, "torque=%s speed=%s position=%s", torque[static_cast<std::size_t>(status.Plan.Torque)],
	    speed[static_cast<std::size_t>(status.Plan.Speed)], position[static_cast<std::size_t>(status.Plan.Position)]
	);

	const auto printPid = [sh](const char* loop, const std::optional<PidConfig>& pid) {
		if (pid)
		{
			shell_print(
			    sh, "%s: kp=%.9g ki=%.9g kd=%.9g ilim=%.9g isep=%.9g", loop, static_cast<double>(pid->Kp),
			    static_cast<double>(pid->Ki), static_cast<double>(pid->Kd), static_cast<double>(pid->IntegralLimit),
			    static_cast<double>(pid->IntegralSeparation)
			);
		}
	};
	printPid("speed", status.SpeedPid);
	printPid("position", status.PositionPid);
	return 0;
}

int CmdSet(const shell* sh, std::size_t argc, char** argv)
{
	const std::string_view loop = argv[2];
	if ((loop != "speed" && loop != "position") || (argc - 3) % 2 != 0)
	{
		return Result(sh, -EINVAL);
	}

	PidUpdate update{};
	for (std::size_t i = 3; i < argc; i += 2)
	{
		const std::string_view field = argv[i];
		float value;
		if (!ParseFloat(argv[i + 1], value))
		{
			return Result(sh, -EINVAL);
		}
		if (field == "kp")
		{
			update.Kp = value;
		}
		else if (field == "ki")
		{
			update.Ki = value;
		}
		else if (field == "kd")
		{
			update.Kd = value;
		}
		else if (field == "ilim")
		{
			update.IntegralLimit = value;
		}
		else if (field == "isep")
		{
			update.IntegralSeparation = value;
		}
		else
		{
			return Result(sh, -EINVAL);
		}
	}
	return Result(sh, Instance::SetPid(argv[1], loop == "speed" ? PidLoop::Speed : PidLoop::Position, update));
}

int CmdApp(const shell* sh, std::size_t, char** argv)
{
	const std::string_view state = argv[2];
	if (state != "on" && state != "off")
	{
		return Result(sh, -EINVAL);
	}
	return Result(sh, Instance::SetAppEnabled(argv[1], state == "on"));
}

int CmdControl(const shell* sh, std::size_t, char** argv)
{
	const std::string_view mode = argv[2];
	float value;
	if (!ParseFloat(argv[3], value) || !std::isfinite(value))
	{
		return Result(sh, -EINVAL);
	}
	if (mode == "speed")
	{
		return Result(sh, Instance::Control(argv[1], models::Rpm<float>{value}));
	}
	if (mode == "position")
	{
		return Result(sh, Instance::Control(argv[1], models::MultiTurnDegree<float>{value}));
	}
	if (mode == "torque")
	{
		return Result(sh, Instance::Control(argv[1], models::NewtonMeter<float>{value}));
	}
	return Result(sh, -EINVAL);
}

#ifdef CONFIG_BREEZE_MODULE_MOTORS_VOFA
int CmdVofa(const shell* sh, std::size_t argc, char** argv)
{
	const std::string_view action = argv[1];
	if (action == "start" && argc == 3)
	{
		return Result(sh, Instance::StartVofa(argv[2]));
	}
	if (action == "stop" && argc == 2)
	{
		StopVofa();
		return 0;
	}
	return Result(sh, -EINVAL);
}
#endif

SHELL_STATIC_SUBCMD_SET_CREATE(
    motorsCommands,
    SHELL_CMD_ARG(show, NULL, "<name>", CmdShow, 2, 0),
    SHELL_CMD_ARG(set, NULL, "<name> speed|position <kp|ki|kd|ilim|isep> <value> ...", CmdSet, 5, 8),
    SHELL_CMD_ARG(app, NULL, "<name> on|off", CmdApp, 3, 0),
    SHELL_CMD_ARG(control, NULL, "<name> speed|position|torque <rpm|deg|Nm>", CmdControl, 4, 0),
    IF_ENABLED(CONFIG_BREEZE_MODULE_MOTORS_VOFA, (SHELL_CMD_ARG(vofa, NULL, "start <name> | stop", CmdVofa, 2, 1),))
    SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(motors, &motorsCommands, "Motor debugging", NULL);

} // namespace
} // namespace breeze::motors::debug
