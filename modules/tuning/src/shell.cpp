#include "service.hpp"
#include "vofa.hpp"

#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string_view>
#include <zephyr/shell/shell.h>

namespace breeze::tuning::detail
{
namespace
{

int PrintResult(const shell* sh, int rc)
{
	switch (rc)
	{
	case 0:
		break;
	case -ENOENT:
		shell_error(sh, "Unknown tuning instance or property");
		break;
	case -ENOTSUP:
		shell_error(sh, "Operation not supported by property");
		break;
	case -EINVAL:
		shell_error(sh, "Invalid arguments");
		break;
	case -ENODEV:
		shell_error(sh, "No tuning transport backend enabled");
		break;
	case -EIO:
		shell_error(sh, "Failed to initialize tuning transport backend");
		break;
	default:
		shell_error(sh, "Tuning command failed (%d)", rc);
		break;
	}
	return rc;
}

void PrintValue(const shell* sh, std::string_view name, models::PropertyType type, const PropertyValue& val)
{
	const int nameLen = static_cast<int>(name.size());
	const char* namePtr = name.data();
	switch (type)
	{
	case models::PropertyType::F32:
		shell_print(sh, "  %.*s (f32) = %.9g", nameLen, namePtr, static_cast<double>(std::get<float>(val)));
		break;
	case models::PropertyType::I32:
		shell_print(sh, "  %.*s (i32) = %ld", nameLen, namePtr, static_cast<long>(std::get<std::int32_t>(val)));
		break;
	case models::PropertyType::U32:
		shell_print(sh, "  %.*s (u32) = %lu", nameLen, namePtr, static_cast<unsigned long>(std::get<std::uint32_t>(val)));
		break;
	case models::PropertyType::BOOL:
		shell_print(sh, "  %.*s (bool) = %s", nameLen, namePtr, std::get<bool>(val) ? "true" : "false");
		break;
	case models::PropertyType::ENUM8:
		shell_print(sh, "  %.*s (enum8) = %u", nameLen, namePtr, static_cast<unsigned>(std::get<std::uint8_t>(val)));
		break;
	}
}

bool ParseTargetArgs(
    std::string_view arg1,
    const char* arg2,
    std::string_view& outInst,
    std::string_view& outProp
)
{
	const auto dot = arg1.find('.');
	if (dot != std::string_view::npos)
	{
		if (dot == 0 || dot + 1 >= arg1.size() || arg2 != nullptr)
		{
			return false;
		}
		outInst = arg1.substr(0, dot);
		outProp = arg1.substr(dot + 1);
		return true;
	}
	if (!arg2 || !*arg2)
	{
		return false;
	}
	outInst = arg1;
	outProp = arg2;
	return true;
}

bool ParseValueForType(const char* text, models::PropertyType type, PropertyValue& out)
{
	if (!text || !*text)
	{
		return false;
	}

	switch (type)
	{
	case models::PropertyType::F32:
	{
		char* end = nullptr;
		const float v = std::strtof(text, &end);
		if (end == text || *end != '\0' || !std::isfinite(v))
		{
			return false;
		}
		out = v;
		return true;
	}
	case models::PropertyType::I32:
	{
		char* end = nullptr;
		errno = 0;
		const long v = std::strtol(text, &end, 0);
		if (errno != 0 || end == text || *end != '\0' || v < std::numeric_limits<std::int32_t>::min() ||
		    v > std::numeric_limits<std::int32_t>::max())
		{
			return false;
		}
		out = static_cast<std::int32_t>(v);
		return true;
	}
	case models::PropertyType::U32:
	{
		if (text[0] == '-')
		{
			return false;
		}
		char* end = nullptr;
		errno = 0;
		const unsigned long v = std::strtoul(text, &end, 0);
		if (errno != 0 || end == text || *end != '\0' || v > std::numeric_limits<std::uint32_t>::max())
		{
			return false;
		}
		out = static_cast<std::uint32_t>(v);
		return true;
	}
	case models::PropertyType::BOOL:
	{
		const std::string_view sv{text};
		if (sv == "true" || sv == "1" || sv == "on")
		{
			out = true;
			return true;
		}
		if (sv == "false" || sv == "0" || sv == "off")
		{
			out = false;
			return true;
		}
		return false;
	}
	case models::PropertyType::ENUM8:
	{
		if (text[0] == '-')
		{
			return false;
		}
		char* end = nullptr;
		errno = 0;
		const unsigned long v = std::strtoul(text, &end, 0);
		if (errno != 0 || end == text || *end != '\0' || v > std::numeric_limits<std::uint8_t>::max())
		{
			return false;
		}
		out = static_cast<std::uint8_t>(v);
		return true;
	}
	}
	return false;
}

int CmdList(const shell* sh, std::size_t, char**)
{
	struct Context
	{
		const shell* Sh;
		std::size_t Count;
	} ctx{sh, 0};

	VisitInstances(
	    [](const models::InstanceDescriptor& inst, void* raw) {
		    auto* c = static_cast<Context*>(raw);
		    ++c->Count;
		    shell_print(c->Sh, "%s (%zu props):", inst.Name, inst.Props.size());
		    for (const auto& prop : inst.Props)
		    {
			    shell_print(c->Sh, "  %s (%s)", prop.Name, TypeName(prop.Type));
		    }
	    },
	    &ctx
	);

	if (ctx.Count == 0)
	{
		shell_print(sh, "No tuning instances registered");
	}
	return 0;
}

int CmdGet(const shell* sh, std::size_t argc, char** argv)
{
	if (argc == 2 && std::string_view{argv[1]}.find('.') == std::string_view::npos)
	{
		models::InstanceDescriptor inst{};
		if (!FindInstance(argv[1], inst))
		{
			return PrintResult(sh, -ENOENT);
		}
		shell_print(sh, "%s:", inst.Name);
		for (const auto& prop : inst.Props)
		{
			PropertyValue val{};
			if (ReadProperty(inst, prop, val))
			{
				PrintValue(sh, prop.Name, prop.Type, val);
			}
			else
			{
				shell_print(sh, "  %s (%s) = <unreadable>", prop.Name, TypeName(prop.Type));
			}
		}
		return 0;
	}

	std::string_view instName;
	std::string_view propName;
	if (!ParseTargetArgs(argv[1], argc == 3 ? argv[2] : nullptr, instName, propName))
	{
		return PrintResult(sh, -EINVAL);
	}

	models::PropertyType type{};
	PropertyValue val{};
	const int rc = GetProperty(instName, propName, type, val);
	if (rc != 0)
	{
		return PrintResult(sh, rc);
	}
	PrintValue(sh, propName, type, val);
	return 0;
}

int CmdSet(const shell* sh, std::size_t argc, char** argv)
{
	std::string_view instName;
	std::string_view propName;
	const char* valueText = nullptr;

	if (argc == 3)
	{
		if (!ParseTargetArgs(argv[1], nullptr, instName, propName))
		{
			return PrintResult(sh, -EINVAL);
		}
		valueText = argv[2];
	}
	else if (argc == 4)
	{
		if (!ParseTargetArgs(argv[1], argv[2], instName, propName))
		{
			return PrintResult(sh, -EINVAL);
		}
		valueText = argv[3];
	}
	else
	{
		return PrintResult(sh, -EINVAL);
	}

	models::PropertyType type{};
	int rc = FindPropertyType(instName, propName, type);
	if (rc != 0)
	{
		return PrintResult(sh, rc);
	}

	PropertyValue val{};
	if (!ParseValueForType(valueText, type, val))
	{
		return PrintResult(sh, -EINVAL);
	}
	return PrintResult(sh, SetProperty(instName, propName, val));
}

int CmdInspectStart(const shell* sh, std::size_t argc, char** argv)
{
	if (argc < 2)
	{
		return PrintResult(sh, -EINVAL);
	}
#ifdef CONFIG_BREEZE_MODULE_TUNING_VOFA
	constexpr std::size_t MAX_TARGETS = CONFIG_BREEZE_MODULE_TUNING_VOFA_MAX_CHANNELS;
	if (argc - 1 > MAX_TARGETS)
	{
		shell_error(sh, "Too many channels (max %zu)", MAX_TARGETS);
		return -EINVAL;
	}
	std::array<std::string_view, MAX_TARGETS> targets{};
	for (std::size_t i = 1; i < argc; ++i)
	{
		targets[i - 1] = argv[i];
	}
	return PrintResult(sh, StartInspect(std::span<const std::string_view>{targets.data(), argc - 1}));
#else
	return PrintResult(sh, -ENOTSUP);
#endif
}

int CmdInspectStop(const shell* sh, std::size_t, char**)
{
	StopInspect();
	shell_print(sh, "Inspect stopped");
	return 0;
}

int CmdInspectStatus(const shell* sh, std::size_t, char**)
{
	InspectStatus status{};
	GetInspectStatus(status);
	shell_print(
	    sh, "inspect: %s transport=%s period=%u ms channels=%zu", status.Active ? "on" : "off", status.TransportName,
	    static_cast<unsigned>(status.PeriodMs), status.ChannelCount
	);
#ifdef CONFIG_BREEZE_MODULE_TUNING_VOFA
	for (std::size_t i = 0; i < status.ChannelCount; ++i)
	{
		shell_print(sh, "  [%zu] %s.%s", i, status.Channels[i].InstanceName, status.Channels[i].PropertyName);
	}
#endif
	return 0;
}

//NOLINTBEGIN(bugprone-branch-clone)

SHELL_STATIC_SUBCMD_SET_CREATE(
    inspectSubcmds,
    SHELL_CMD_ARG(start, NULL, "Start VOFA+ inspect: start <inst.prop> [...]", CmdInspectStart, 2, 16),
    SHELL_CMD_ARG(stop, NULL, "Stop VOFA+ inspect", CmdInspectStop, 1, 0),
    SHELL_CMD_ARG(status, NULL, "Show VOFA+ inspect status", CmdInspectStatus, 1, 0),
    SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(
    tuningSubcmds,
    SHELL_CMD_ARG(list, NULL, "List registered tuning instances", CmdList, 1, 0),
    SHELL_CMD_ARG(get, NULL, "Get property: get <inst>[.<prop>] | get <inst> <prop>", CmdGet, 2, 1),
    SHELL_CMD_ARG(set, NULL, "Set property: set <inst>.<prop> <val> | set <inst> <prop> <val>", CmdSet, 3, 1),
    SHELL_CMD(inspect, &inspectSubcmds, "VOFA+ JustFloat telemetry inspect", NULL),
    SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(tuning, &tuningSubcmds, "Breeze declarative tuning service", NULL);

//NOLINTEND(bugprone-branch-clone)

} // namespace
} // namespace breeze::tuning::detail
