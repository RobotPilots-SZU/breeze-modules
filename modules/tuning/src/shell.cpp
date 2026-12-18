#include "service.hpp"
#include "vofa.hpp"

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string_view>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util_macro.h>

namespace breeze::tuning::detail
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
		shell_error(sh, "Unknown instance or property");
		break;
	case -ENOTSUP:
		shell_error(sh, "Operation not supported");
		break;
	case -EINVAL:
		shell_error(sh, "Invalid arguments");
		break;
	case -ENODEV:
		shell_error(sh, "No transport backend enabled");
		break;
	case -EIO:
		shell_error(sh, "Transport init failed");
		break;
	default:
		shell_error(sh, "Command failed (%d)", rc);
		break;
	}
	return rc;
}

bool SplitTarget(std::string_view path, std::string_view& outInst, std::string_view& outProp)
{
	const auto dot = path.find('.');
	if (dot == std::string_view::npos || dot == 0 || dot + 1 >= path.size())
	{
		return false;
	}
	outInst = path.substr(0, dot);
	outProp = path.substr(dot + 1);
	return true;
}

void PrintValue(const shell* sh, std::string_view path, models::PropertyType type, const PropertyValue& val)
{
	const int pathLen = static_cast<int>(path.size());
	const char* pathPtr = path.data();
	switch (type)
	{
	case models::PropertyType::F32:
		shell_print(sh, "%.*s = %.9g", pathLen, pathPtr, static_cast<double>(std::get<float>(val)));
		break;
	case models::PropertyType::I32:
		shell_print(sh, "%.*s = %ld", pathLen, pathPtr, static_cast<long>(std::get<std::int32_t>(val)));
		break;
	case models::PropertyType::U32:
		shell_print(sh, "%.*s = %lu", pathLen, pathPtr, static_cast<unsigned long>(std::get<std::uint32_t>(val)));
		break;
	case models::PropertyType::BOOL:
		shell_print(sh, "%.*s = %s", pathLen, pathPtr, std::get<bool>(val) ? "true" : "false");
		break;
	case models::PropertyType::ENUM8:
		shell_print(sh, "%.*s = %u", pathLen, pathPtr, static_cast<unsigned>(std::get<std::uint8_t>(val)));
		break;
	}
}

bool ParseUnsigned(const char* text, unsigned long& out)
{
	if (!text || !*text || text[0] == '-')
	{
		return false;
	}
	char* end = nullptr;
	errno = 0;
	const unsigned long v = std::strtoul(text, &end, 0);
	if (errno != 0 || end == text || *end != '\0')
	{
		return false;
	}
	out = v;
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
		unsigned long v = 0;
		if (!ParseUnsigned(text, v) || v > std::numeric_limits<std::uint32_t>::max())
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
		unsigned long v = 0;
		if (!ParseUnsigned(text, v) || v > std::numeric_limits<std::uint8_t>::max())
		{
			return false;
		}
		out = static_cast<std::uint8_t>(v);
		return true;
	}
	}
	return false;
}

int CmdGet(const shell* sh, std::size_t, char** argv)
{
	std::string_view instName;
	std::string_view propName;
	if (!SplitTarget(argv[1], instName, propName))
	{
		return Result(sh, -EINVAL);
	}

	models::PropertyType type{};
	PropertyValue val{};
	const int rc = GetProperty(instName, propName, type, val);
	if (rc != 0)
	{
		return Result(sh, rc);
	}
	PrintValue(sh, argv[1], type, val);
	return 0;
}

int CmdSet(const shell* sh, std::size_t, char** argv)
{
	std::string_view instName;
	std::string_view propName;
	if (!SplitTarget(argv[1], instName, propName))
	{
		return Result(sh, -EINVAL);
	}

	models::PropertyType type{};
	const int rc = FindPropertyType(instName, propName, type);
	if (rc != 0)
	{
		return Result(sh, rc);
	}

	PropertyValue val{};
	if (!ParseValueForType(argv[2], type, val))
	{
		return Result(sh, -EINVAL);
	}
	return Result(sh, SetProperty(instName, propName, val));
}

int CmdLs(const shell* sh, std::size_t argc, char** argv)
{
	if (argc == 1)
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
			    shell_print(c->Sh, "%s (%zu)", inst.Name, inst.Props.size());
		    },
		    &ctx
		);

		if (ctx.Count == 0)
		{
			shell_print(sh, "(none)");
		}
		return 0;
	}

	models::InstanceDescriptor inst{};
	if (!FindInstance(argv[1], inst))
	{
		return Result(sh, -ENOENT);
	}
	for (const auto& prop : inst.Props)
	{
		shell_print(sh, "%s (%s%s)", prop.Name, TypeName(prop.Type), prop.ReadOnly ? ", ro" : "");
	}
	return 0;
}

#ifdef CONFIG_BREEZE_MODULE_TUNING_VOFA
int CmdIns(const shell* sh, std::size_t argc, char** argv)
{
	const std::string_view first = argv[1];
	if (argc == 2)
	{
		if (first == "on")
		{
			return Result(sh, SetInspectEnabled(true));
		}
		if (first == "off")
		{
			return Result(sh, SetInspectEnabled(false));
		}
		if (first == "-")
		{
			ClearInspectChannels();
			return 0;
		}
		return Result(sh, -EINVAL);
	}

	unsigned long channel = 0;
	if (!ParseUnsigned(argv[1], channel))
	{
		return Result(sh, -EINVAL);
	}
	const std::string_view target = argv[2];
	if (target == "-")
	{
		return Result(sh, UnbindInspectChannel(static_cast<std::size_t>(channel)));
	}
	return Result(sh, BindInspectChannel(static_cast<std::size_t>(channel), target));
}
#endif

// NOLINTBEGIN(bugprone-branch-clone)
SHELL_STATIC_SUBCMD_SET_CREATE(
    tuneCommands,
    SHELL_CMD_ARG(get, NULL, "<instance>.<property>", CmdGet, 2, 0),
    SHELL_CMD_ARG(set, NULL, "<instance>.<property> <value>", CmdSet, 3, 0),
    SHELL_CMD_ARG(ls, NULL, "[<instance>]", CmdLs, 1, 1),
    IF_ENABLED(
        CONFIG_BREEZE_MODULE_TUNING_VOFA,
        (SHELL_CMD_ARG(ins, NULL, "on | off | - | <ch> <inst>.<prop> | <ch> -", CmdIns, 2, 1),)
    )
    SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(tune, &tuneCommands, "Breeze tuning", NULL);
// NOLINTEND(bugprone-branch-clone)

} // namespace
} // namespace breeze::tuning::detail
