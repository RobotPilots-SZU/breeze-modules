#include "frame.hpp"
#include "service.hpp"
#include "transport.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <pb_decode.h>
#include <pb_encode.h>
#include <robotpilots/proto/tuning/tuning.pb.h>
#include <zephyr/kernel.h>

namespace breeze::tuning::detail
{
namespace
{

constexpr std::uint32_t PROTOCOL_VERSION = 1U;
constexpr std::size_t MAX_FRAME_PAYLOAD = CONFIG_BREEZE_MODULE_TUNING_PROTO_MAX_FRAME_PAYLOAD;
constexpr std::size_t MAX_STREAMS = CONFIG_BREEZE_MODULE_TUNING_PROTO_MAX_STREAMS;
constexpr std::uint32_t MIN_PERIOD_MS = CONFIG_BREEZE_MODULE_TUNING_PROTO_MIN_PERIOD_MS;
constexpr std::uint32_t POLL_INTERVAL_MS = CONFIG_BREEZE_MODULE_TUNING_PROTO_POLL_INTERVAL_MS;
constexpr std::size_t STACK_SIZE = CONFIG_BREEZE_MODULE_TUNING_PROTO_STACK_SIZE;

using PbPropertyType = robotpilots_proto_tuning_PropertyType;
using PbStatusCode = robotpilots_proto_tuning_StatusCode;
using PbPropertyValue = robotpilots_proto_tuning_PropertyValue;
using PbPropertyRef = robotpilots_proto_tuning_PropertyRef;
using PbTuningRequest = robotpilots_proto_tuning_TuningRequest;
using PbTuningResponse = robotpilots_proto_tuning_TuningResponse;
using PbTuningMessage = robotpilots_proto_tuning_TuningMessage;

constexpr std::size_t LIST_INSTANCES_PAGE_MAX =
    sizeof(robotpilots_proto_tuning_ListInstancesResponse::instances) /
    sizeof(robotpilots_proto_tuning_ListInstancesResponse::instances[0]);
constexpr std::size_t LIST_PROPERTIES_PAGE_MAX =
    sizeof(robotpilots_proto_tuning_ListPropertiesResponse::properties) /
    sizeof(robotpilots_proto_tuning_ListPropertiesResponse::properties[0]);
constexpr std::size_t LIST_STREAMS_PAGE_MAX =
    sizeof(robotpilots_proto_tuning_ListStreamsResponse::streams) /
    sizeof(robotpilots_proto_tuning_ListStreamsResponse::streams[0]);

struct StreamEntry
{
	PbPropertyRef Ref{};
	ResolvedTarget Target{};
	std::uint32_t PeriodMs = MIN_PERIOD_MS;
	bool Enabled = false;
	std::uint32_t Seq = 0;
	std::int64_t NextSendMs = 0;
};

bool streamingEnabled = true;
std::array<std::optional<StreamEntry>, MAX_STREAMS> streams{};

PbPropertyType ToPbType(models::PropertyType type)
{
	switch (type)
	{
	case models::PropertyType::F32:
		return robotpilots_proto_tuning_PropertyType_PROPERTY_TYPE_F32;
	case models::PropertyType::I32:
		return robotpilots_proto_tuning_PropertyType_PROPERTY_TYPE_I32;
	case models::PropertyType::U32:
		return robotpilots_proto_tuning_PropertyType_PROPERTY_TYPE_U32;
	case models::PropertyType::BOOL:
		return robotpilots_proto_tuning_PropertyType_PROPERTY_TYPE_BOOL;
	case models::PropertyType::ENUM8:
		return robotpilots_proto_tuning_PropertyType_PROPERTY_TYPE_ENUM8;
	}
	return robotpilots_proto_tuning_PropertyType_PROPERTY_TYPE_UNSPECIFIED;
}

PbStatusCode ToPbStatus(int rc)
{
	switch (rc)
	{
	case 0:
		return robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
	case -ENOENT:
		return robotpilots_proto_tuning_StatusCode_STATUS_CODE_NOT_FOUND;
	case -EACCES:
		return robotpilots_proto_tuning_StatusCode_STATUS_CODE_READ_ONLY;
	case -EINVAL:
		return robotpilots_proto_tuning_StatusCode_STATUS_CODE_INVALID_ARGUMENT;
	case -ENOTSUP:
		return robotpilots_proto_tuning_StatusCode_STATUS_CODE_NOT_SUPPORTED;
	default:
		return robotpilots_proto_tuning_StatusCode_STATUS_CODE_INTERNAL_ERROR;
	}
}

void CopyCStringTrunc(char* dst, std::size_t dstSize, const char* src)
{
	if (!dst || dstSize == 0U)
	{
		return;
	}
	if (!src)
	{
		dst[0] = '\0';
		return;
	}
	const std::size_t len = std::min(std::strlen(src), dstSize - 1U);
	std::memcpy(dst, src, len);
	dst[len] = '\0';
}

bool ToPbValue(models::PropertyType type, const PropertyValue& in, PbPropertyValue& out)
{
	out = robotpilots_proto_tuning_PropertyValue_init_zero;
	switch (type)
	{
	case models::PropertyType::F32:
		if (const auto* p = std::get_if<float>(&in))
		{
			out.which_value = robotpilots_proto_tuning_PropertyValue_f32_value_tag;
			out.value.f32_value = *p;
			return true;
		}
		return false;
	case models::PropertyType::I32:
		if (const auto* p = std::get_if<std::int32_t>(&in))
		{
			out.which_value = robotpilots_proto_tuning_PropertyValue_i32_value_tag;
			out.value.i32_value = *p;
			return true;
		}
		return false;
	case models::PropertyType::U32:
		if (const auto* p = std::get_if<std::uint32_t>(&in))
		{
			out.which_value = robotpilots_proto_tuning_PropertyValue_u32_value_tag;
			out.value.u32_value = *p;
			return true;
		}
		return false;
	case models::PropertyType::BOOL:
		if (const auto* p = std::get_if<bool>(&in))
		{
			out.which_value = robotpilots_proto_tuning_PropertyValue_bool_value_tag;
			out.value.bool_value = *p;
			return true;
		}
		return false;
	case models::PropertyType::ENUM8:
		if (const auto* p = std::get_if<std::uint8_t>(&in))
		{
			out.which_value = robotpilots_proto_tuning_PropertyValue_enum8_value_tag;
			out.value.enum8_value = *p;
			return true;
		}
		return false;
	}
	return false;
}

bool FromPbValue(const PbPropertyValue& in, PropertyValue& out)
{
	switch (in.which_value)
	{
	case robotpilots_proto_tuning_PropertyValue_f32_value_tag:
		out = in.value.f32_value;
		return true;
	case robotpilots_proto_tuning_PropertyValue_i32_value_tag:
		out = in.value.i32_value;
		return true;
	case robotpilots_proto_tuning_PropertyValue_u32_value_tag:
		out = in.value.u32_value;
		return true;
	case robotpilots_proto_tuning_PropertyValue_bool_value_tag:
		out = in.value.bool_value;
		return true;
	case robotpilots_proto_tuning_PropertyValue_enum8_value_tag:
		if (in.value.enum8_value > 0xFFU)
		{
			return false;
		}
		out = static_cast<std::uint8_t>(in.value.enum8_value);
		return true;
	default:
		return false;
	}
}

void SendMessage(
    ITransport& transport,
    const PbTuningMessage& msg,
    std::span<std::uint8_t> payloadBuf,
    std::span<std::uint8_t> frameBuf
)
{
	pb_ostream_t stream = pb_ostream_from_buffer(payloadBuf.data(), payloadBuf.size());
	if (!pb_encode(&stream, robotpilots_proto_tuning_TuningMessage_fields, &msg))
	{
		return;
	}
	const std::size_t frameLen = EncodeFrame(payloadBuf.first(stream.bytes_written), frameBuf);
	if (frameLen > 0U)
	{
		transport.Write(frameBuf.first(frameLen));
	}
}

void HandleHello(PbTuningResponse& resp)
{
	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
	resp.which_payload = robotpilots_proto_tuning_TuningResponse_hello_tag;
	auto& hello = resp.payload.hello;
	hello.protocol_version = PROTOCOL_VERSION;
	hello.instance_count = static_cast<std::uint32_t>(GetInstanceCount());
	hello.max_streams = static_cast<std::uint32_t>(MAX_STREAMS);
	hello.min_stream_period_ms = MIN_PERIOD_MS;
	hello.max_frame_payload_bytes = static_cast<std::uint32_t>(MAX_FRAME_PAYLOAD);
}

void HandleListInstances(const robotpilots_proto_tuning_ListInstancesRequest& req, PbTuningResponse& resp)
{
	const std::size_t total = GetInstanceCount();
	const std::size_t offset = req.offset;
	const std::size_t reqLimit = req.limit == 0U ? LIST_INSTANCES_PAGE_MAX : static_cast<std::size_t>(req.limit);
	const std::size_t limit = std::min(reqLimit, LIST_INSTANCES_PAGE_MAX);

	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
	resp.which_payload = robotpilots_proto_tuning_TuningResponse_list_instances_tag;
	auto& out = resp.payload.list_instances;
	out.total = static_cast<std::uint32_t>(total);
	out.instances_count = 0;

	if (offset >= total)
	{
		return;
	}

	const std::size_t end = std::min(total, offset + limit);
	for (std::size_t i = offset; i < end; ++i)
	{
		models::InstanceDescriptor inst{};
		if (!GetInstanceById(i, inst))
		{
			break;
		}
		auto& item = out.instances[out.instances_count++];
		item.instance_id = static_cast<std::uint32_t>(i);
		CopyCStringTrunc(item.name, sizeof(item.name), inst.Name);
		item.property_count = static_cast<std::uint32_t>(inst.Props.size());
	}
}

void HandleListProperties(const robotpilots_proto_tuning_ListPropertiesRequest& req, PbTuningResponse& resp)
{
	models::InstanceDescriptor inst{};
	if (!GetInstanceById(req.instance_id, inst))
	{
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_NOT_FOUND;
		return;
	}

	const std::size_t total = inst.Props.size();
	const std::size_t offset = req.offset;
	const std::size_t reqLimit = req.limit == 0U ? LIST_PROPERTIES_PAGE_MAX : static_cast<std::size_t>(req.limit);
	const std::size_t limit = std::min(reqLimit, LIST_PROPERTIES_PAGE_MAX);

	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
	resp.which_payload = robotpilots_proto_tuning_TuningResponse_list_properties_tag;
	auto& out = resp.payload.list_properties;
	out.total = static_cast<std::uint32_t>(total);
	out.properties_count = 0;

	if (offset >= total)
	{
		return;
	}

	const std::size_t end = std::min(total, offset + limit);
	for (std::size_t i = offset; i < end; ++i)
	{
		const auto& prop = inst.Props[i];
		auto& item = out.properties[out.properties_count++];
		item.property_id = static_cast<std::uint32_t>(i);
		CopyCStringTrunc(item.name, sizeof(item.name), prop.Name);
		item.type = ToPbType(prop.Type);
		item.read_only = prop.ReadOnly;
	}
}

void HandleGetProperty(const robotpilots_proto_tuning_GetPropertyRequest& req, PbTuningResponse& resp)
{
	if (!req.has_target)
	{
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_INVALID_ARGUMENT;
		return;
	}

	models::PropertyType type{};
	PropertyValue value{};
	const int rc = GetPropertyById(req.target.instance_id, req.target.property_id, type, value);
	if (rc != 0)
	{
		resp.status = ToPbStatus(rc);
		return;
	}

	PbPropertyValue pbValue{};
	if (!ToPbValue(type, value, pbValue))
	{
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_INTERNAL_ERROR;
		return;
	}

	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
	resp.which_payload = robotpilots_proto_tuning_TuningResponse_get_property_tag;
	auto& out = resp.payload.get_property;
	out.has_target = true;
	out.target = req.target;
	out.type = ToPbType(type);
	out.has_value = true;
	out.value = pbValue;
}

void HandleSetProperty(const robotpilots_proto_tuning_SetPropertyRequest& req, PbTuningResponse& resp)
{
	if (!req.has_target || !req.has_value)
	{
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_INVALID_ARGUMENT;
		return;
	}

	PropertyValue value{};
	if (!FromPbValue(req.value, value))
	{
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_INVALID_ARGUMENT;
		return;
	}

	const int rc = SetPropertyById(req.target.instance_id, req.target.property_id, value);
	if (rc != 0)
	{
		if (rc == -EINVAL)
		{
			resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_TYPE_MISMATCH;
		}
		else
		{
			resp.status = ToPbStatus(rc);
		}
		return;
	}

	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
	resp.which_payload = robotpilots_proto_tuning_TuningResponse_set_property_tag;
	resp.payload.set_property.has_target = true;
	resp.payload.set_property.target = req.target;
}

void HandleSetStream(const robotpilots_proto_tuning_SetStreamRequest& req, PbTuningResponse& resp)
{
	if (!req.has_config || !req.config.has_target || req.config.stream_id >= MAX_STREAMS)
	{
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_INVALID_ARGUMENT;
		return;
	}

	ResolvedTarget target{};
	const int rc = ResolveTargetById(req.config.target.instance_id, req.config.target.property_id, target);
	if (rc != 0)
	{
		resp.status = ToPbStatus(rc);
		return;
	}

	streams[req.config.stream_id] = StreamEntry{
	    .Ref = req.config.target,
	    .Target = target,
	    .PeriodMs = std::max(req.config.period_ms, MIN_PERIOD_MS),
	    .Enabled = req.config.enabled,
	    .Seq = 0,
	    .NextSendMs = k_uptime_get(),
	};
	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
}

void HandleRemoveStream(const robotpilots_proto_tuning_RemoveStreamRequest& req, PbTuningResponse& resp)
{
	if (req.clear_all)
	{
		for (auto& entry : streams)
		{
			entry.reset();
		}
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
		return;
	}

	if (req.stream_id >= MAX_STREAMS)
	{
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_INVALID_ARGUMENT;
		return;
	}
	if (!streams[req.stream_id].has_value())
	{
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_NOT_FOUND;
		return;
	}
	streams[req.stream_id].reset();
	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
}

void HandleSetStreamingEnabled(const robotpilots_proto_tuning_SetStreamingEnabledRequest& req, PbTuningResponse& resp)
{
	streamingEnabled = req.enabled;
	if (streamingEnabled)
	{
		const std::int64_t nowMs = k_uptime_get();
		for (auto& entry : streams)
		{
			if (entry.has_value())
			{
				entry->NextSendMs = nowMs;
			}
		}
	}
	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
}

void HandleListStreams(const robotpilots_proto_tuning_ListStreamsRequest& req, PbTuningResponse& resp)
{
	std::size_t total = 0;
	for (const auto& entry : streams)
	{
		if (entry.has_value())
		{
			++total;
		}
	}

	const std::size_t offset = req.offset;
	const std::size_t reqLimit = req.limit == 0U ? LIST_STREAMS_PAGE_MAX : static_cast<std::size_t>(req.limit);
	const std::size_t limit = std::min(reqLimit, LIST_STREAMS_PAGE_MAX);

	resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_OK;
	resp.which_payload = robotpilots_proto_tuning_TuningResponse_list_streams_tag;
	auto& out = resp.payload.list_streams;
	out.streaming_enabled = streamingEnabled;
	out.total = static_cast<std::uint32_t>(total);
	out.streams_count = 0;

	if (offset >= total)
	{
		return;
	}

	std::size_t seen = 0;
	for (std::size_t i = 0; i < MAX_STREAMS && out.streams_count < limit; ++i)
	{
		if (!streams[i].has_value())
		{
			continue;
		}
		if (seen++ < offset)
		{
			continue;
		}
		const auto& entry = *streams[i];
		auto& item = out.streams[out.streams_count++];
		item.stream_id = static_cast<std::uint32_t>(i);
		item.has_target = true;
		item.target = entry.Ref;
		item.period_ms = entry.PeriodMs;
		item.enabled = entry.Enabled;
	}
}

void HandleRequest(
    const PbTuningRequest& req,
    ITransport& transport,
    std::span<std::uint8_t> payloadBuf,
    std::span<std::uint8_t> frameBuf
)
{
	PbTuningMessage msg = robotpilots_proto_tuning_TuningMessage_init_zero;
	msg.which_kind = robotpilots_proto_tuning_TuningMessage_response_tag;
	auto& resp = msg.kind.response;
	resp.request_id = req.request_id;

	switch (req.which_payload)
	{
	case robotpilots_proto_tuning_TuningRequest_hello_tag:
		HandleHello(resp);
		break;
	case robotpilots_proto_tuning_TuningRequest_list_instances_tag:
		HandleListInstances(req.payload.list_instances, resp);
		break;
	case robotpilots_proto_tuning_TuningRequest_list_properties_tag:
		HandleListProperties(req.payload.list_properties, resp);
		break;
	case robotpilots_proto_tuning_TuningRequest_get_property_tag:
		HandleGetProperty(req.payload.get_property, resp);
		break;
	case robotpilots_proto_tuning_TuningRequest_set_property_tag:
		HandleSetProperty(req.payload.set_property, resp);
		break;
	case robotpilots_proto_tuning_TuningRequest_set_stream_tag:
		HandleSetStream(req.payload.set_stream, resp);
		break;
	case robotpilots_proto_tuning_TuningRequest_remove_stream_tag:
		HandleRemoveStream(req.payload.remove_stream, resp);
		break;
	case robotpilots_proto_tuning_TuningRequest_set_streaming_enabled_tag:
		HandleSetStreamingEnabled(req.payload.set_streaming_enabled, resp);
		break;
	case robotpilots_proto_tuning_TuningRequest_list_streams_tag:
		HandleListStreams(req.payload.list_streams, resp);
		break;
	default:
		resp.status = robotpilots_proto_tuning_StatusCode_STATUS_CODE_INVALID_ARGUMENT;
		break;
	}

	SendMessage(transport, msg, payloadBuf, frameBuf);
}

void MaybeSendStreams(
    ITransport& transport,
    std::span<std::uint8_t> payloadBuf,
    std::span<std::uint8_t> frameBuf
)
{
	if (!streamingEnabled)
	{
		return;
	}

	const std::int64_t nowMs = k_uptime_get();
	for (std::size_t i = 0; i < MAX_STREAMS; ++i)
	{
		if (!streams[i].has_value())
		{
			continue;
		}
		auto& entry = *streams[i];
		if (!entry.Enabled || nowMs < entry.NextSendMs)
		{
			continue;
		}
		entry.NextSendMs = nowMs + static_cast<std::int64_t>(entry.PeriodMs);

		PropertyValue rawVal{};
		if (!ReadProperty(entry.Target, rawVal))
		{
			continue;
		}
		PbPropertyValue pbVal{};
		if (!ToPbValue(entry.Target.Prop->Type, rawVal, pbVal))
		{
			continue;
		}

		PbTuningMessage msg = robotpilots_proto_tuning_TuningMessage_init_zero;
		msg.which_kind = robotpilots_proto_tuning_TuningMessage_stream_data_tag;
		auto& data = msg.kind.stream_data;
		data.stream_id = static_cast<std::uint32_t>(i);
		data.seq = entry.Seq++;
		data.timestamp_ms = static_cast<std::uint32_t>(nowMs);
		data.has_value = true;
		data.value = pbVal;
		SendMessage(transport, msg, payloadBuf, frameBuf);
	}
}

void ProtoServiceThread(void*, void*, void*)
{
	auto* transport = GetProtoTransport();
	if (!transport || !transport->Init())
	{
		return;
	}

	std::array<std::uint8_t, MAX_FRAME_PAYLOAD> rxPayload{};
	std::array<std::uint8_t, MAX_FRAME_PAYLOAD> txPayload{};
	std::array<std::uint8_t, MAX_FRAME_PAYLOAD + FRAME_OVERHEAD_SIZE> txFrame{};
	std::array<std::uint8_t, 64> rxChunk{};
	FrameDecoder decoder(rxPayload);

	while (true)
	{
		const std::size_t readLen = transport->Read(rxChunk);
		for (std::size_t i = 0; i < readLen; ++i)
		{
			if (!decoder.PushByte(rxChunk[i]))
			{
				continue;
			}
			const auto payload = decoder.Payload();
			PbTuningRequest req = robotpilots_proto_tuning_TuningRequest_init_zero;
			pb_istream_t stream = pb_istream_from_buffer(payload.data(), payload.size());
			if (pb_decode(&stream, robotpilots_proto_tuning_TuningRequest_fields, &req))
			{
				HandleRequest(req, *transport, txPayload, txFrame);
			}
		}

		MaybeSendStreams(*transport, txPayload, txFrame);

		if (readLen == 0U)
		{
			k_sleep(K_MSEC(POLL_INTERVAL_MS));
		}
	}
}

K_THREAD_DEFINE(
    tuning_proto,
    STACK_SIZE,
    ProtoServiceThread,
    nullptr,
    nullptr,
    nullptr,
    K_LOWEST_APPLICATION_THREAD_PRIO,
    0,
    0
);

} // namespace
} // namespace breeze::tuning::detail
