#include "frame.hpp"

#include <cstring>
#include <etl/span.h>
#include <limits>
#include <robotpilots/algorithm/crc.hpp>

namespace breeze::tuning::detail
{
namespace
{

std::uint16_t UpdateCrc16(std::span<const std::uint8_t> data, std::uint16_t init = 0xFFFFU)
{
	return robotpilots::algorithm::Crc16Calculate(etl::span<const uint8_t>{data.data(), data.size()}, init);
}

} // namespace

std::size_t EncodeFrame(std::span<const std::uint8_t> payload, std::span<std::uint8_t> out)
{
	if (payload.size() > std::numeric_limits<std::uint16_t>::max())
	{
		return 0;
	}
	const std::size_t total = FRAME_OVERHEAD_SIZE + payload.size();
	if (out.size() < total)
	{
		return 0;
	}

	out[0] = FRAME_SOF0;
	out[1] = FRAME_SOF1;
	out[2] = static_cast<std::uint8_t>(payload.size() & 0xFFU);
	out[3] = static_cast<std::uint8_t>((payload.size() >> 8U) & 0xFFU);
	if (!payload.empty())
	{
		std::memcpy(out.data() + FRAME_HEADER_SIZE, payload.data(), payload.size());
	}

	const std::uint16_t crc = UpdateCrc16(out.subspan(2, 2 + payload.size()));
	const std::size_t crcOffset = FRAME_HEADER_SIZE + payload.size();
	out[crcOffset] = static_cast<std::uint8_t>(crc & 0xFFU);
	out[crcOffset + 1] = static_cast<std::uint8_t>((crc >> 8U) & 0xFFU);
	return total;
}

FrameDecoder::FrameDecoder(std::span<std::uint8_t> payloadBuffer) : _payloadBuffer(payloadBuffer) {}

void FrameDecoder::Reset()
{
	_state = State::WaitSof0;
	_payloadLen = 0;
	_payloadPos = 0;
	_crcCalc = 0xFFFFU;
	_crcRecv = 0;
}

bool FrameDecoder::PushByte(std::uint8_t byte)
{
	switch (_state)
	{
	case State::WaitSof0:
		if (byte == FRAME_SOF0)
		{
			_state = State::WaitSof1;
		}
		return false;

	case State::WaitSof1:
		if (byte == FRAME_SOF1)
		{
			_payloadLen = 0;
			_payloadPos = 0;
			_crcCalc = 0xFFFFU;
			_crcRecv = 0;
			_state = State::ReadLenLo;
		}
		else if (byte != FRAME_SOF0)
		{
			_state = State::WaitSof0;
		}
		return false;

	case State::ReadLenLo:
		_payloadLen = byte;
		_crcCalc = UpdateCrc16(std::span<const std::uint8_t>{&byte, 1}, _crcCalc);
		_state = State::ReadLenHi;
		return false;

	case State::ReadLenHi:
		_payloadLen = static_cast<std::uint16_t>(_payloadLen | (static_cast<std::uint16_t>(byte) << 8U));
		_crcCalc = UpdateCrc16(std::span<const std::uint8_t>{&byte, 1}, _crcCalc);
		if (_payloadLen > _payloadBuffer.size())
		{
			++_lengthErrors;
			_state = (byte == FRAME_SOF0) ? State::WaitSof1 : State::WaitSof0;
			return false;
		}
		_state = (_payloadLen == 0U) ? State::ReadCrcLo : State::ReadPayload;
		return false;

	case State::ReadPayload:
		_payloadBuffer[_payloadPos++] = byte;
		_crcCalc = UpdateCrc16(std::span<const std::uint8_t>{&byte, 1}, _crcCalc);
		if (_payloadPos >= _payloadLen)
		{
			_state = State::ReadCrcLo;
		}
		return false;

	case State::ReadCrcLo:
		_crcRecv = byte;
		_state = State::ReadCrcHi;
		return false;

	case State::ReadCrcHi:
		_crcRecv = static_cast<std::uint16_t>(_crcRecv | (static_cast<std::uint16_t>(byte) << 8U));
		_state = State::WaitSof0;
		if (_crcRecv == _crcCalc)
		{
			return true;
		}
		++_crcErrors;
		if (byte == FRAME_SOF0)
		{
			_state = State::WaitSof1;
		}
		return false;
	}

	_state = State::WaitSof0;
	return false;
}

} // namespace breeze::tuning::detail
