#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace breeze::tuning::detail
{

inline constexpr std::uint8_t FRAME_SOF0 = 0x52U; // 'R'
inline constexpr std::uint8_t FRAME_SOF1 = 0x50U; // 'P'
inline constexpr std::size_t FRAME_HEADER_SIZE = 4U; // SOF(2) + LEN(2)
inline constexpr std::size_t FRAME_CRC_SIZE = 2U;
inline constexpr std::size_t FRAME_OVERHEAD_SIZE = FRAME_HEADER_SIZE + FRAME_CRC_SIZE;

/**
 * @brief 编码一帧: SOF(0x52, 0x50) + LEN(uint16 LE) + PAYLOAD + CRC16(uint16 LE)
 * @note CRC16 复用 robotpilots::algorithm::Crc16Calculate (覆盖 LEN + PAYLOAD)
 *
 * @param payload 待发送的 protobuf 载荷
 * @param out 输出缓冲区
 * @return 实际写入字节数；缓冲不足或载荷超限时返回 0
 */
std::size_t EncodeFrame(std::span<const std::uint8_t> payload, std::span<std::uint8_t> out);

/**
 * @brief 流式帧解析器，支持粘包、拆包与丢字节后自动重同步
 */
class FrameDecoder
{
public:
	explicit FrameDecoder(std::span<std::uint8_t> payloadBuffer);

	void Reset();

	/**
	 * @brief 喂入单个字节
	 *
	 * @param byte 输入字节
	 * @return true 表示成功解出一帧并通过 CRC 校验，可通过 Payload() 读取
	 */
	bool PushByte(std::uint8_t byte);

	std::span<const std::uint8_t> Payload() const { return _payloadBuffer.first(_payloadLen); }

	std::uint32_t CrcErrorCount() const { return _crcErrors; }
	std::uint32_t LengthErrorCount() const { return _lengthErrors; }

private:
	enum class State : std::uint8_t
	{
		WaitSof0,
		WaitSof1,
		ReadLenLo,
		ReadLenHi,
		ReadPayload,
		ReadCrcLo,
		ReadCrcHi,
	};

	std::span<std::uint8_t> _payloadBuffer;
	State _state = State::WaitSof0;
	std::uint16_t _payloadLen = 0;
	std::uint16_t _payloadPos = 0;
	std::uint16_t _crcCalc = 0xFFFFU;
	std::uint16_t _crcRecv = 0;
	std::uint32_t _crcErrors = 0;
	std::uint32_t _lengthErrors = 0;
};

} // namespace breeze::tuning::detail
