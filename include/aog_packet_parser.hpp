/**
 * @brief Splits one AgIO/AOG UDP datagram into its packets
 *
 * A packet is: 0x80 0x81, source, PGN, length, <length> data bytes, CRC.
 * AgIO never splits a packet across datagrams, so each datagram is parsed on its own
 * and nothing is carried over to the next one.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <numeric>
#include <span>

namespace aog_packet
{
	inline constexpr std::uint8_t START_HIGH = 0x80;
	inline constexpr std::uint8_t START_LOW = 0x81;
	inline constexpr std::size_t HEADER_SIZE = 5; ///< Start (2), source, PGN, length
	inline constexpr std::size_t CRC_SIZE = 1;

	/// AgIO sends hello (0xC8), subnet (0xC9) and scan (0xCA) with this fixed CRC instead of a computed one
	inline constexpr std::uint8_t AGIO_FIXED_CRC = 0x47;

	/// @brief CRC of a packet: the sum of the bytes from source through the last data byte, modulo 256
	inline std::uint8_t crc(std::span<const std::uint8_t> bytes)
	{
		return static_cast<std::uint8_t>(std::accumulate(bytes.begin(), bytes.end(), 0u));
	}

	/// @brief Why parsing a datagram stopped before its end
	enum class ParseStop
	{
		Complete, ///< Every byte belonged to a packet
		UnknownStart, ///< Bytes at the stop offset do not start with 0x80 0x81
		Truncated, ///< A packet header claims more bytes than the datagram holds
		BadCrc ///< The packet at the stop offset has a CRC that does not match
	};

	struct ParseResult
	{
		ParseStop stop = ParseStop::Complete;
		std::size_t offset = 0; ///< Where parsing stopped; equals the datagram size when complete
	};

	/**
	 * @brief Hands every complete packet in a datagram to a callback, in order
	 * @param datagram The bytes of one received datagram
	 * @param onPacket Called as onPacket(src, pgn, data) for each packet; data excludes the CRC
	 * @return Where and why parsing stopped
	 */
	template<typename Callback>
	ParseResult parse_datagram(std::span<std::uint8_t> datagram, Callback &&onPacket)
	{
		ParseResult result;
		while (result.offset < datagram.size())
		{
			const std::size_t remaining = datagram.size() - result.offset;
			const std::uint8_t *packet = datagram.data() + result.offset;
			if ((START_HIGH != packet[0]) || ((remaining > 1) && (START_LOW != packet[1])))
			{
				result.stop = ParseStop::UnknownStart;
				return result;
			}

			if (remaining < HEADER_SIZE + CRC_SIZE)
			{
				result.stop = ParseStop::Truncated;
				return result;
			}

			const std::uint8_t src = packet[2];
			const std::uint8_t pgn = packet[3];
			const std::size_t length = packet[4];
			if (remaining < HEADER_SIZE + length + CRC_SIZE)
			{
				result.stop = ParseStop::Truncated;
				return result;
			}

			const std::uint8_t received = packet[HEADER_SIZE + length];
			const std::uint8_t expected = crc(datagram.subspan(result.offset + 2, 3 + length));
			const bool agioFixedCrc = (AGIO_FIXED_CRC == received) && ((0xC8 == pgn) || (0xC9 == pgn) || (0xCA == pgn));
			if ((received != expected) && !agioFixedCrc)
			{
				result.stop = ParseStop::BadCrc;
				return result;
			}

			onPacket(src, pgn, datagram.subspan(result.offset + HEADER_SIZE, length));
			result.offset += HEADER_SIZE + length + CRC_SIZE;
		}
		return result;
	}
} // namespace aog_packet
