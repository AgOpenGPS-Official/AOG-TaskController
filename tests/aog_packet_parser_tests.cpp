/**
 * @brief Unit tests for aog_packet::parse_datagram, which splits an AgIO/AOG UDP datagram into packets.
 */

#include "aog_packet_parser.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace
{
	struct Packet
	{
		std::uint8_t src;
		std::uint8_t pgn;
		std::vector<std::uint8_t> data;
	};

	std::vector<std::uint8_t> make_packet(std::uint8_t pgn, std::vector<std::uint8_t> data)
	{
		std::vector<std::uint8_t> bytes = { 0x80, 0x81, 0x7F, pgn, static_cast<std::uint8_t>(data.size()) };
		bytes.insert(bytes.end(), data.begin(), data.end());
		std::uint8_t crc = 0;
		for (std::size_t i = 2; i < bytes.size(); ++i)
		{
			crc += bytes[i];
		}
		bytes.push_back(crc);
		return bytes;
	}

	aog_packet::ParseResult parse(std::vector<std::uint8_t> &datagram, std::vector<Packet> &packets)
	{
		return aog_packet::parse_datagram(datagram, [&packets](std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data) {
			packets.push_back({ src, pgn, std::vector<std::uint8_t>(data.begin(), data.end()) });
		});
	}

	using Bytes = std::vector<std::uint8_t>;
} // namespace

// PGN 241 (section control request) is 7 bytes; it must not wait for the next datagram.
TEST(AogPacketParser, ShortPacketIsParsedOnItsOwn)
{
	auto datagram = make_packet(0xF1, { 0x01 });
	std::vector<Packet> packets;
	const auto result = parse(datagram, packets);

	EXPECT_EQ(aog_packet::ParseStop::Complete, result.stop);
	ASSERT_EQ(1u, packets.size());
	EXPECT_EQ(0xF1, packets[0].pgn);
	EXPECT_EQ(Bytes{ 0x01 }, packets[0].data);
}

// The field failure: a 7-byte PGN 241 was kept in the buffer, the next datagram (PGN 229) was
// appended to it, and the parser then read the second packet from the wrong offset and dropped it.
TEST(AogPacketParser, ShortDatagramDoesNotEatTheNextOne)
{
	auto first = make_packet(0xF1, { 0x01 });
	auto second = make_packet(0xE5, { 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 });
	std::vector<Packet> packets;
	parse(first, packets);
	const auto result = parse(second, packets);

	EXPECT_EQ(aog_packet::ParseStop::Complete, result.stop);
	ASSERT_EQ(2u, packets.size());
	EXPECT_EQ(0xE5, packets[1].pgn);
	EXPECT_EQ((Bytes{ 0x03, 0, 0, 0, 0, 0, 0, 0 }), packets[1].data) << "the PGN 229 section bits arrive intact";
}

TEST(AogPacketParser, SeveralPacketsInOneDatagramArriveInOrder)
{
	auto datagram = make_packet(0xF1, { 0x01 });
	auto second = make_packet(0xE5, { 0xFF, 0x0F, 0, 0, 0, 0, 0, 0 });
	auto third = make_packet(0xF2, { 0x8D, 0x01, 1, 2, 3, 4 });
	datagram.insert(datagram.end(), second.begin(), second.end());
	datagram.insert(datagram.end(), third.begin(), third.end());
	std::vector<Packet> packets;
	const auto result = parse(datagram, packets);

	EXPECT_EQ(aog_packet::ParseStop::Complete, result.stop);
	ASSERT_EQ(3u, packets.size());
	EXPECT_EQ(0xF1, packets[0].pgn);
	EXPECT_EQ(0xE5, packets[1].pgn);
	EXPECT_EQ(0xF2, packets[2].pgn);
	EXPECT_EQ((Bytes{ 0xFF, 0x0F, 0, 0, 0, 0, 0, 0 }), packets[1].data);
	EXPECT_EQ((Bytes{ 0x8D, 0x01, 1, 2, 3, 4 }), packets[2].data);
}

TEST(AogPacketParser, UnknownStartStopsWithoutDeliveringGarbage)
{
	auto datagram = make_packet(0xE5, { 1, 0, 0, 0, 0, 0, 0, 0 });
	datagram.insert(datagram.end(), { 0x24, 0x47, 0x50, 0x47, 0x47, 0x41, 0x2C }); // "$GPGGA," after a valid packet
	std::vector<Packet> packets;
	const auto result = parse(datagram, packets);

	EXPECT_EQ(aog_packet::ParseStop::UnknownStart, result.stop);
	EXPECT_EQ(14u, result.offset) << "reports where it stopped";
	EXPECT_EQ(1u, packets.size()) << "the valid packet before it is still delivered";
}

TEST(AogPacketParser, TruncatedPacketIsNotDelivered)
{
	auto datagram = make_packet(0xE5, { 1, 0, 0, 0, 0, 0, 0, 0 });
	datagram.resize(datagram.size() - 3);
	std::vector<Packet> packets;
	const auto result = parse(datagram, packets);

	EXPECT_EQ(aog_packet::ParseStop::Truncated, result.stop);
	EXPECT_TRUE(packets.empty());
}

TEST(AogPacketParser, PartialHeaderIsTruncatedNotReadPast)
{
	Bytes headerOnly = { 0x80, 0x81, 0x7F };
	std::vector<Packet> packets;
	const auto result = parse(headerOnly, packets);

	EXPECT_EQ(aog_packet::ParseStop::Truncated, result.stop);
	EXPECT_TRUE(packets.empty());
}

TEST(AogPacketParser, ZeroLengthPacketParses)
{
	auto datagram = make_packet(0xC8, {});
	std::vector<Packet> packets;
	const auto result = parse(datagram, packets);

	EXPECT_EQ(aog_packet::ParseStop::Complete, result.stop);
	ASSERT_EQ(1u, packets.size());
	EXPECT_TRUE(packets[0].data.empty());
}

TEST(AogPacketParser, BadCrcAfterAGoodPacketStopsThere)
{
	auto datagram = make_packet(0xF1, { 0x01 });
	const std::size_t badStart = datagram.size();
	auto bad = make_packet(0xE5, { 1, 0, 0, 0, 0, 0, 0, 0 });
	bad.back() ^= 0xFF;
	datagram.insert(datagram.end(), bad.begin(), bad.end());
	std::vector<Packet> packets;
	const auto result = parse(datagram, packets);

	EXPECT_EQ(aog_packet::ParseStop::BadCrc, result.stop);
	EXPECT_EQ(badStart, result.offset) << "offset is the start of the bad packet";
	ASSERT_EQ(1u, packets.size()) << "the good packet before it is delivered";
	EXPECT_EQ(0xF1, packets[0].pgn);
}

TEST(AogPacketParser, AgioSubnetPacketWithFixedCrcParses)
{
	Bytes datagram = { 0x80, 0x81, 0x7F, 0xC9, 0x05, 0xC9, 0xC9, 0xC0, 0xA8, 0x05, 0x47 };
	std::vector<Packet> packets;
	const auto result = parse(datagram, packets);

	EXPECT_EQ(aog_packet::ParseStop::Complete, result.stop);
	ASSERT_EQ(1u, packets.size());
	EXPECT_EQ(0xC9, packets[0].pgn);
	EXPECT_EQ(5u, packets[0].data.size());
}

TEST(AogPacketParser, FixedCrcIsOnlyAcceptedOnAgioPgns)
{
	auto datagram = make_packet(0xE5, { 1, 0, 0, 0, 0, 0, 0, 0 });
	datagram.back() = 0x47;
	std::vector<Packet> packets;
	const auto result = parse(datagram, packets);

	EXPECT_EQ(aog_packet::ParseStop::BadCrc, result.stop) << "0x47 on PGN 0xE5 is a bad CRC";
	EXPECT_TRUE(packets.empty());
}

TEST(AogPacketParser, TwoNonAogBytesAreAnUnknownStart)
{
	Bytes text = { 'h', 'i' };
	std::vector<Packet> packets;
	const auto result = parse(text, packets);

	EXPECT_EQ(aog_packet::ParseStop::UnknownStart, result.stop);
	EXPECT_EQ(0u, result.offset);
	EXPECT_TRUE(packets.empty());
}

TEST(AogPacketParser, LoneStartByteIsTruncated)
{
	Bytes lone = { 0x80 };
	std::vector<Packet> packets;
	const auto result = parse(lone, packets);

	EXPECT_EQ(aog_packet::ParseStop::Truncated, result.stop);
	EXPECT_TRUE(packets.empty());
}
