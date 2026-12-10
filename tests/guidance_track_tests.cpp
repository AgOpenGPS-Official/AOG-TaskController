/**
 * @brief Unit tests for GuidanceTrackProvider, which parses AOG's PGN 0xF4.
 */

#include "guidance_track_context.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <span>

namespace
{
	std::array<std::uint8_t, 10> make_packet(std::uint8_t sequence,
	                                         std::uint8_t flags,
	                                         std::uint16_t referenceId,
	                                         std::int16_t current,
	                                         std::int16_t left,
	                                         std::int16_t right)
	{
		auto lo = [](std::int16_t v) { return static_cast<std::uint8_t>(static_cast<std::uint16_t>(v) & 0xFF); };
		auto hi = [](std::int16_t v) { return static_cast<std::uint8_t>((static_cast<std::uint16_t>(v) >> 8) & 0xFF); };
		return { sequence,
			       flags,
			       static_cast<std::uint8_t>(referenceId & 0xFF),
			       static_cast<std::uint8_t>(referenceId >> 8),
			       lo(current),
			       hi(current),
			       lo(left),
			       hi(left),
			       lo(right),
			       hi(right) };
	}

	template<std::size_t N>
	std::optional<GuidanceTrackContext> parse_raw(GuidanceTrackProvider &provider, const std::array<std::uint8_t, N> &packet)
	{
		return provider.parse(std::span<const std::uint8_t>(packet.data(), packet.size()));
	}

	// A rejected packet reads as an invalid context here; RejectedPacketKeepsContext checks the difference
	GuidanceTrackContext parse(GuidanceTrackProvider &provider, const std::array<std::uint8_t, 10> &packet)
	{
		return parse_raw(provider, packet).value_or(GuidanceTrackContext{});
	}

	GuidanceTrackContext parse_with_swath_width(GuidanceTrackProvider &provider, std::uint16_t swathWidthMm)
	{
		auto base = make_packet(0, 0x01, 1, 0, -1, 1);
		std::array<std::uint8_t, 12> packet{};
		std::copy(base.begin(), base.end(), packet.begin());
		packet[10] = static_cast<std::uint8_t>(swathWidthMm & 0xFF);
		packet[11] = static_cast<std::uint8_t>(swathWidthMm >> 8);
		return parse_raw(provider, packet).value_or(GuidanceTrackContext{});
	}
} // namespace

TEST(GuidanceTrack, ValidPacketFieldsGetTrackNumberOffset)
{
	GuidanceTrackProvider provider;
	const auto ctx = parse(provider, make_packet(0, 0x01, 0x1234, 5, 4, 6));

	EXPECT_TRUE(ctx.valid);
	EXPECT_EQ(0x1234, ctx.guidanceReferenceLineId) << "reference line ID is passed through";
	EXPECT_EQ(6, ctx.actualTrackNumber) << "actual track number gets the +1 offset";
	EXPECT_EQ(5, ctx.trackNumberLeft) << "left track number gets the +1 offset";
	EXPECT_EQ(7, ctx.trackNumberRight) << "right track number gets the +1 offset";
}

TEST(GuidanceTrack, TwelveBytePacketCarriesSwathWidth)
{
	GuidanceTrackProvider provider;
	const auto ctx = parse_with_swath_width(provider, 18000);

	EXPECT_TRUE(ctx.valid);
	EXPECT_EQ(18000, ctx.swathWidthMm) << "swath width is decoded as little-endian mm";
}

TEST(GuidanceTrack, TenBytePacketHasNoSwathWidth)
{
	GuidanceTrackProvider provider;
	const auto ctx = parse(provider, make_packet(0, 0x01, 1, 0, -1, 1));

	EXPECT_TRUE(ctx.valid) << "10-byte packet is still accepted";
	EXPECT_EQ(0, ctx.swathWidthMm);
}

TEST(GuidanceTrack, NegativeTrackNumbersAreValid)
{
	GuidanceTrackProvider provider;
	const auto ctx = parse(provider, make_packet(0, 0x01, 1, -3, -4, -2));

	EXPECT_TRUE(ctx.valid);
	EXPECT_EQ(-2, ctx.actualTrackNumber);
	EXPECT_EQ(-3, ctx.trackNumberLeft);
	EXPECT_EQ(-1, ctx.trackNumberRight);
}

TEST(GuidanceTrack, ShortPayloadIsRejected)
{
	GuidanceTrackProvider provider;
	const std::array<std::uint8_t, 9> shortPacket = { 0, 0x01, 1, 0, 0, 0, 0, 0, 0 };

	EXPECT_FALSE(parse_raw(provider, shortPacket).has_value());
}

// A rejected packet must not read as "guidance off": the caller keeps its track
TEST(GuidanceTrack, RejectedPacketKeepsContext)
{
	GuidanceTrackProvider provider;
	const auto first = make_packet(10, 0x01, 1, 0, 0, 0);
	const auto off = make_packet(11, 0x00, 1, 0, 0, 0);

	const auto accepted = parse_raw(provider, first);
	ASSERT_TRUE(accepted.has_value());
	EXPECT_TRUE(accepted->valid);
	EXPECT_FALSE(parse_raw(provider, first).has_value()) << "duplicate returns nothing";
	const auto guidanceOff = parse_raw(provider, off);
	ASSERT_TRUE(guidanceOff.has_value());
	EXPECT_FALSE(guidanceOff->valid) << "guidance off returns an invalid context";
}

TEST(GuidanceTrack, ValidFlagClearIsGuidanceOff)
{
	GuidanceTrackProvider provider;
	EXPECT_FALSE(parse(provider, make_packet(0, 0x00, 7, 1, 0, 2)).valid);
}

TEST(GuidanceTrack, ReferenceLineZeroIsGuidanceOff)
{
	GuidanceTrackProvider provider;
	EXPECT_FALSE(parse(provider, make_packet(1, 0x01, 0, 1, 0, 2)).valid);
}

TEST(GuidanceTrack, GuidanceOffPacketStillAdvancesSequence)
{
	GuidanceTrackProvider provider;
	parse(provider, make_packet(0, 0x00, 7, 1, 0, 2));
	parse(provider, make_packet(1, 0x01, 0, 1, 0, 2));

	EXPECT_TRUE(parse(provider, make_packet(2, 0x01, 7, 1, 0, 2)).valid);
}

TEST(GuidanceTrack, DuplicateSequenceIsRejected)
{
	GuidanceTrackProvider provider;
	ASSERT_TRUE(parse(provider, make_packet(10, 0x01, 1, 0, 0, 0)).valid);

	EXPECT_FALSE(parse(provider, make_packet(10, 0x01, 1, 0, 0, 0)).valid);
}

TEST(GuidanceTrack, OlderSequenceIsRejected)
{
	GuidanceTrackProvider provider;
	ASSERT_TRUE(parse(provider, make_packet(10, 0x01, 1, 0, 0, 0)).valid);

	EXPECT_FALSE(parse(provider, make_packet(9, 0x01, 1, 0, 0, 0)).valid);
}

TEST(GuidanceTrack, NextSequenceIsAccepted)
{
	GuidanceTrackProvider provider;
	ASSERT_TRUE(parse(provider, make_packet(10, 0x01, 1, 0, 0, 0)).valid);

	EXPECT_TRUE(parse(provider, make_packet(11, 0x01, 1, 0, 0, 0)).valid);
}

TEST(GuidanceTrack, SequenceWrapsFrom255To0)
{
	GuidanceTrackProvider provider;
	ASSERT_TRUE(parse(provider, make_packet(255, 0x01, 1, 0, 0, 0)).valid);

	EXPECT_TRUE(parse(provider, make_packet(0, 0x01, 1, 0, 0, 0)).valid) << "0 after 255 is forward progress";
	EXPECT_FALSE(parse(provider, make_packet(255, 0x01, 1, 0, 0, 0)).valid) << "255 after 0 is a step back";
}

TEST(GuidanceTrack, ResetAcceptsSameSequenceAgain)
{
	GuidanceTrackProvider provider;
	ASSERT_TRUE(parse(provider, make_packet(50, 0x01, 1, 0, 0, 0)).valid);
	provider.reset();

	EXPECT_TRUE(parse(provider, make_packet(50, 0x01, 1, 0, 0, 0)).valid);
}
