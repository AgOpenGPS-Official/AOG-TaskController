/**
 * @brief Unit tests for sharing the bus with other Tractor ECUs (ISO 11783-9:2012, 4.4.2.1):
 *        which messages a secondary TECU sends, what it advertises, and PGN decoding.
 */

#include "tecu_coexistence.hpp"

#include <gtest/gtest.h>

#include <array>

namespace
{
	std::array<bool, TECU_MESSAGE_COUNT> nothing_sent()
	{
		return {};
	}
} // namespace

TEST(TecuCoexistence, PrimarySendsEverything)
{
	Facilities others;
	others.groundBasedSpeed = true;
	auto sent = nothing_sent();
	sent[static_cast<std::size_t>(TecuMessage::WheelBasedSpeed)] = true;

	const auto plan = plan_tecu_messages(true, others, sent);
	for (std::size_t i = 0; i < TECU_MESSAGE_COUNT; i++)
	{
		EXPECT_TRUE(plan.send[i]) << "message " << i << ": a primary sends every message, whatever others do";
	}
}

TEST(TecuCoexistence, SecondaryAloneSendsEverything)
{
	const auto plan = plan_tecu_messages(false, Facilities{}, nothing_sent());
	for (std::size_t i = 0; i < TECU_MESSAGE_COUNT; i++)
	{
		EXPECT_TRUE(plan.send[i]) << "message " << i << ": nothing is provided by others";
	}
}

// The ISO 11783-9 example: the tractor has wheel sensors but no ground-based speed; the display adds it from GNSS
TEST(TecuCoexistence, SecondaryAddsGroundSpeedOnly)
{
	Facilities tractor;
	tractor.wheelBasedSpeed = true;
	tractor.wheelBasedDistance = true;
	tractor.wheelBasedDirection = true;
	tractor.selectedSpeed = true;
	tractor.timeDate = true;
	auto sent = nothing_sent();
	sent[static_cast<std::size_t>(TecuMessage::VehicleDirectionSpeed)] = true;

	const auto plan = plan_tecu_messages(false, tractor, sent);
	EXPECT_TRUE(plan.sends(TecuMessage::GroundBasedSpeed)) << "the tractor lacks it";
	EXPECT_FALSE(plan.sends(TecuMessage::WheelBasedSpeed)) << "left to the tractor";
	EXPECT_FALSE(plan.sends(TecuMessage::MachineSelectedSpeed)) << "left to the tractor";
	EXPECT_FALSE(plan.sends(TecuMessage::TimeDate)) << "left to the tractor";
	EXPECT_FALSE(plan.sends(TecuMessage::VehicleDirectionSpeed)) << "the tractor sends it without a facility bit";
	EXPECT_TRUE(plan.sends(TecuMessage::CogSogRapidUpdate)) << "the tractor neither advertises nor sends it";

	const Facilities ours = facilities_for_plan(plan);
	EXPECT_EQ(1, ours.tecuClass);
	EXPECT_TRUE(ours.groundBasedSpeed && ours.groundBasedDistance && ours.groundBasedDirection);
	EXPECT_FALSE(ours.wheelBasedSpeed || ours.wheelBasedDistance || ours.wheelBasedDirection);
	EXPECT_FALSE(ours.selectedSpeed);
	EXPECT_FALSE(ours.timeDate) << "the time/date bit is left to the time/date code";

	// ISO 11783-9 4.4.2.1 d: no facility bit set by both
	const auto tractorPayload = encode_facilities(tractor);
	const auto ourPayload = encode_facilities(ours);
	for (std::size_t i = 1; i < tractorPayload.size(); i++)
	{
		EXPECT_EQ(0, tractorPayload[i] & ourPayload[i]) << "byte " << (i + 1) << " has a bit advertised by both TECUs";
	}
	EXPECT_EQ(0, tractorPayload[0] & ourPayload[0] & 0x3F) << "byte 1 has a facility bit advertised by both TECUs";
}

TEST(TecuCoexistence, SeenOnBusCountsWithoutFacilityBit)
{
	auto sent = nothing_sent();
	sent[static_cast<std::size_t>(TecuMessage::GroundBasedSpeed)] = true; // sent but not advertised
	const auto plan = plan_tecu_messages(false, Facilities{}, sent);
	EXPECT_FALSE(plan.sends(TecuMessage::GroundBasedSpeed)) << "a message seen from another TECU is not sent, advertised or not";
	EXPECT_TRUE(plan.sends(TecuMessage::WheelBasedSpeed)) << "the others are still sent";
}

TEST(TecuCoexistence, PrimaryAdvertisesSelectedSpeed)
{
	const Facilities ours = facilities_for_plan(plan_tecu_messages(true, Facilities{}, nothing_sent()));
	const auto payload = encode_facilities(ours);
	EXPECT_EQ(0x06, payload[0]) << "byte 1: class 1, ground- and wheel-based speed";
	EXPECT_EQ(0x78, payload[2]) << "byte 3: ground- and wheel-based distance and direction";
	EXPECT_EQ(0x04, payload[4]) << "byte 5: selected speed (ISO 11783-7 B.24.3 byte 5 bit 3)";
}

TEST(TecuCoexistence, MergeFacilities)
{
	Facilities a;
	a.tecuClass = 1;
	a.wheelBasedSpeed = true;
	Facilities b;
	b.tecuClass = 2;
	b.timeDate = true;
	b.frontHitchPosition = true;
	const Facilities merged = merge_facilities(a, b);
	EXPECT_TRUE(merged.wheelBasedSpeed && merged.timeDate && merged.frontHitchPosition) << "keeps every facility of both";
	EXPECT_FALSE(merged.groundBasedSpeed) << "does not invent facilities";
	EXPECT_EQ(2, merged.tecuClass) << "keeps the higher class";
}

TEST(TecuCoexistence, PgnFromCanIdentifier)
{
	EXPECT_EQ(65097u, pgn_from_can_identifier(0x0CFE49F0)) << "ground-based speed from 0xF0";
	EXPECT_EQ(65096u, pgn_from_can_identifier(0x0CFE4826)) << "wheel-based speed from 0x26";
	EXPECT_EQ(61474u, pgn_from_can_identifier(0x0CF022F0)) << "machine selected speed (PDU2, PS is part of the PGN)";
	EXPECT_EQ(65254u, pgn_from_can_identifier(0x18FEE6F0)) << "time/date";
	EXPECT_EQ(129026u, pgn_from_can_identifier(0x09F80281)) << "NMEA 2000 COG/SOG (data page 1)";
	EXPECT_EQ(0xEA00u, pgn_from_can_identifier(0x18EA80F0)) << "PDU1 request: the destination address is not part of the PGN";
	EXPECT_EQ(129026u, tecu_message_pgn(TecuMessage::CogSogRapidUpdate));
}

// A lower TECU that answered a Time/Date request keeps providing it until it leaves, however long the gap
TEST(TecuCoexistence, TimeDateProviders)
{
	TimeDateProviders providers;
	EXPECT_FALSE(providers.any()) << "nobody provides time/date at first";
	providers.mark_sent(0x80);
	EXPECT_TRUE(providers.any()) << "a TECU that sent time/date provides it";
	providers.forget(0x81);
	EXPECT_TRUE(providers.any()) << "another address leaving changes nothing";
	providers.forget(0x80);
	EXPECT_FALSE(providers.any()) << "the provider leaving the bus ends it";
}

TEST(TecuClaim, AutomaticIsPrimaryOnlyWhenEnabledAndAlone)
{
	const TecuClaim alone = choose_tecu_claim(0, true, {});
	EXPECT_TRUE(alone.primary);
	EXPECT_EQ(0, alone.functionInstance);

	const TecuClaim disabled = choose_tecu_claim(0, false, {});
	EXPECT_FALSE(disabled.primary);
	EXPECT_EQ(1, disabled.functionInstance);

	const TecuClaim withTractor = choose_tecu_claim(0, true, { 3, 0 });
	EXPECT_FALSE(withTractor.primary);
	EXPECT_EQ(4, withTractor.functionInstance);
	EXPECT_EQ(31, choose_tecu_claim(0, true, { 31 }).functionInstance);
}

TEST(TecuClaim, ASetNumberIsUsedAsItIs)
{
	const TecuClaim primary = choose_tecu_claim(1, false, { 2 });
	EXPECT_TRUE(primary.primary);
	EXPECT_EQ(0, primary.functionInstance);

	const TecuClaim fifth = choose_tecu_claim(5, true, {});
	EXPECT_FALSE(fifth.primary);
	EXPECT_EQ(4, fifth.functionInstance);
	EXPECT_FALSE(fifth.numberTaken);
	EXPECT_EQ(31, choose_tecu_claim(32, true, { 0 }).functionInstance);
}

TEST(TecuClaim, ATakenNumberFallsBackToAutomatic)
{
	const TecuClaim first = choose_tecu_claim(1, true, { 0 });
	EXPECT_TRUE(first.numberTaken);
	EXPECT_FALSE(first.primary);
	EXPECT_EQ(1, first.functionInstance);
	EXPECT_EQ(3, choose_tecu_claim(3, true, { 0, 2 }).functionInstance);
}
