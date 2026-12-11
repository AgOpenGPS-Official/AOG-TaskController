/**
 * @brief Unit tests for the ISO 11783-7 Tractor Facilities (PGN 65033) encode / decode logic.
 */

#include "tractor_facilities.hpp"

#include <gtest/gtest.h>

#include <array>
#include <ctime>

using Payload = std::array<std::uint8_t, 8>;

// Bit numbers in the comments are the ISO ones (1-8); in code bit n is 1 << (n - 1).

TEST(TractorFacilities, GroundBasedSpeedOnly)
{
	Facilities f;
	f.tecuClass = 1;
	f.groundBasedSpeed = true;
	f.groundBasedDistance = true;
	f.groundBasedDirection = true;

	// Byte 1: class 1 (bits 8,7 = 00) + ground-based speed (bit 2).
	// Byte 3: ground-based distance (bit 7) + direction (bit 6).
	EXPECT_EQ((Payload{ 0x02, 0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00 }), encode_facilities(f));
}

// Our TECU's actual default: ground and wheel speed.
TEST(TractorFacilities, FullDefault)
{
	Facilities f;
	f.tecuClass = 1;
	f.groundBasedSpeed = true;
	f.groundBasedDistance = true;
	f.groundBasedDirection = true;
	f.wheelBasedSpeed = true;
	f.wheelBasedDistance = true;
	f.wheelBasedDirection = true;
	f.selectedSpeed = true;

	// Byte 1: wheel-based (bit 3) + ground-based (bit 2) speed.
	// Byte 3: ground distance/direction (bits 7,6) + wheel distance/direction (bits 5,4).
	// Byte 5: selected speed (bit 3).
	EXPECT_EQ((Payload{ 0x06, 0x00, 0x78, 0x00, 0x04, 0x00, 0x00, 0x00 }), encode_facilities(f));
}

TEST(TractorFacilities, ReservedBitsStayZeroWithEveryFacilityOn)
{
	Facilities f;
	f.tecuClass = 1;
	f.engineSpeed = true;
	f.groundBasedSpeed = true;
	f.wheelBasedSpeed = true;
	f.powerMaintain = true;
	f.powerMaxTime = true;
	f.powerKeySwitch = true;
	f.rearHitchPosition = true;
	f.rearPtoShaftSpeed = true;
	f.rearPtoShaftEngagement = true;
	f.minimalLighting = true;
	f.languageCommandStorage = true;
	f.timeDate = true;
	f.groundBasedDistance = true;
	f.groundBasedDirection = true;
	f.wheelBasedDistance = true;
	f.wheelBasedDirection = true;
	f.rearDraft = true;
	f.fullImplementLighting = true;
	f.estimatedValveStatus = true;
	f.rearHitchPositionCommand = true;
	f.rearPtoSpeedCommand = true;
	f.rearPtoEngagementCommand = true;
	f.auxiliaryValveCommands = true;
	f.limitRequestStatusReporting = true;
	f.navigationalHighOutputPosition = true;
	f.navigationalPositionData = true;
	f.navigationalPseudoRangeNoise = true;
	f.operatorExternalLightControls = true;
	f.selectedSpeed = true;
	f.selectedSpeedControl = true;
	f.directionControl = true;
	f.frontHitchPosition = true;
	f.frontPtoShaftSpeed = true;
	f.frontPtoShaftEngagement = true;
	f.frontDraft = true;
	f.frontHitchPositionCommand = true;
	f.frontPtoSpeedCommand = true;
	f.frontPtoEngagementCommand = true;

	const auto payload = encode_facilities(f);

	EXPECT_EQ(0x00, payload[0] & 0xC0) << "TECU class 1 is 00 in byte 1 bits 8,7";
	EXPECT_EQ(0x00, payload[1] & 0x03) << "byte 2 bits 2,1 are reserved";
	EXPECT_EQ(0x00, payload[3] & 0x07) << "byte 4 bits 3-1 are reserved";
	EXPECT_EQ(0x00, payload[4] & 0x10) << "byte 5 bit 5 is reserved";
	EXPECT_EQ(0x00, payload[6]) << "byte 7 is reserved";
	EXPECT_EQ(0x00, payload[7]) << "byte 8 is reserved, including the reserved-bit indicator";
}

TEST(TractorFacilities, DisabledBroadcastClearsItsBits)
{
	Facilities f;
	f.tecuClass = 1;
	f.groundBasedSpeed = true;
	f.groundBasedDistance = true;
	f.groundBasedDirection = true;
	ASSERT_EQ((Payload{ 0x02, 0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00 }), encode_facilities(f));

	f.groundBasedSpeed = false;
	f.groundBasedDistance = false;
	f.groundBasedDirection = false;
	EXPECT_EQ(Payload{}, encode_facilities(f));
}

TEST(TractorFacilities, EncodeThenDecodeRoundTrips)
{
	Facilities original;
	original.tecuClass = 2;
	original.engineSpeed = true;
	original.groundBasedSpeed = true;
	original.powerKeySwitch = true;
	original.rearHitchPosition = true;
	original.languageCommandStorage = true;
	original.timeDate = true;
	original.groundBasedDistance = true;
	original.wheelBasedDirection = true;
	original.rearDraft = true;
	original.fullImplementLighting = true;
	original.rearHitchPositionCommand = true;
	original.auxiliaryValveCommands = true;
	original.navigationalPositionData = true;
	original.selectedSpeed = true;
	original.directionControl = true;
	original.frontHitchPosition = true;
	original.frontPtoShaftEngagement = true;
	original.frontPtoSpeedCommand = true;

	const Facilities decoded = decode_facilities(encode_facilities(original));

#define EXPECT_FIELD(field) EXPECT_EQ(original.field, decoded.field) << #field
	EXPECT_FIELD(tecuClass);
	EXPECT_FIELD(engineSpeed);
	EXPECT_FIELD(groundBasedSpeed);
	EXPECT_FIELD(wheelBasedSpeed);
	EXPECT_FIELD(powerKeySwitch);
	EXPECT_FIELD(powerMaxTime);
	EXPECT_FIELD(powerMaintain);
	EXPECT_FIELD(rearHitchPosition);
	EXPECT_FIELD(rearHitchInWork);
	EXPECT_FIELD(rearPtoShaftSpeed);
	EXPECT_FIELD(rearPtoShaftEngagement);
	EXPECT_FIELD(minimalLighting);
	EXPECT_FIELD(languageCommandStorage);
	EXPECT_FIELD(timeDate);
	EXPECT_FIELD(groundBasedDistance);
	EXPECT_FIELD(groundBasedDirection);
	EXPECT_FIELD(wheelBasedDistance);
	EXPECT_FIELD(wheelBasedDirection);
	EXPECT_FIELD(rearDraft);
	EXPECT_FIELD(fullImplementLighting);
	EXPECT_FIELD(estimatedValveStatus);
	EXPECT_FIELD(rearHitchPositionCommand);
	EXPECT_FIELD(rearPtoSpeedCommand);
	EXPECT_FIELD(rearPtoEngagementCommand);
	EXPECT_FIELD(auxiliaryValveCommands);
	EXPECT_FIELD(limitRequestStatusReporting);
	EXPECT_FIELD(navigationalHighOutputPosition);
	EXPECT_FIELD(navigationalPositionData);
	EXPECT_FIELD(navigationalPseudoRangeNoise);
	EXPECT_FIELD(operatorExternalLightControls);
	EXPECT_FIELD(selectedSpeed);
	EXPECT_FIELD(selectedSpeedControl);
	EXPECT_FIELD(directionControl);
	EXPECT_FIELD(frontHitchPosition);
	EXPECT_FIELD(frontHitchInWork);
	EXPECT_FIELD(frontPtoShaftSpeed);
	EXPECT_FIELD(frontPtoShaftEngagement);
	EXPECT_FIELD(frontDraft);
	EXPECT_FIELD(frontHitchPositionCommand);
	EXPECT_FIELD(frontPtoSpeedCommand);
	EXPECT_FIELD(frontPtoEngagementCommand);
#undef EXPECT_FIELD
}

TEST(TractorFacilities, TecuClassNotAvailableIsBits11)
{
	Facilities f;
	f.tecuClass = 0; // 0 = not available
	EXPECT_EQ(0xC0, encode_facilities(f)[0]);
}

TEST(TractorFacilities, ZeroPayloadDecodesToClass1WithNothingSupported)
{
	const Facilities f = decode_facilities(Payload{});

	EXPECT_EQ(1, f.tecuClass);
	EXPECT_FALSE(f.engineSpeed);
	EXPECT_FALSE(f.groundBasedSpeed);
	EXPECT_FALSE(f.wheelBasedSpeed);
	EXPECT_FALSE(f.rearHitchInWork);
	EXPECT_FALSE(f.languageCommandStorage);
	EXPECT_FALSE(f.timeDate);
	EXPECT_FALSE(f.selectedSpeed);
	EXPECT_FALSE(f.navigationalPositionData);
	EXPECT_FALSE(f.frontHitchPosition);
}

// Safety check: rear hitch in work must stay 0 unless explicitly requested.
TEST(TractorFacilities, RearHitchInWorkIsNotSetByDefault)
{
	Facilities f;
	f.tecuClass = 1;
	f.groundBasedSpeed = true;
	f.wheelBasedSpeed = true;

	EXPECT_EQ(0x00, encode_facilities(f)[1] & 0x40) << "byte 2 bit 7";
}

namespace
{
	std::tm make_tm(int year, int month, int day, int yday, int hour, int minute, int second)
	{
		std::tm t{};
		t.tm_year = year - 1900;
		t.tm_mon = month - 1;
		t.tm_mday = day;
		t.tm_yday = yday;
		t.tm_hour = hour;
		t.tm_min = minute;
		t.tm_sec = second;
		return t;
	}
} // namespace

TEST(TimeDate, UtcOffset)
{
	const auto summerUtc = make_tm(2026, 7, 15, 195, 10, 20, 30);
	EXPECT_EQ(120, utc_offset_minutes(summerUtc, make_tm(2026, 7, 15, 195, 12, 20, 30))) << "CEST (daylight saving)";
	EXPECT_EQ(0, utc_offset_minutes(summerUtc, summerUtc)) << "UTC";

	const auto lateUtc = make_tm(2026, 3, 10, 68, 23, 30, 0);
	EXPECT_EQ(60, utc_offset_minutes(lateUtc, make_tm(2026, 3, 11, 69, 0, 30, 0))) << "local is already tomorrow";
	const auto earlyUtc = make_tm(2026, 3, 11, 69, 1, 0, 0);
	EXPECT_EQ(-240, utc_offset_minutes(earlyUtc, make_tm(2026, 3, 10, 68, 21, 0, 0))) << "local is still yesterday";

	const auto newYearEveUtc = make_tm(2026, 12, 31, 364, 23, 30, 0);
	EXPECT_EQ(60, utc_offset_minutes(newYearEveUtc, make_tm(2027, 1, 1, 0, 0, 30, 0))) << "local is already next year";
	const auto newYearUtc = make_tm(2027, 1, 1, 0, 2, 0, 0);
	EXPECT_EQ(-210, utc_offset_minutes(newYearUtc, make_tm(2026, 12, 31, 364, 22, 30, 0))) << "local is still last year, half-hour zone";
}

TEST(TimeDate, Payload)
{
	const auto utc = make_tm(2026, 7, 15, 195, 10, 20, 30);
	const auto p = encode_time_date(utc, make_tm(2026, 7, 15, 195, 12, 20, 30), 750);
	EXPECT_EQ((30 * 4) + 3, p[0]) << "seconds in 0.25 s steps";
	EXPECT_EQ(20, p[1]) << "minutes";
	EXPECT_EQ(10, p[2]) << "hours, UTC";
	EXPECT_EQ(7, p[3]) << "month";
	EXPECT_EQ((14 * 4) + 1 + 1, p[4]) << "day in quarter days, second quarter";
	EXPECT_EQ(41, p[5]) << "years since 1985";
	EXPECT_EQ(125, p[6]) << "local minute offset 0";
	EXPECT_EQ(127, p[7]) << "local hour offset +2";

	const auto newYearUtc = make_tm(2027, 1, 1, 0, 2, 0, 0);
	const auto west = encode_time_date(newYearUtc, make_tm(2026, 12, 31, 364, 22, 30, 0), 0);
	EXPECT_EQ(125 - 30, west[6]) << "local minute offset -30";
	EXPECT_EQ(125 - 3, west[7]) << "local hour offset -3";
	EXPECT_EQ(1, west[4]) << "first quarter of the first day";

	const auto leap = encode_time_date(make_tm(2026, 6, 30, 180, 23, 59, 60), make_tm(2026, 6, 30, 180, 23, 59, 60), 999);
	EXPECT_EQ((59 * 4) + 3, leap[0]) << "a leap second stays in range";
}
