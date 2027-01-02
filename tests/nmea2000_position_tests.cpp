/**
 * @brief The bytes of the NMEA 2000 messages made from AOG's corrected position.
 */
#include "nmea2000_position.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <vector>

using isobus::NMEA2000Messages::GNSSPositionData;
using isobus::NMEA2000Messages::PositionRapidUpdate;

static std::int64_t little_endian(const std::vector<std::uint8_t> &data, std::size_t offset, std::size_t size)
{
	std::uint64_t value = 0;
	for (std::size_t i = 0; i < size; i++)
	{
		value |= static_cast<std::uint64_t>(data.at(offset + i)) << (8 * i);
	}
	return static_cast<std::int64_t>(value);
}

TEST(Nmea2000Position, CourseIsTheOppositeOfTheHeadingInReverse)
{
	EXPECT_EQ(0, course_over_ground(0.0, false));
	EXPECT_EQ(15707, course_over_ground(90.0, false));
	EXPECT_EQ(47123, course_over_ground(90.0, true));
	EXPECT_EQ(15707, course_over_ground(270.0, true));
	EXPECT_LE(course_over_ground(359.9999, false), 62831);
}

TEST(Nmea2000Position, RapidUpdateBytes)
{
	PositionRapidUpdate message(nullptr);
	fill_position(message, { 47.4979, -19.0402, std::nullopt });
	std::vector<std::uint8_t> buffer;
	message.serialize(buffer);
	ASSERT_EQ(8U, buffer.size());
	EXPECT_EQ(474979000, static_cast<std::int32_t>(little_endian(buffer, 0, 4)));
	EXPECT_EQ(-190402000, static_cast<std::int32_t>(little_endian(buffer, 4, 4)));
}

TEST(Nmea2000Position, GnssPositionDataBytes)
{
	using namespace std::chrono;
	GNSSPositionData message(nullptr);
	const auto time = sys_days{ year{ 2026 } / 12 / 30 } + 13h + 5min + 7s + 250ms;
	fill_position(message, { -47.5, 179.5, std::nullopt }, 4, time);
	std::vector<std::uint8_t> buffer;
	message.serialize(buffer);
	ASSERT_EQ(43U, buffer.size());
	EXPECT_EQ(20817, little_endian(buffer, 1, 2)); // days since 1970
	EXPECT_EQ(471072500, little_endian(buffer, 3, 4)); // 0.0001 s since midnight
	EXPECT_EQ(-475000000000000000, little_endian(buffer, 7, 8));
	EXPECT_EQ(1795000000000000000, little_endian(buffer, 15, 8));
	EXPECT_EQ(std::numeric_limits<std::int64_t>::max(), little_endian(buffer, 23, 8)); // altitude not available
	EXPECT_EQ(0x4F, buffer[31]); // RTK fixed, system not known
	EXPECT_EQ(0xFF, buffer[33]); // satellites
	EXPECT_EQ(0x7FFF, little_endian(buffer, 34, 2)); // HDOP
	EXPECT_EQ(0x7FFF, little_endian(buffer, 36, 2)); // PDOP
	EXPECT_EQ(0x7FFFFFFF, little_endian(buffer, 38, 4)); // geoidal separation
	EXPECT_EQ(0, buffer[42]); // no reference stations follow
}
