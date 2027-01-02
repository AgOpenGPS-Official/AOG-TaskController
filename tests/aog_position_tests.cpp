/**
 * @brief Reading the corrected position (PGN 0x64) and the receiver's own (PGN 0xD6).
 */
#include "aog_position.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <limits>
#include <vector>

static std::vector<std::uint8_t> payload(std::initializer_list<double> values)
{
	std::vector<std::uint8_t> data(values.size() * sizeof(double));
	std::memcpy(data.data(), std::data(values), data.size());
	return data;
}

TEST(AogPositionTest, ReadsLongitudeFirstThenLatitudeAndHeading)
{
	const auto position = parse_aog_position(payload({ 19.0402, 47.4979, 123.5 }));
	ASSERT_TRUE(position);
	EXPECT_DOUBLE_EQ(19.0402, position->longitude);
	EXPECT_DOUBLE_EQ(47.4979, position->latitude);
	ASSERT_TRUE(position->headingDegrees);
	EXPECT_DOUBLE_EQ(123.5, *position->headingDegrees);
}

TEST(AogPositionTest, OlderAogSendsNoHeading)
{
	const auto position = parse_aog_position(payload({ 19.0402, 47.4979 }));
	ASSERT_TRUE(position);
	EXPECT_FALSE(position->headingDegrees);
}

TEST(AogPositionTest, RejectsWhatIsNotAPosition)
{
	const double nan = std::numeric_limits<double>::quiet_NaN();
	EXPECT_FALSE(parse_aog_position(payload({ 19.0 })));
	EXPECT_FALSE(parse_aog_position(payload({ nan, 47.0, 0.0 })));
	EXPECT_FALSE(parse_aog_position(payload({ 19.0, nan, 0.0 })));
	EXPECT_FALSE(parse_aog_position(payload({ 180.1, 47.0, 0.0 })));
	EXPECT_FALSE(parse_aog_position(payload({ 19.0, -90.1, 0.0 })));
	EXPECT_FALSE(parse_aog_position(payload({ 0.0, 0.0, 0.0 })));
	// AgIO fills in the largest double when it has no position
	EXPECT_FALSE(parse_aog_position(payload({ std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), 0.0 })));
}

TEST(AogPositionTest, KeepsThePositionWhenOnlyTheHeadingIsBad)
{
	for (const double heading : { std::numeric_limits<double>::quiet_NaN(), -1.0, 572.9 })
	{
		const auto position = parse_aog_position(payload({ 19.0, 47.0, heading }));
		ASSERT_TRUE(position);
		EXPECT_FALSE(position->headingDegrees);
	}
}

static constexpr float NO_HEADING = std::numeric_limits<float>::max();

static std::vector<std::uint8_t> receiver_payload(double longitude, double latitude, float dualHeading, float course, std::uint8_t quality)
{
	std::vector<std::uint8_t> data(51);
	std::memcpy(data.data(), &longitude, 8);
	std::memcpy(data.data() + 8, &latitude, 8);
	std::memcpy(data.data() + 16, &dualHeading, 4);
	std::memcpy(data.data() + 20, &course, 4);
	data[38] = quality;
	return data;
}

TEST(ReceiverPositionTest, ReadsPositionAndCourse)
{
	const auto position = parse_receiver_position(receiver_payload(19.0402, 47.4979, NO_HEADING, 123.5F, 4));
	ASSERT_TRUE(position);
	EXPECT_DOUBLE_EQ(19.0402, position->longitude);
	EXPECT_DOUBLE_EQ(47.4979, position->latitude);
	ASSERT_TRUE(position->headingDegrees);
	EXPECT_DOUBLE_EQ(123.5, *position->headingDegrees);
	EXPECT_TRUE(position->headingIsCourse);
}

TEST(ReceiverPositionTest, IgnoresTheUncorrectedDualAntennaHeading)
{
	const auto position = parse_receiver_position(receiver_payload(19.0, 47.0, 90.0F, 270.0F, 4));
	ASSERT_TRUE(position && position->headingDegrees);
	EXPECT_DOUBLE_EQ(270.0, *position->headingDegrees);
	EXPECT_TRUE(position->headingIsCourse);

	const auto withoutCourse = parse_receiver_position(receiver_payload(19.0, 47.0, 90.0F, NO_HEADING, 4));
	ASSERT_TRUE(withoutCourse);
	EXPECT_FALSE(withoutCourse->headingDegrees);
	EXPECT_FALSE(withoutCourse->headingIsCourse);
}

TEST(ReceiverPositionTest, KeepsThePositionWithoutAnyHeading)
{
	const auto position = parse_receiver_position(receiver_payload(19.0, 47.0, NO_HEADING, NO_HEADING, 1));
	ASSERT_TRUE(position);
	EXPECT_FALSE(position->headingDegrees);
	EXPECT_FALSE(position->headingIsCourse);
}

TEST(ReceiverPositionTest, RejectsNoFixAndWhatIsNotAPosition)
{
	const double none = std::numeric_limits<double>::max();
	EXPECT_FALSE(parse_receiver_position(receiver_payload(19.0, 47.0, NO_HEADING, 10.0F, 0)));
	EXPECT_FALSE(parse_receiver_position(receiver_payload(none, none, NO_HEADING, 10.0F, 4)));
	auto tooShort = receiver_payload(19.0, 47.0, NO_HEADING, 10.0F, 4);
	tooShort.resize(38);
	EXPECT_FALSE(parse_receiver_position(tooShort));
}
