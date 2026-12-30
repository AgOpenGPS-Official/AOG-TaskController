/**
 * @brief Reading AOG's corrected position (PGN 0x64).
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
