/**
 * @brief Unit tests for DistanceCounter, which turns AOG's resettable trip meter into a monotonic machine distance.
 */

#include "distance_counter.hpp"

#include <gtest/gtest.h>

TEST(DistanceCounter, FirstReadingPastTheCapOnlySetsTheBaseline)
{
	DistanceCounter counter;
	EXPECT_EQ(0u, counter.update(5'000'000));
}

TEST(DistanceCounter, FirstReadingWithinTheCapOnlySetsTheBaseline)
{
	DistanceCounter counter;
	EXPECT_EQ(0u, counter.update(50'000));
}

TEST(DistanceCounter, ForwardStepIsAddedAndARepeatAddsNothing)
{
	DistanceCounter counter;
	counter.update(5'000'000);
	EXPECT_EQ(100u, counter.update(5'000'100));
	EXPECT_EQ(100u, counter.update(5'000'100));
}

TEST(DistanceCounter, AogResetKeepsTheTotal)
{
	DistanceCounter counter;
	counter.update(0);
	counter.update(20'000);
	EXPECT_EQ(20'000u, counter.update(0));
	EXPECT_EQ(20'250u, counter.update(250)) << "counting continues from the reset";
}

TEST(DistanceCounter, AogWrapPast9999MetresKeepsTheTotal)
{
	DistanceCounter counter;
	counter.update(9'998'200);
	counter.update(9'999'000);
	EXPECT_EQ(800u, counter.update(120));
	EXPECT_EQ(1'800u, counter.update(1'120)) << "counting continues after the wrap";
}

TEST(DistanceCounter, OlderReadingKeepsTheTotal)
{
	DistanceCounter counter;
	counter.update(5'000'000);
	counter.update(5'000'100);
	EXPECT_EQ(100u, counter.update(5'000'050));
	EXPECT_EQ(250u, counter.update(5'000'200)) << "the next reading is counted from the older one";
}

TEST(DistanceCounter, LateDatagramFromBeforeTheResetIsNotCounted)
{
	DistanceCounter counter;
	counter.update(9'000'000);
	counter.update(9'000'100);
	counter.update(0);
	EXPECT_EQ(100u, counter.update(9'000'100));
	counter.update(200);
	EXPECT_EQ(200u, counter.update(300)) << "counting continues after it";
}

TEST(DistanceCounter, StepOfExactly100MetresIsCounted)
{
	DistanceCounter counter;
	counter.update(0);
	EXPECT_EQ(100'000u, counter.update(100'000));
}

TEST(DistanceCounter, StepLongerThan100MetresIsNotCounted)
{
	DistanceCounter counter;
	counter.update(0);
	counter.update(100'000);
	EXPECT_EQ(100'000u, counter.update(200'001));
}

TEST(DistanceCounter, NegativeReadingKeepsTheTotal)
{
	DistanceCounter counter;
	counter.update(9'000'000);
	counter.update(9'000'100);
	EXPECT_EQ(100u, counter.update(-1));
	EXPECT_EQ(200u, counter.update(9'000'200)) << "the next reading is counted from the last valid one";
}

TEST(DistanceCounter, TotalWrapsPastTheIsoLimit)
{
	DistanceCounter counter;
	counter.totalMm = 0xFAFFFF00;
	counter.lastAogTripMm = 0;
	EXPECT_EQ(0x100u, counter.update(0x200));
}
