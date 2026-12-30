#include "tc_number_choice.hpp"

#include <gtest/gtest.h>

namespace
{
	isobus::NAME device(std::uint8_t function, std::uint8_t instance, std::uint8_t deviceClass = 0, std::uint8_t industryGroup = 2)
	{
		isobus::NAME name(0);
		name.set_function_code(function);
		name.set_function_instance(instance);
		name.set_device_class(deviceClass);
		name.set_industry_group(industryGroup);
		return name;
	}
} // namespace

TEST(TcNumberChoice, FirstStartTakesTheLowestFreeNumber)
{
	EXPECT_EQ(1, choose_tc_number(0, 0));
	EXPECT_EQ(2, choose_tc_number(0b1, 0));
	EXPECT_EQ(1, choose_tc_number(0b10, 0));
	EXPECT_EQ(3, choose_tc_number(0b1011, 0));
}

// The tractor's own TC can start after us: number 1 looks free then, but we gave it up last time
TEST(TcNumberChoice, KeepsTheLastNumberWhileItIsFree)
{
	EXPECT_EQ(2, choose_tc_number(0, 2));
	EXPECT_EQ(2, choose_tc_number(0b1, 2));
	EXPECT_EQ(32, choose_tc_number(0b1, 32));
}

TEST(TcNumberChoice, LeavesATakenLastNumber)
{
	EXPECT_EQ(2, choose_tc_number(0b1, 1));
	EXPECT_EQ(1, choose_tc_number(0b10, 2));
	EXPECT_EQ(3, choose_tc_number(0b11, 2));
	EXPECT_EQ(31, choose_tc_number(0xBFFFFFFF, 32));
	EXPECT_EQ(1, choose_tc_number(0, 33)) << "a number from a broken file";
	EXPECT_EQ(std::nullopt, choose_tc_number(0xFFFFFFFF, 1));
}

TEST(TcNumberChoice, OnlyTaskControllersTakeANumber)
{
	EXPECT_EQ(0b1u, taken_tc_number(device(130, 0)));
	EXPECT_EQ(0b10u, taken_tc_number(device(130, 1)));
	EXPECT_EQ(0x80000000u, taken_tc_number(device(130, 31)));
	EXPECT_EQ(0u, taken_tc_number(device(134, 0))) << "Tractor ECU";
	EXPECT_EQ(0u, taken_tc_number(device(130, 0, 6))) << "function 130 of a sprayer";
	EXPECT_EQ(0u, taken_tc_number(device(130, 0, 0, 1))) << "on-highway";
}

TEST(TcAddress, OnlyTcNumberOneAsksFor247)
{
	EXPECT_EQ(247, preferred_tc_address(1));
	for (int number = 2; number <= 32; number++)
	{
		EXPECT_EQ(210, preferred_tc_address(static_cast<std::uint8_t>(number))) << "TC number " << number;
	}
}
