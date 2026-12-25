#include "tc_number_conflict.hpp"

#include <gtest/gtest.h>

namespace
{
	isobus::NAME make_name(std::uint16_t manufacturer, std::uint8_t function, std::uint8_t functionInstance, std::uint8_t deviceClass = 0, std::uint8_t industryGroup = 2)
	{
		isobus::NAME name(0);
		name.set_arbitrary_address_capable(true);
		name.set_industry_group(industryGroup);
		name.set_device_class(deviceClass);
		name.set_function_code(function);
		name.set_function_instance(functionInstance);
		name.set_manufacturer_code(manufacturer);
		name.set_identity_number(20);
		return name;
	}

	constexpr std::uint8_t TC = 130;
	constexpr std::uint8_t TECU = 134;
} // namespace

TEST(TcNumberConflict, SameFunctionInstanceIsAConflict)
{
	EXPECT_TRUE(is_tc_number_conflict(make_name(1407, TC, 0), make_name(94, TC, 0)));
	EXPECT_TRUE(is_tc_number_conflict(make_name(1407, TC, 3), make_name(94, TC, 3)));
}

TEST(TcNumberConflict, AnotherTcNumberIsNoConflict)
{
	EXPECT_FALSE(is_tc_number_conflict(make_name(1407, TC, 1), make_name(94, TC, 0)));
	EXPECT_FALSE(is_tc_number_conflict(make_name(1407, TC, 0), make_name(94, TC, 1)));
}

TEST(TcNumberConflict, OnlyTaskControllersCount)
{
	EXPECT_FALSE(is_tc_number_conflict(make_name(1407, TC, 0), make_name(94, TECU, 0)));
	EXPECT_FALSE(is_tc_number_conflict(make_name(1407, TC, 0), make_name(94, TC, 0, 6))) << "130 means something else in another device class";
	EXPECT_FALSE(is_tc_number_conflict(make_name(1407, TC, 0), make_name(94, TC, 0, 0, 1))) << "and in another industry group";
}

TEST(TcNumberConflict, OurOwnNameIsNoConflict)
{
	EXPECT_FALSE(is_tc_number_conflict(make_name(1407, TC, 0), make_name(1407, TC, 0)));
}

TEST(TcNumberConflict, NumberIsFunctionInstancePlusOne)
{
	EXPECT_EQ(1, get_tc_number(make_name(94, TC, 0)));
	EXPECT_EQ(32, get_tc_number(make_name(94, TC, 31)));
}
