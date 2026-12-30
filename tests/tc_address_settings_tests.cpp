#include "settings.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

class TcAddressSettings : public testing::Test
{
protected:
	std::filesystem::path folder;

	void SetUp() override
	{
		// CTest runs each test in its own process, possibly at the same time. The folder keeps the user's own settings out.
		folder = std::filesystem::temp_directory_path() / (std::string("aog_tc_address_") + testing::UnitTest::GetInstance()->current_test_info()->name());
		std::filesystem::remove_all(folder);
		std::filesystem::create_directories(folder);
#if defined(_WIN32)
		_putenv_s("XDG_CONFIG_HOME", folder.string().c_str());
#else
		setenv("XDG_CONFIG_HOME", folder.string().c_str(), 1);
#endif
	}

	void TearDown() override
	{
		std::filesystem::remove_all(folder);
	}
};

TEST_F(TcAddressSettings, EachNumberKeepsItsOwnAddress)
{
	{
		Settings settings;
		EXPECT_FALSE(settings.get_tc_address(1).has_value());
		ASSERT_TRUE(settings.set_tc_address(1, 247));
		ASSERT_TRUE(settings.set_tc_address(1, 129)) << "lost 247 to the tractor's own TC";
		ASSERT_TRUE(settings.set_tc_address(3, 210));
	}
	Settings settings;
	ASSERT_TRUE(settings.load());
	EXPECT_EQ(129, settings.get_tc_address(1));
	EXPECT_EQ(210, settings.get_tc_address(3));
	EXPECT_FALSE(settings.get_tc_address(2).has_value());
}

TEST_F(TcAddressSettings, IgnoresWhatWeMayNotClaim)
{
	std::ofstream(Settings::get_filename_path("settings.json")) << R"({"tcAddresses": {"1": 38, "2": 248, "0": 200, "33": 200, "x": 200, "4": 128, "5": 247}})";
	Settings settings;
	ASSERT_TRUE(settings.load());
	for (const std::uint8_t number : { 0, 1, 2, 33 })
	{
		EXPECT_FALSE(settings.get_tc_address(number).has_value());
	}
	EXPECT_EQ(128, settings.get_tc_address(4));
	EXPECT_EQ(247, settings.get_tc_address(5));
}

TEST_F(TcAddressSettings, KeepsTheOtherSettingsWhenTheAddressesAreBroken)
{
	std::ofstream(Settings::get_filename_path("settings.json")) << R"({"tcNumber": 3, "tcAddresses": [210], "countryCode": "HU"})";
	Settings settings;
	ASSERT_TRUE(settings.load());
	EXPECT_EQ(3, settings.get_tc_number());
	EXPECT_FALSE(settings.get_tc_address(3).has_value());
	EXPECT_EQ("HU", settings.get_country_code());
}
