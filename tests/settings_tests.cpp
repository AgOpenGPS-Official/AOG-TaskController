#include "settings.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

class SettingsFile : public testing::Test
{
protected:
	std::filesystem::path path;

	void SetUp() override
	{
		// CTest runs each test in its own process, possibly at the same time
		path = std::filesystem::temp_directory_path() / (std::string("aog_tc_settings_") + testing::UnitTest::GetInstance()->current_test_info()->name() + ".json");
		remove_files();
	}

	void TearDown() override
	{
		remove_files();
	}

	std::filesystem::path copy_path() const
	{
		return path.string() + ".invalid";
	}

	void remove_files() const
	{
		std::filesystem::remove(path);
		std::filesystem::remove(copy_path());
	}

	void write(const std::string &text) const
	{
		std::ofstream(path, std::ios::binary) << text;
	}

	void expect_defaults_and_a_copy(const std::string &text) const
	{
		write(text);
		Settings settings;
		bool loaded = true;
		ASSERT_NO_THROW(loaded = settings.load(path));
		EXPECT_FALSE(loaded);
		EXPECT_EQ(3, settings.get_tc_version());
		std::ifstream copy(copy_path(), std::ios::binary);
		ASSERT_TRUE(copy.is_open());
		EXPECT_EQ(text, std::string(std::istreambuf_iterator<char>(copy), {}));
	}
};

TEST_F(SettingsFile, ValidFileIsLoaded)
{
	write(R"({"tcVersion": 4, "subnet": [10, 0, 7]})");
	Settings settings;
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ(4, settings.get_tc_version());
	EXPECT_EQ("10.0.7.0", settings.get_subnet_string());
	EXPECT_FALSE(std::filesystem::exists(copy_path()));
}

TEST_F(SettingsFile, MissingFileKeepsTheDefaults)
{
	Settings settings;
	EXPECT_FALSE(settings.load(path));
	EXPECT_EQ(3, settings.get_tc_version());
	EXPECT_FALSE(std::filesystem::exists(copy_path()));
}

TEST_F(SettingsFile, MissingCommaDoesNotStopTheProgram)
{
	expect_defaults_and_a_copy("{\n    \"tcVersion\": 4\n    \"vtEnabled\": false\n}");
}

TEST_F(SettingsFile, EmptyFileDoesNotStopTheProgram)
{
	expect_defaults_and_a_copy("");
}

TEST_F(SettingsFile, FileThatIsNoObjectDoesNotStopTheProgram)
{
	expect_defaults_and_a_copy("[1, 2]");
}

TEST_F(SettingsFile, WrongValuesFallBackOneByOne)
{
	write(R"({"tcVersion": "four", "vtEnabled": "yes", "subnet": [192, 168, 500], "countryCode": "HU"})");
	Settings settings;
	Settings defaults;
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ(3, settings.get_tc_version());
	EXPECT_EQ(defaults.get_subnet_string(), settings.get_subnet_string());
	EXPECT_EQ("HU", settings.get_country_code());
}
