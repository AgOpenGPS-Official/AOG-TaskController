#include "settings.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

class SettingsFile : public testing::Test
{
protected:
	std::filesystem::path directory;
	std::filesystem::path path;

	void SetUp() override
	{
		// CTest runs each test in its own process, possibly at the same time
		directory = std::filesystem::temp_directory_path() / (std::string("aog_tc_settings_") + testing::UnitTest::GetInstance()->current_test_info()->name());
		std::filesystem::remove_all(directory);
		std::filesystem::create_directories(directory);
		path = directory / "settings.json";
	}

	void TearDown() override
	{
		std::filesystem::remove_all(directory);
	}

	std::filesystem::path bad_path(std::time_t time) const
	{
		return directory / ("settings.json." + std::to_string(time) + ".bad");
	}

	std::ptrdiff_t file_count() const
	{
		return std::distance(std::filesystem::directory_iterator(directory), std::filesystem::directory_iterator());
	}

	void write(const std::string &text) const
	{
		std::ofstream(path, std::ios::binary) << text;
	}

	void expect_defaults_and_moved_aside(const std::string &text) const
	{
		write(text);
		Settings settings;
		bool loaded = true;
		const std::time_t before = std::time(nullptr);
		ASSERT_NO_THROW(loaded = settings.load(path));
		EXPECT_FALSE(loaded);
		EXPECT_EQ(3, settings.get_tc_version());
		const std::time_t after = std::time(nullptr);
		EXPECT_FALSE(std::filesystem::exists(path));
		std::ifstream bad(std::filesystem::exists(bad_path(before)) ? bad_path(before) : bad_path(after), std::ios::binary);
		ASSERT_TRUE(bad.is_open());
		EXPECT_EQ(text, std::string(std::istreambuf_iterator<char>(bad), {}));
	}
};

TEST_F(SettingsFile, ValidFileIsLoaded)
{
	write(R"({"tcVersion": 4, "subnet": [10, 0, 7]})");
	Settings settings;
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ(4, settings.get_tc_version());
	EXPECT_EQ("10.0.7.0", settings.get_subnet_string());
	EXPECT_TRUE(std::filesystem::exists(path));
	EXPECT_EQ(1, file_count());
}

TEST_F(SettingsFile, MissingFileKeepsTheDefaults)
{
	Settings settings;
	EXPECT_FALSE(settings.load(path));
	EXPECT_EQ(3, settings.get_tc_version());
	EXPECT_EQ(0, file_count());
}

TEST_F(SettingsFile, MissingCommaDoesNotStopTheProgram)
{
	expect_defaults_and_moved_aside("{\n    \"tcVersion\": 4\n    \"vtEnabled\": false\n}");
}

TEST_F(SettingsFile, EmptyFileDoesNotStopTheProgram)
{
	expect_defaults_and_moved_aside("");
}

TEST_F(SettingsFile, FileThatIsNoObjectDoesNotStopTheProgram)
{
	expect_defaults_and_moved_aside("[1, 2]");
}

TEST_F(SettingsFile, EarlierBadFileIsKept)
{
	std::ofstream(bad_path(1), std::ios::binary) << "earlier";
	expect_defaults_and_moved_aside("{");
	EXPECT_TRUE(std::filesystem::exists(bad_path(1)));
	EXPECT_EQ(2, file_count());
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

TEST_F(SettingsFile, LanguageValuesAreLoaded)
{
	write(R"({"languageCode": "de", "countryCode": "", "languageFormats": [16, 0, 85, 0]})");
	Settings settings;
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ("de", settings.get_language_code());
	EXPECT_EQ("", settings.get_country_code());
	EXPECT_EQ((std::array<std::uint8_t, 4>{ 16, 0, 85, 0 }), settings.get_language_formats());

	write("{}");
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ(Settings().get_language_formats(), settings.get_language_formats());
}

TEST_F(SettingsFile, BadLanguageValuesFallBackOneByOne)
{
	const Settings defaults;
	Settings settings;
	write(R"({"languageCode": "english", "countryCode": "1A", "languageFormats": [1, 2, 3], "tcVersion": 4})");
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ(defaults.get_language_code(), settings.get_language_code());
	EXPECT_EQ(defaults.get_country_code(), settings.get_country_code());
	EXPECT_EQ(defaults.get_language_formats(), settings.get_language_formats());
	EXPECT_EQ(4, settings.get_tc_version());

	write(R"({"languageCode": "x", "countryCode": "HU", "languageFormats": [0, 0, 256, 0]})");
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ(defaults.get_language_code(), settings.get_language_code());
	EXPECT_EQ("HU", settings.get_country_code());
	EXPECT_EQ(defaults.get_language_formats(), settings.get_language_formats());

	write(R"({"languageCode": "de", "languageFormats": "x"})");
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ("de", settings.get_language_code());
	EXPECT_EQ(defaults.get_language_formats(), settings.get_language_formats());
}

TEST_F(SettingsFile, TcNumberIsLoadedAndFallsBack)
{
	write(R"({"tcNumber": 5})");
	Settings settings;
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ(5, settings.get_tc_number());

	write(R"({"tcNumber": "five", "tcVersion": 2})");
	EXPECT_TRUE(settings.load(path));
	EXPECT_EQ(1, settings.get_tc_number());
	EXPECT_EQ(2, settings.get_tc_version());
}
