/**
 * @brief Tests for the generic settings editor API in Settings (editable_settings, get/set by key)
 *
 * The test executable has its own PROJECT_NAME (and XDG_CONFIG_HOME on Linux), so it saves to a
 * config directory of its own and never touches the developer's settings.json.
 */
#include "settings.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <set>

namespace
{
	class SettingsEditor : public ::testing::Test
	{
	protected:
		void SetUp() override
		{
			std::error_code ec;
			std::filesystem::remove(Settings::get_filename_path("settings.json"), ec);
		}

		Settings settings;
	};
} // namespace

TEST_F(SettingsEditor, KeysAreUniqueAndDescribed)
{
	std::set<std::string> keys;
	for (const SettingDescription &d : Settings::editable_settings())
	{
		EXPECT_TRUE(keys.insert(d.key).second) << d.key;
		EXPECT_FALSE(d.effect.empty()) << d.key;
		EXPECT_LE(d.key.size(), 30U) << d.key << " does not fit the VT list item";
		EXPECT_LE(d.effect.size(), 25U) << d.key << " effect does not fit the VT detail line";
		EXPECT_LE(d.minimum, d.maximum) << d.key;
	}
	EXPECT_LE(keys.size(), 24U) << "the VT list has 24 items";
	EXPECT_TRUE(keys.count("sectionControlOnConnect"));
	EXPECT_TRUE(keys.count("tcVersion"));
	EXPECT_TRUE(keys.count("subnet"));
}

TEST_F(SettingsEditor, ReadsDefaultsByKey)
{
	EXPECT_EQ(settings.get_number("sectionControlOnConnect"), 1);
	EXPECT_EQ(settings.get_text("sectionControlOnConnect"), "on");
	EXPECT_EQ(settings.get_text("announceTcGeo"), "off");
	EXPECT_EQ(settings.get_number("tcVersion"), 3);
	EXPECT_EQ(settings.get_text("tcVersion"), "3");
	EXPECT_EQ(settings.get_text("subnet"), "192.168.5");
	EXPECT_EQ(settings.get_number("subnet"), std::nullopt);
	EXPECT_EQ(settings.get_text("languageCode"), "en");
	EXPECT_EQ(settings.get_text("noSuchKey"), std::nullopt);
}

TEST_F(SettingsEditor, RejectsInvalidValuesWithoutChangingThem)
{
	EXPECT_EQ(settings.set_number("tcVersion", 5), SettingWrite::Invalid);
	EXPECT_EQ(settings.set_number("tcVersion", -1), SettingWrite::Invalid);
	EXPECT_EQ(settings.set_number("announceTcGeo", 2), SettingWrite::Invalid);
	EXPECT_EQ(settings.set_number("subnet", 1), SettingWrite::Invalid);
	EXPECT_EQ(settings.set_text("tcVersion", "2"), SettingWrite::Invalid);
	for (const char *subnet : { "", "192.168", "192.168.5.0", "256.1.1", "1..2", "a.b.c", "1.2.3 ", "1234.1.1" })
	{
		EXPECT_EQ(settings.set_text("subnet", subnet), SettingWrite::Invalid) << '"' << subnet << '"';
	}
	EXPECT_EQ(settings.set_text("languageCode", "eng"), SettingWrite::Invalid);
	EXPECT_EQ(settings.set_text("countryCode", "1A"), SettingWrite::Invalid);
	EXPECT_EQ(settings.set_number("noSuchKey", 1), SettingWrite::UnknownKey);
	EXPECT_EQ(settings.set_text("noSuchKey", "x"), SettingWrite::UnknownKey);

	EXPECT_EQ(settings.get_number("tcVersion"), 3);
	EXPECT_EQ(settings.get_text("subnet"), "192.168.5");
	EXPECT_EQ(settings.get_text("languageCode"), "en");
	EXPECT_FALSE(std::filesystem::exists(Settings::get_filename_path("settings.json")));
}

TEST_F(SettingsEditor, SavedValuesSurviveAReload)
{
	EXPECT_EQ(settings.set_number("announceTcGeo", 1), SettingWrite::Saved);
	EXPECT_EQ(settings.set_number("tcVersion", 4), SettingWrite::Saved);
	EXPECT_EQ(settings.set_text("subnet", "10.0.12"), SettingWrite::Saved);
	EXPECT_EQ(settings.set_text("countryCode", "HU"), SettingWrite::Saved);

	Settings reloaded;
	ASSERT_TRUE(reloaded.load());
	EXPECT_TRUE(reloaded.is_announce_tc_geo());
	EXPECT_EQ(reloaded.get_tc_version(), 4);
	const std::array<std::uint8_t, 3> subnet{ 10, 0, 12 };
	EXPECT_EQ(reloaded.get_subnet(), subnet);
	EXPECT_EQ(reloaded.get_country_code(), "HU");
}
