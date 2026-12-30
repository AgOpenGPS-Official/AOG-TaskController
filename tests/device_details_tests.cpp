/**
 * @brief Tests for the texts of the Device details page on the VT
 */

#include "device_details.hpp"

#include "AOG_TC.iop.h"

#include <gtest/gtest.h>

TEST(NameDetails, FitOnTheirLines)
{
	DeviceName name;
	name.address = 253;
	name.fullName = 0xA00086000D000001ULL;
	name.manufacturer = 2047;
	name.identity = 2097151;
	name.functionCode = 255;
	name.functionInstance = 31;
	name.ecuInstance = 7;
	name.deviceClassInstance = 15;
	name.industryGroup = 2;
	name.canChangeAddress = true;
	for (int deviceClass = 0; deviceClass < 128; deviceClass++)
	{
		name.deviceClass = static_cast<std::uint8_t>(deviceClass);
		const auto lines = name_details(name);
		ASSERT_EQ(7u, lines.size());
		for (const auto &line : lines)
		{
			EXPECT_LE(line.label.size(), static_cast<std::size_t>(DetailLabel0_LEN)) << line.label;
			EXPECT_LE(line.text.size(), static_cast<std::size_t>(DetailValue0_LEN)) << line.text;
		}
		EXPECT_EQ("253, can change", lines.front().text);
		EXPECT_EQ("A00086000D000001", lines.back().text);
	}
}

TEST(NameDetails, NamesTheMaker)
{
	DeviceName name;
	name.manufacturer = 104;
	EXPECT_EQ("Claas (104)", name_details(name)[1].text);
	name.manufacturer = 2047;
	EXPECT_EQ("number 2047", name_details(name)[1].text);
}

TEST(ShortDetailsTitle, RowNamesFit)
{
	for (const std::string name : { "Other task controller", "Other virtual terminal", "Other Tractor ECU", "Task controller" })
	{
		EXPECT_LE(details_title(name).size(), static_cast<std::size_t>(DetailsTitle_LEN)) << name;
	}
	EXPECT_EQ("Other TC", details_title("Other task controller"));
	EXPECT_EQ("AMAZONE UX", details_title("AMAZONE UX"));
}

TEST(TrackLevelText, NamesTheLevelsAndTheAgreedOne)
{
	EXPECT_EQ("", track_level_text(0, std::nullopt, false));
	EXPECT_EQ("supports level 1; uses level 1", track_level_text(1, 1, true));
	EXPECT_EQ("supports levels 1, 2, 3; uses level 1", track_level_text(7, 1, true));
	EXPECT_EQ("supports level 2; no common level", track_level_text(2, 0, false));
	EXPECT_EQ("supports levels 1, 3", track_level_text(5, std::nullopt, false));
	EXPECT_EQ("supports level 1; asked for level 1", track_level_text(1, 1, false));
}

TEST(WrapDetails, BreaksAtSpacesAndKeepsTheLabelOnTheFirstLine)
{
	const auto lines = wrap_details({ { "A", "one two three" }, { "B", "" }, { "C", "0123456789ab" }, { "D", "exactly8" } }, 8);
	ASSERT_EQ(6u, lines.size());
	EXPECT_EQ("A", lines[0].label);
	EXPECT_EQ("one two", lines[0].text);
	EXPECT_EQ("", lines[1].label);
	EXPECT_EQ("three", lines[1].text);
	EXPECT_EQ("B", lines[2].label);
	EXPECT_EQ("01234567", lines[3].text);
	EXPECT_EQ("89ab", lines[4].text);
	EXPECT_EQ("exactly8", lines[5].text);
}

TEST(DetailPages, AtLeastOne)
{
	EXPECT_EQ(1u, detail_page_count(0));
	EXPECT_EQ(1u, detail_page_count(DETAIL_LINES_PER_PAGE));
	EXPECT_EQ(2u, detail_page_count(DETAIL_LINES_PER_PAGE + 1));
	EXPECT_EQ(DETAIL_LINES_PER_PAGE, static_cast<std::size_t>(DetailValue0_COUNT));
}
