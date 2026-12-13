/**
 * @brief Unit tests for the rate sources page: row texts, the source cycle, the warning line, asking again and paging.
 */

#include "AOG_TC.iop.h"
#include "rate_page.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <iterator>
#include <string>

constexpr std::uint16_t VOLUME = 1;
constexpr std::uint16_t MASS = 6;
constexpr std::uint16_t COUNT = 11;

class RatePageTest : public testing::Test
{
protected:
	RateAssignmentRow &row(std::uint16_t ddi, const std::string &designator)
	{
		RateAssignmentRow added;
		added.clientName = 1;
		added.elementNumber = static_cast<std::uint16_t>(snapshot.rows.size() + 1);
		added.ddi = ddi;
		added.designator = designator;
		added.label = designator;
		snapshot.rows.push_back(added);
		return snapshot.rows.back();
	}

	void source(std::uint8_t id, std::uint16_t ddi, const std::string &name)
	{
		RateSourceInfo added;
		added.id = id;
		added.ddi = ddi;
		added.name = name;
		snapshot.sources.push_back(added);
	}

	RatePage page(std::size_t index = 0, const std::string &refusal = "", const std::string &pressedHint = "") const
	{
		return compute_rate_page(snapshot, index, refusal, pressedHint);
	}

	RateRowText first_row() const
	{
		const RatePage result = page();
		return result.rows.empty() ? RateRowText{} : result.rows.front();
	}

	RateSourceChoice next(RateAssignMode mode, std::uint8_t id)
	{
		snapshot.rows.clear();
		RateAssignmentRow &added = row(VOLUME, "Tank");
		added.mode = mode;
		added.source = id;
		return next_rate_source(snapshot.rows.front(), snapshot.sources);
	}

	RateAssignmentSnapshot snapshot;
};

TEST_F(RatePageTest, ElementLabels)
{
	RateAssignmentRow &bin = row(MASS, "Bin 1");
	EXPECT_EQ("Bin 1", first_row().element);

	bin.designator = bin.label = "Very long designator name";
	EXPECT_EQ("Very long designato", first_row().element) << "cut to the field";
	EXPECT_EQ(static_cast<std::size_t>(RateElement0_LEN), first_row().element.size());

	bin.share = 60;
	EXPECT_EQ("Very long desig 60%", first_row().element) << "the share is kept when cut";

	bin.label = bin.designator + " (2)";
	EXPECT_EQ("Very long d (2) 60%", first_row().element) << "the (2) and the share are kept when cut";
	EXPECT_EQ(static_cast<std::size_t>(RateElement0_LEN), first_row().element.size());

	bin.designator.clear();
	bin.label.clear();
	bin.share = 100;
	bin.elementNumber = 7;
	EXPECT_EQ("Element 7", first_row().element) << "empty designator";
	bin.label = " (2)";
	EXPECT_EQ("Element 7 (2)", first_row().element) << "empty designator with the implement number";

	bin.designator = bin.label = "D\xC3\xBCnger";
	EXPECT_EQ("D\xFCnger", first_row().element) << "UTF-8 designator goes out as ISO 8859-1";
}

TEST_F(RatePageTest, RowTexts)
{
	row(VOLUME, "A");
	row(MASS, "B");
	row(COUNT, "C");
	const RatePage types = page();
	EXPECT_EQ("Volume per area", types.rows[0].type);
	EXPECT_EQ("Mass per area", types.rows[1].type);
	EXPECT_EQ("Count per area", types.rows[2].type);

	snapshot.rows.clear();
	source(2, VOLUME, "Liquid N");
	source(3, VOLUME, "D\xC3\xBCnger");
	source(5, VOLUME, "");
	RateAssignmentRow &tank = row(VOLUME, "Tank");
	tank.mode = RateAssignMode::None;
	EXPECT_EQ("None", first_row().source);
	tank.mode = RateAssignMode::Auto;
	EXPECT_EQ("Auto", first_row().source);
	tank.mode = RateAssignMode::Source;
	tank.source = 2;
	EXPECT_EQ("2 Liquid N", first_row().source);
	tank.source = 3;
	EXPECT_EQ("3 D\xFCnger", first_row().source) << "UTF-8 name goes out as ISO 8859-1";
	tank.source = 5;
	EXPECT_EQ("5", first_row().source) << "empty name";
	tank.source = 4;
	EXPECT_EQ("4", first_row().source) << "id not in the list";

	tank.now = "Map 120 kg/ha";
	EXPECT_EQ("Map 120 kg/ha", first_row().now) << "passed through";
	tank.now = "\xC3\xA4";
	EXPECT_EQ("\xE4", first_row().now) << "UTF-8 goes out as ISO 8859-1";
}

TEST_F(RatePageTest, SourceCycle)
{
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::Auto, 0 }), next(RateAssignMode::None, 0)) << "None goes to Auto";
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::None, 0 }), next(RateAssignMode::Auto, 0)) << "Auto with no sources goes to None";
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::None, 0 }), next(RateAssignMode::Source, 3)) << "a source with no sources left goes to None";

	source(2, VOLUME, "Liquid N");
	source(5, VOLUME, "Starter");
	source(3, MASS, "Urea");
	source(7, 0, "Not in use");
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::Source, 2 }), next(RateAssignMode::Auto, 0)) << "Auto goes to the lowest available";
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::Source, 5 }), next(RateAssignMode::Source, 2)) << "the other type is skipped";
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::Source, 5 }), next(RateAssignMode::Source, 4)) << "an unavailable 4 moves on to 5";
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::None, 0 }), next(RateAssignMode::Source, 5)) << "the last one goes to None";
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::None, 0 }), next(RateAssignMode::Source, 7)) << "past the last one goes to None, ddi 0 is skipped";

	snapshot.sources.insert(snapshot.sources.begin(), RateSourceInfo{ 1, "First", VOLUME });
	EXPECT_EQ(RateSourceChoice({ RateAssignMode::Source, 1 }), next(RateAssignMode::Auto, 0)) << "order of the list does not matter";
}

TEST_F(RatePageTest, WarningOrder)
{
	EXPECT_EQ("Press a source to change it.", page().warning);

	snapshot.warning = "Choose a source for D\xC3\xBCnger";
	EXPECT_EQ("Choose a source for D\xFCnger", page().warning) << "the TC's warning as ISO 8859-1";
	EXPECT_EQ("D\xFCnger 2: refused", page(0, "", "D\xC3\xBCnger 2: refused").warning) << "the pressed row's hint before the TC's warning";
	EXPECT_EQ("Not changed", page(0, "Not changed", "D\xC3\xBCnger 2: refused").warning) << "the refusal comes first";
}

TEST_F(RatePageTest, FindsThePressedRow)
{
	row(VOLUME, "A");
	row(MASS, "B");
	row(MASS, "C");
	RateAssignmentRow pressed = snapshot.rows[1];
	snapshot.rows.erase(snapshot.rows.begin());
	snapshot.rows[0].hint = "now refused";

	const RateAssignmentRow *found = find_rate_row(snapshot, pressed);
	ASSERT_NE(nullptr, found) << "the row moved up one place";
	EXPECT_EQ("now refused", found->hint) << "the newer snapshot's row, not the copy";

	RateAssignmentRow otherType = pressed;
	otherType.ddi = VOLUME;
	EXPECT_EQ(nullptr, find_rate_row(snapshot, otherType)) << "same element, other rate type";

	RateAssignmentRow otherClient = pressed;
	otherClient.clientName = 2;
	EXPECT_EQ(nullptr, find_rate_row(snapshot, otherClient)) << "other implement";

	EXPECT_EQ(nullptr, find_rate_row(snapshot, RateAssignmentRow())) << "nothing pressed";
}

TEST_F(RatePageTest, AskAgain)
{
	for (int i = 1; i <= 9; ++i)
	{
		row(VOLUME, "Bin " + std::to_string(i));
	}
	EXPECT_FALSE(page().canAskAgain) << "no row asks";

	snapshot.rows[8].canAskAgain = true;
	EXPECT_TRUE(page(0).canAskAgain) << "the row is on page 2, viewed on page 1";
}

TEST_F(RatePageTest, Paging)
{
	const std::size_t rowCounts[] = { 0, 1, 8, 9, 12 };
	const std::size_t pageCounts[] = { 1, 1, 1, 2, 2 };
	for (std::size_t i = 0; i < std::size(rowCounts); ++i)
	{
		snapshot.rows.clear();
		for (std::size_t n = 1; n <= rowCounts[i]; ++n)
		{
			row(MASS, "Bin " + std::to_string(n));
		}
		const RatePage first = page(0);
		EXPECT_EQ(pageCounts[i], first.pages) << rowCounts[i] << " rows";
		EXPECT_EQ(std::min<std::size_t>(rowCounts[i], RATE_ROWS_PER_PAGE), first.rows.size()) << rowCounts[i] << " rows";
		EXPECT_EQ(0u, first.page) << rowCounts[i] << " rows";
	}

	const RatePage second = page(1);
	EXPECT_EQ(1u, second.page);
	ASSERT_EQ(4u, second.rows.size());
	EXPECT_EQ("Bin 9", second.rows[0].element) << "page 2 starts at the ninth element";

	const RatePage past = page(5);
	EXPECT_EQ(1u, past.page) << "a page past the end is clamped";
	EXPECT_EQ(4u, past.rows.size());

	snapshot.rows.clear();
	EXPECT_EQ(0u, page(3).page);
	EXPECT_TRUE(page(3).rows.empty());
}
