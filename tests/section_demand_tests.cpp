/**
 * @brief Unit tests for SectionDemand: when PGN 229 counts as resumed, and the working-without-demand warning.
 */

#include "section_demand.hpp"

#include <gtest/gtest.h>

TEST(SectionDemand, ResumesAfterAGap)
{
	SectionDemand demand;
	EXPECT_TRUE(demand.receive({ true }, 1000)) << "the first one opens a field";
	EXPECT_FALSE(demand.receive({ true }, 1100));
	EXPECT_TRUE(demand.receive({ true }, 1100 + SectionDemand::TIMEOUT_MS));
}

TEST(SectionDemand, DescribesTheSectionsThatAreOn)
{
	EXPECT_EQ("3 on: 1-2,4", SectionDemand::describe({ true, true, false, true }, 0));
	EXPECT_EQ("1 on: 1", SectionDemand::describe({ true, false, true }, 2));
	EXPECT_EQ("all off", SectionDemand::describe({ false, false }, 0));
}

TEST(SectionDemand, WarnsWhenWorkingWithoutDemand)
{
	SectionDemand demand;
	demand.receive({ false }, 0);
	demand.update_arriving(0);
	const std::uint32_t warnMs = SectionDemand::WORKING_WITHOUT_DEMAND_WARNING_MS;

	EXPECT_EQ(SectionDemand::Warning::None, demand.check_working(1, "0x80", true, { true }, 0));
	EXPECT_EQ(SectionDemand::Warning::Raised, demand.check_working(1, "0x80", true, { true }, warnMs));
	EXPECT_TRUE(demand.is_warned(1));
	EXPECT_EQ(SectionDemand::Warning::Cleared, demand.check_working(1, "0x80", false, { true }, warnMs + 1000));
	EXPECT_FALSE(demand.is_warned(1));
}

TEST(SectionDemand, StopsArrivingAfterTheTimeout)
{
	SectionDemand demand;
	demand.receive({ true }, 0);
	demand.update_arriving(SectionDemand::TIMEOUT_MS - 1);
	EXPECT_TRUE(demand.is_arriving());
	demand.update_arriving(SectionDemand::TIMEOUT_MS);
	EXPECT_FALSE(demand.is_arriving());
}

TEST(SectionDemand, NoWarningWhileAogAsksForASection)
{
	SectionDemand demand;
	demand.receive({ false, true }, 0);
	demand.update_arriving(0);
	const std::uint32_t warnMs = SectionDemand::WORKING_WITHOUT_DEMAND_WARNING_MS;

	EXPECT_EQ(SectionDemand::Warning::None, demand.check_working(1, "0x80", true, { true, true }, 0));
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_working(1, "0x80", true, { true, true }, warnMs));
	EXPECT_FALSE(demand.is_warned(1));
}

// Grouped sections (groupOverlappingSections) follow a shared AOG section
TEST(SectionDemand, GroupedSectionsFollowTheirAogSection)
{
	SectionDemand demand;
	demand.receive({ false, false, true }, 0);
	demand.update_arriving(0);
	const std::uint32_t warnMs = SectionDemand::WORKING_WITHOUT_DEMAND_WARNING_MS;

	// Four implement sections on AOG sections 0, 0, 1, 1: AOG section 2 is on but none of them follows it
	const std::vector<std::uint8_t> aogSectionOf = { 0, 0, 1, 1 };
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_working(1, "0x80", true, { true, true, true, true }, 0, aogSectionOf));
	EXPECT_EQ(SectionDemand::Warning::Raised, demand.check_working(1, "0x80", true, { true, true, true, true }, warnMs, aogSectionOf));

	// AOG section 1 on: implement sections 3 and 4 are asked for
	demand.receive({ false, true, false }, warnMs);
	EXPECT_EQ(SectionDemand::Warning::Cleared, demand.check_working(1, "0x80", true, { true, true, true, true }, warnMs + 100, aogSectionOf));
}

TEST(SectionDemand, WarnsWhenWorkingWithNoTaskRecording)
{
	SectionDemand demand;
	const std::uint32_t warnMs = SectionDemand::WORKING_WITHOUT_DEMAND_WARNING_MS;

	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(true, false, 0));
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(true, false, warnMs - 1));
	EXPECT_FALSE(demand.is_unrecorded());
	EXPECT_EQ(SectionDemand::Warning::Raised, demand.check_unrecorded(true, false, warnMs));
	EXPECT_TRUE(demand.is_unrecorded());
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(true, false, warnMs + 1000)) << "not raised twice";
	EXPECT_EQ(SectionDemand::Warning::Cleared, demand.check_unrecorded(true, true, warnMs + 2000));
	EXPECT_FALSE(demand.is_unrecorded());
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(true, true, warnMs + 3000));
}

TEST(SectionDemand, ShortStopRestartsTheUnrecordedTimer)
{
	SectionDemand demand;
	const std::uint32_t warnMs = SectionDemand::WORKING_WITHOUT_DEMAND_WARNING_MS;

	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(true, false, 0));
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(false, false, warnMs - 1000));
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(true, false, warnMs));
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(true, false, warnMs + warnMs - 1001));
	EXPECT_EQ(SectionDemand::Warning::Raised, demand.check_unrecorded(true, false, warnMs + warnMs));
}

TEST(SectionDemand, ForgettingTheUnrecordedWarningClearsItQuietly)
{
	SectionDemand demand;
	const std::uint32_t warnMs = SectionDemand::WORKING_WITHOUT_DEMAND_WARNING_MS;

	demand.check_unrecorded(true, false, 0);
	EXPECT_EQ(SectionDemand::Warning::Raised, demand.check_unrecorded(true, false, warnMs));
	demand.forget_unrecorded();
	EXPECT_FALSE(demand.is_unrecorded());
	EXPECT_EQ(SectionDemand::Warning::None, demand.check_unrecorded(true, true, warnMs + 1000));
}
