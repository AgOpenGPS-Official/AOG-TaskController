/**
 * @brief Unit tests for DeveloperMode: the five-second soft key hold, the speed limit, and the 64-section demand.
 */

#include "developer_mode.hpp"

#include <gtest/gtest.h>

class DeveloperModeTest : public testing::Test
{
protected:
	using KeyActivation = DeveloperMode::KeyActivation;

	void hold(std::uint32_t fromMs, std::uint32_t toMs)
	{
		for (std::uint32_t ms = fromMs; ms <= toMs; ms += 200)
		{
			EXPECT_FALSE(mode.settings_key(KeyActivation::StillHeld, ms)) << "StillHeld at " << ms;
		}
	}

	DeveloperMode mode;
};

TEST_F(DeveloperModeTest, HoldTogglesOnceAtFiveSeconds)
{
	EXPECT_FALSE(mode.settings_key(KeyActivation::Pressed, 1000));
	hold(1200, 5800);
	EXPECT_TRUE(mode.settings_key(KeyActivation::StillHeld, 6000));
	EXPECT_FALSE(mode.settings_key(KeyActivation::StillHeld, 6200));
	EXPECT_FALSE(mode.settings_key(KeyActivation::Released, 6300));
}

TEST_F(DeveloperModeTest, AbortAndGapResetTheHold)
{
	mode.settings_key(KeyActivation::Pressed, 0);
	hold(200, 4800);
	mode.settings_key(KeyActivation::Aborted, 4900);
	EXPECT_FALSE(mode.settings_key(KeyActivation::StillHeld, 5000));

	mode.settings_key(KeyActivation::Pressed, 10000);
	mode.settings_key(KeyActivation::StillHeld, 10200);
	EXPECT_FALSE(mode.settings_key(KeyActivation::StillHeld, 10500)) << "a gap of exactly 300 ms does not reset";
	hold(10700, 14900);
	EXPECT_TRUE(mode.settings_key(KeyActivation::StillHeld, 15000));

	mode.settings_key(KeyActivation::Pressed, 20000);
	mode.settings_key(KeyActivation::StillHeld, 20200);
	EXPECT_FALSE(mode.settings_key(KeyActivation::StillHeld, 20501)) << "a gap of 301 ms drops the press";
	hold(20700, 25100);
	EXPECT_FALSE(mode.settings_key(KeyActivation::Released, 25200));
}

TEST_F(DeveloperModeTest, ReleaseTimesTheHoldWhenTheVtDoesNotRepeat)
{
	mode.settings_key(KeyActivation::Pressed, 0);
	EXPECT_FALSE(mode.settings_key(KeyActivation::Released, 4999));

	mode.settings_key(KeyActivation::Pressed, 10000);
	EXPECT_TRUE(mode.settings_key(KeyActivation::Released, 15000));

	mode.settings_key(KeyActivation::Pressed, 20000);
	hold(20200, 24800);
	EXPECT_FALSE(mode.settings_key(KeyActivation::Released, 25200)) << "still-helds were seen";
}

TEST_F(DeveloperModeTest, ResetKeyAndWrap)
{
	mode.settings_key(KeyActivation::Pressed, 0);
	mode.reset_key();
	hold(200, 6000);

	const std::uint32_t nearWrapMs = 0xFFFFF000;
	mode.settings_key(KeyActivation::Pressed, nearWrapMs);
	EXPECT_TRUE(mode.settings_key(KeyActivation::Released, nearWrapMs + DeveloperMode::HOLD_MS));
}

TEST_F(DeveloperModeTest, EnterTapLeave)
{
	EXPECT_FALSE(mode.is_on());
	EXPECT_TRUE(mode.enter(true, 278));
	EXPECT_TRUE(mode.is_on());
	EXPECT_EQ(std::vector<bool>(DeveloperMode::SECTIONS, false), mode.demand());

	mode.toggle_section(2);
	EXPECT_TRUE(mode.demand()[2]);
	mode.toggle_section(2);
	EXPECT_FALSE(mode.demand()[2]);

	mode.toggle_section(64);
	EXPECT_EQ(std::vector<bool>(DeveloperMode::SECTIONS, false), mode.demand());

	mode.toggle_section(5);
	mode.leave();
	EXPECT_FALSE(mode.is_on());
	EXPECT_EQ(std::vector<bool>(DeveloperMode::SECTIONS, false), mode.demand());
}

TEST_F(DeveloperModeTest, SpeedRules)
{
	EXPECT_FALSE(mode.enter(true, 279));
	EXPECT_FALSE(mode.is_on());
	EXPECT_FALSE(mode.enter(true, -279));
	EXPECT_FALSE(mode.is_on());

	EXPECT_TRUE(mode.enter(false, 5000)) << "a lost AOG's stale speed does not block";
	EXPECT_FALSE(mode.should_leave(278));
	EXPECT_TRUE(mode.should_leave(279));
	EXPECT_TRUE(mode.should_leave(-279));

	mode.leave();
	EXPECT_FALSE(mode.should_leave(1000));
}
