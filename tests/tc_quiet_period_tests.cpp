/**
 * @brief Unit tests for TcQuietPeriod: how long it lasts, and how often a stale client is reconnected.
 */

#include "tc_quiet_period.hpp"

#include <gtest/gtest.h>
#include <limits>

using Recovery = TcQuietPeriod::Recovery;
constexpr std::uint32_t COOLDOWN_MS = TcQuietPeriod::RECOVERY_COOLDOWN_MS;
constexpr std::uint32_t BEFORE_WRAP_MS = std::numeric_limits<std::uint32_t>::max() - 1000;

TEST(TcQuietPeriod, EndsAfterItsDuration)
{
	TcQuietPeriod quiet;
	quiet.start("test", 1000);
	EXPECT_FALSE(quiet.end_if_over(1000 + TcQuietPeriod::DURATION_MS - 1));
	EXPECT_TRUE(quiet.is_quiet());
	EXPECT_TRUE(quiet.end_if_over(1000 + TcQuietPeriod::DURATION_MS));
	EXPECT_FALSE(quiet.is_quiet());
}

TEST(TcQuietPeriod, WaitsBetweenRecoveries)
{
	TcQuietPeriod quiet;
	EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", 0));
	EXPECT_EQ(Recovery::Wait, quiet.recover(1, "client", COOLDOWN_MS - 1));
	EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", COOLDOWN_MS));
}

TEST(TcQuietPeriod, GivesUpOnceAndStartsOverAfterAReconnect)
{
	TcQuietPeriod quiet;
	EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", 0));
	EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", COOLDOWN_MS));
	EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", 2 * COOLDOWN_MS));
	EXPECT_EQ(Recovery::GiveUp, quiet.recover(1, "client", 3 * COOLDOWN_MS));
	EXPECT_EQ(Recovery::Wait, quiet.recover(1, "client", 4 * COOLDOWN_MS)) << "gives up only once";

	quiet.reconnected(1);
	EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", 5 * COOLDOWN_MS));
}

TEST(TcQuietPeriod, GivingUpHoldsTheNextRecovery)
{
	TcQuietPeriod quiet;
	for (std::uint32_t i = 0; i < TcQuietPeriod::MAX_RECOVERIES; i++)
	{
		EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", i * COOLDOWN_MS)) << "recovery " << i;
	}
	const std::uint32_t gaveUpMs = TcQuietPeriod::MAX_RECOVERIES * COOLDOWN_MS;
	EXPECT_EQ(Recovery::GiveUp, quiet.recover(1, "client", gaveUpMs));
	EXPECT_EQ(Recovery::Wait, quiet.recover(2, "other", gaveUpMs)) << "the power-cycle alert stays readable";
	EXPECT_EQ(Recovery::Start, quiet.recover(2, "other", gaveUpMs + COOLDOWN_MS));
}

TEST(TcQuietPeriod, EndsAfterTheTimestampWraps)
{
	TcQuietPeriod quiet;
	quiet.start("test", BEFORE_WRAP_MS);
	EXPECT_FALSE(quiet.end_if_over(std::numeric_limits<std::uint32_t>::max()));
	EXPECT_TRUE(quiet.end_if_over(BEFORE_WRAP_MS + TcQuietPeriod::DURATION_MS));
}

TEST(TcQuietPeriod, WaitsBetweenRecoveriesAcrossTheWrap)
{
	TcQuietPeriod quiet;
	EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", BEFORE_WRAP_MS));
	EXPECT_EQ(Recovery::Wait, quiet.recover(1, "client", std::numeric_limits<std::uint32_t>::max()));
	EXPECT_EQ(Recovery::Start, quiet.recover(1, "client", BEFORE_WRAP_MS + COOLDOWN_MS));
}
