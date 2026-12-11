/**
 * @brief Unit tests for send_if_changed, which keeps VtCommandCache from resending what the stack already queued.
 */

#include "vt_command_cache.hpp"

#include <gtest/gtest.h>
#include <map>

TEST(SendIfChanged, SendsOnlyWhenTheValueChanges)
{
	std::map<std::uint16_t, std::uint32_t> cache;
	int sends = 0;
	const auto accept = [&] {
		++sends;
		return true;
	};

	EXPECT_TRUE(send_if_changed(cache, std::uint16_t{ 1 }, std::uint32_t{ 5 }, accept));
	EXPECT_TRUE(send_if_changed(cache, std::uint16_t{ 1 }, std::uint32_t{ 5 }, accept));
	EXPECT_EQ(1, sends) << "a repeat is not sent";
	EXPECT_TRUE(send_if_changed(cache, std::uint16_t{ 1 }, std::uint32_t{ 6 }, accept));
	EXPECT_EQ(2, sends);
	EXPECT_TRUE(send_if_changed(cache, std::uint16_t{ 2 }, std::uint32_t{ 6 }, accept));
	EXPECT_EQ(3, sends) << "each object keeps its own value";
}

TEST(SendIfChanged, UnqueuedSendIsTriedAgain)
{
	std::map<std::uint16_t, std::uint32_t> cache;
	int sends = 0;
	bool accepted = false;
	const auto send = [&] {
		++sends;
		return accepted;
	};

	EXPECT_FALSE(send_if_changed(cache, std::uint16_t{ 1 }, std::uint32_t{ 5 }, send));
	accepted = true;
	EXPECT_TRUE(send_if_changed(cache, std::uint16_t{ 1 }, std::uint32_t{ 5 }, send));
	EXPECT_EQ(2, sends);
}
