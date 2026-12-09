/**
 * @brief Unit tests for DistanceCounter, which turns AOG's resettable trip meter into a monotonic machine distance.
 *
 * Returns 0 when every assertion passes, 1 otherwise.
 */

#include "distance_counter.hpp"

#include <cstdio>

static int failures = 0;

static void check(bool condition, const char *label)
{
	if (!condition)
	{
		std::fprintf(stderr, "  FAIL: %s\n", label);
		++failures;
	}
}

static void test_first_reading()
{
	std::printf("test_first_reading\n");

	DistanceCounter counter;
	check(0 == counter.update(5'000'000), "a first reading past the cap only sets the baseline");

	DistanceCounter fresh;
	check(0 == fresh.update(50'000), "a first reading within the cap only sets the baseline");
}

static void test_forward_steps_and_repeats()
{
	std::printf("test_forward_steps_and_repeats\n");

	DistanceCounter counter;
	counter.update(5'000'000);
	check(100 == counter.update(5'000'100), "a forward step is added");
	check(100 == counter.update(5'000'100), "a repeated reading adds nothing");
}

static void test_aog_reset()
{
	std::printf("test_aog_reset\n");

	DistanceCounter counter;
	counter.update(0);
	counter.update(20'000);
	check(20'000 == counter.update(0), "a reset to 0 keeps the total");
	check(20'250 == counter.update(250), "counting continues from the reset");
}

static void test_9999_m_wrap()
{
	std::printf("test_9999_m_wrap\n");

	DistanceCounter counter;
	counter.update(9'998'200);
	counter.update(9'999'000);
	check(800 == counter.update(120), "the AOG wrap past 9999 m keeps the total");
	check(1'800 == counter.update(1'120), "counting continues after the AOG wrap");
}

static void test_reordered_datagram()
{
	std::printf("test_reordered_datagram\n");

	DistanceCounter counter;
	counter.update(5'000'000);
	counter.update(5'000'100);
	check(100 == counter.update(5'000'050), "an older reading keeps the total");
	check(250 == counter.update(5'000'200), "the next reading is counted from the older one");
}

static void test_late_pre_reset_datagram()
{
	std::printf("test_late_pre_reset_datagram\n");

	DistanceCounter counter;
	counter.update(9'000'000);
	counter.update(9'000'100);
	counter.update(0);
	check(100 == counter.update(9'000'100), "a late datagram from before the reset is not counted");
	counter.update(200);
	check(200 == counter.update(300), "counting continues after it");
}

static void test_step_cap()
{
	std::printf("test_step_cap\n");

	DistanceCounter counter;
	counter.update(0);
	check(100'000 == counter.update(100'000), "a step of exactly 100 m is counted");
	check(100'000 == counter.update(200'001), "a longer step is not counted");
}

static void test_invalid_reading()
{
	std::printf("test_invalid_reading\n");

	DistanceCounter counter;
	counter.update(9'000'000);
	counter.update(9'000'100);
	check(100 == counter.update(-1), "a negative reading keeps the total");
	check(200 == counter.update(9'000'200), "the next reading is counted from the last valid one");
}

static void test_wrap_at_iso_limit()
{
	std::printf("test_wrap_at_iso_limit\n");

	DistanceCounter counter;
	counter.totalMm = 0xFAFFFF00;
	counter.lastAogTripMm = 0;
	check(0x100 == counter.update(0x200), "the total wraps past 0xFAFFFFFF");
}

int main()
{
	test_first_reading();
	test_forward_steps_and_repeats();
	test_aog_reset();
	test_9999_m_wrap();
	test_reordered_datagram();
	test_late_pre_reset_datagram();
	test_step_cap();
	test_invalid_reading();
	test_wrap_at_iso_limit();

	if (0 != failures)
	{
		std::fprintf(stderr, "%d assertion(s) failed\n", failures);
		return 1;
	}
	std::printf("All tests passed\n");
	return 0;
}
