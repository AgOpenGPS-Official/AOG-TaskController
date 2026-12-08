/**
 * @file distance_counter.hpp
 * @brief Turns AOG's resettable trip meter into the machine distance of ISO 11783-7.
 */
#pragma once

#include <cstdint>

/// AOG sends its user trip meter as DDI 597 (mm). It drops to 0 past 9999 m, on user reset and when a field opens with
/// saved sections, but the ground-, wheel- and machine-selected distance may only wrap at its limit.
struct DistanceCounter
{
	static constexpr std::uint64_t WRAP_MM = 0xFB000000; ///< 0xFAFFFFFF mm (4 211 081.215 m) is the largest valid value
	/// Bounds a late pre-reset datagram to 100 m of false travel, but drops a real gap longer than that
	static constexpr std::uint32_t MAX_STEP_MM = 100'000;

	std::uint32_t totalMm = 0;
	/// Above any reading, so the first one only sets the baseline and the total counts from when AOG-TC started
	std::uint32_t lastAogTripMm = UINT32_MAX;

	/// @returns the distance to send, in mm
	std::uint32_t update(std::int32_t aogTripMm)
	{
		// Not a distance AOG can send. Re-basing on it would count the whole trip again on the next reading.
		if (aogTripMm < 0)
		{
			return totalMm;
		}
		const auto tripMm = static_cast<std::uint32_t>(aogTripMm);
		// A backward step is a reset. A step over the cap is a datagram from before a reset arriving late, or a gap too
		// long to trust. Re-base on either without counting it. A reordered datagram is still counted twice, by its gap.
		if (tripMm > lastAogTripMm && tripMm - lastAogTripMm <= MAX_STEP_MM)
		{
			totalMm = static_cast<std::uint32_t>((std::uint64_t{ totalMm } + (tripMm - lastAogTripMm)) % WRAP_MM);
		}
		lastAogTripMm = tripMm;
		return totalMm;
	}
};
