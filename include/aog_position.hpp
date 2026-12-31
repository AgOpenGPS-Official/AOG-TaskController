/**
 * @file aog_position.hpp
 * @brief AOG's corrected position (PGN 0x64), the one GPS_Out uses too.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <span>

/// @brief The antenna position after AOG's roll and sideways antenna offset correction. Not the pivot axle or the implement.
struct AogPosition
{
	double latitude = 0.0; ///< Degrees, north positive
	double longitude = 0.0; ///< Degrees, east positive
	std::optional<double> headingDegrees; ///< AOG's GPS heading, 0 up to 360, true north. With VTG as the heading source it is the course, so it turns round in reverse. Older AOG versions don't send it
};

/// @brief Reads the payload of AOG's PGN 0x64: longitude, latitude and (since the 24-byte version) heading, as doubles
/// @returns Nothing when the payload is too short or is not a position
std::optional<AogPosition> parse_aog_position(std::span<const std::uint8_t> data);
