/**
 * @file aog_position.hpp
 * @brief The position from AgOpenGPS or AgOpenWeb: the corrected one (PGN 0x64), or the receiver's own (PGN 0xD6).
 */
#pragma once

#include <cstdint>
#include <optional>
#include <span>

/// @brief The antenna position. Not the pivot axle or the implement.
struct AogPosition
{
	double latitude = 0.0; ///< Degrees, north positive
	double longitude = 0.0; ///< Degrees, east positive
	std::optional<double> headingDegrees; ///< AOG's GPS heading, 0 up to 360, true north. With VTG as the heading source it is the course, so it turns round in reverse. Older AOG versions don't send it
	bool headingIsCourse = false; ///< The heading is the receiver's course over ground, which is already turned round in reverse
};

/// @brief Reads the payload of AOG's PGN 0x64: longitude, latitude and (since the 24-byte version) heading, as doubles
/// @returns Nothing when the payload is too short or is not a position
std::optional<AogPosition> parse_aog_position(std::span<const std::uint8_t> data);

/// @brief Reads the payload of PGN 0xD6: the receiver's position, without roll or antenna offset correction
/// @returns Nothing when the payload is too short, is not a position or the receiver has no fix
std::optional<AogPosition> parse_receiver_position(std::span<const std::uint8_t> data);
