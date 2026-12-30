/**
 * @file nmea2000_position.hpp
 * @brief The NMEA 2000 position messages made from AOG's corrected position.
 */
#pragma once

#include "aog_position.hpp"

#include "isobus/isobus/nmea2000_message_definitions.hpp"

#include <chrono>
#include <cstdint>

/// @brief The course over ground in 0.0001 rad, as NMEA 2000 sends it: the heading, or the opposite in reverse
std::uint16_t course_over_ground(double headingDegrees, bool reverse);

/// @brief Fills PGN 129025
void fill_position(isobus::NMEA2000Messages::PositionRapidUpdate &message, const AogPosition &position);

/// @brief Fills PGN 129029. What AOG doesn't tell (altitude, satellites, DOP) is sent as not available
/// @param fixQuality NMEA 2000 GNSS Method, 0-8
/// @param now The PC's clock, because PGN 0x64 has no time
void fill_position(isobus::NMEA2000Messages::GNSSPositionData &message, const AogPosition &position, std::uint8_t fixQuality, std::chrono::system_clock::time_point now);
