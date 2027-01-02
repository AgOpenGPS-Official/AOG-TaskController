#include "nmea2000_position.hpp"

#include <cmath>
#include <limits>
#include <numbers>

std::uint16_t course_over_ground(double headingDegrees, bool reverse)
{
	const double course = std::fmod(headingDegrees + (reverse ? 180.0 : 0.0), 360.0);
	return static_cast<std::uint16_t>(course * std::numbers::pi / 180.0 * 10000.0);
}

void fill_position(isobus::NMEA2000Messages::PositionRapidUpdate &message, const AogPosition &position)
{
	message.set_latitude(static_cast<std::int32_t>(std::llround(position.latitude * 1e7)));
	message.set_longitude(static_cast<std::int32_t>(std::llround(position.longitude * 1e7)));
}

void fill_position(isobus::NMEA2000Messages::GNSSPositionData &message, const AogPosition &position, std::uint8_t fixQuality, std::chrono::system_clock::time_point now)
{
	using Message = isobus::NMEA2000Messages::GNSSPositionData;
	const auto day = std::chrono::floor<std::chrono::days>(now);
	const auto sinceMidnight = std::chrono::duration_cast<std::chrono::milliseconds>(now - day);

	message.set_latitude(std::llround(position.latitude * 1e16));
	message.set_longitude(std::llround(position.longitude * 1e16));
	message.set_position_date(static_cast<std::uint16_t>(day.time_since_epoch().count()));
	message.set_position_time(static_cast<std::uint32_t>(sinceMidnight.count() * 10)); // 0.0001 s
	message.set_gnss_method(static_cast<Message::GNSSMethod>(fixQuality));
	message.set_type_of_system(Message::TypeOfSystem::Null);
	message.set_integrity(Message::Integrity::NoIntegrityChecking);
	message.set_altitude(std::numeric_limits<std::int64_t>::max());
	message.set_geoidal_separation(std::numeric_limits<std::int32_t>::max());
	message.set_number_of_space_vehicles(0xFF);
	message.set_horizontal_dilution_of_precision(std::numeric_limits<std::int16_t>::max());
	message.set_positional_dilution_of_precision(std::numeric_limits<std::int16_t>::max());
}
