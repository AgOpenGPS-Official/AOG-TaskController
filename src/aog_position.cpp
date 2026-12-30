#include "aog_position.hpp"

#include <bit>
#include <cmath>

namespace
{
	double read_double(std::span<const std::uint8_t> data, std::size_t offset)
	{
		std::uint64_t raw = 0;
		for (std::size_t i = 0; i < sizeof(raw); i++)
		{
			raw |= static_cast<std::uint64_t>(data[offset + i]) << (8 * i);
		}
		return std::bit_cast<double>(raw);
	}
}

std::optional<AogPosition> parse_aog_position(std::span<const std::uint8_t> data)
{
	constexpr std::size_t POSITION_SIZE = 16;
	constexpr std::size_t POSITION_AND_HEADING_SIZE = 24;
	if (data.size() < POSITION_SIZE)
	{
		return std::nullopt;
	}

	AogPosition position;
	position.longitude = read_double(data, 0);
	position.latitude = read_double(data, 8);
	// Written so that NaN fails too. Exactly 0, 0 is a position that was never set
	if (!(std::abs(position.latitude) <= 90.0) || !(std::abs(position.longitude) <= 180.0) ||
	    (0.0 == position.latitude && 0.0 == position.longitude))
	{
		return std::nullopt;
	}

	if (data.size() >= POSITION_AND_HEADING_SIZE)
	{
		const double heading = read_double(data, 16);
		if (heading >= 0.0 && heading <= 360.0)
		{
			position.headingDegrees = std::fmod(heading, 360.0);
		}
	}
	return position;
}
