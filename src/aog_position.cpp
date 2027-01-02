#include "aog_position.hpp"

#include <bit>
#include <cmath>

namespace
{
	template<typename Raw>
	Raw read_little_endian(std::span<const std::uint8_t> data, std::size_t offset)
	{
		Raw raw = 0;
		for (std::size_t i = 0; i < sizeof(raw); i++)
		{
			raw |= static_cast<Raw>(data[offset + i]) << (8 * i);
		}
		return raw;
	}

	double read_double(std::span<const std::uint8_t> data, std::size_t offset)
	{
		return std::bit_cast<double>(read_little_endian<std::uint64_t>(data, offset));
	}

	double read_float(std::span<const std::uint8_t> data, std::size_t offset)
	{
		return std::bit_cast<float>(read_little_endian<std::uint32_t>(data, offset));
	}

	/// Longitude and latitude, which both messages start with
	std::optional<AogPosition> read_position(std::span<const std::uint8_t> data)
	{
		AogPosition position;
		position.longitude = read_double(data, 0);
		position.latitude = read_double(data, 8);
		// Written so that NaN fails too. Exactly 0, 0 is a position that was never set
		if (!(std::abs(position.latitude) <= 90.0) || !(std::abs(position.longitude) <= 180.0) ||
		    (0.0 == position.latitude && 0.0 == position.longitude))
		{
			return std::nullopt;
		}
		return position;
	}

	std::optional<double> valid_heading(double heading)
	{
		if (heading >= 0.0 && heading <= 360.0)
		{
			return std::fmod(heading, 360.0);
		}
		return std::nullopt;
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

	auto position = read_position(data);
	if (position && data.size() >= POSITION_AND_HEADING_SIZE)
	{
		position->headingDegrees = valid_heading(read_double(data, 16));
	}
	return position;
}

std::optional<AogPosition> parse_receiver_position(std::span<const std::uint8_t> data)
{
	constexpr std::size_t DUAL_HEADING_OFFSET = 16;
	constexpr std::size_t COURSE_OFFSET = 20;
	constexpr std::size_t FIX_QUALITY_OFFSET = 38;
	if (data.size() <= FIX_QUALITY_OFFSET || 0 == data[FIX_QUALITY_OFFSET])
	{
		return std::nullopt;
	}

	auto position = read_position(data);
	if (position)
	{
		// A heading the receiver doesn't give is the largest float
		position->headingDegrees = valid_heading(read_float(data, DUAL_HEADING_OFFSET));
		if (!position->headingDegrees)
		{
			position->headingDegrees = valid_heading(read_float(data, COURSE_OFFSET));
			position->headingIsCourse = position->headingDegrees.has_value();
		}
	}
	return position;
}
