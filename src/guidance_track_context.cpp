/**
 * @file guidance_track_context.cpp
 * @brief Implementation of GuidanceTrackProvider, see guidance_track_context.hpp.
 */

#include "guidance_track_context.hpp"
#include "logging_utils.hpp"

#include <iostream>
#include <sstream>

namespace
{
	/// @brief Decode a little-endian uint16 from a 2-byte span starting at offset.
	std::uint16_t decode_le_u16(std::span<const std::uint8_t> data, std::size_t offset)
	{
		return static_cast<std::uint16_t>(data[offset]) |
		  (static_cast<std::uint16_t>(data[offset + 1]) << 8);
	}

	/// @brief Decode a little-endian, signed int16 from a 2-byte span starting at offset.
	std::int16_t decode_le_i16(std::span<const std::uint8_t> data, std::size_t offset)
	{
		return static_cast<std::int16_t>(decode_le_u16(data, offset));
	}
} // namespace

std::optional<GuidanceTrackContext> GuidanceTrackProvider::parse(std::span<const std::uint8_t> data)
{
	GuidanceTrackContext ctx;

	if (data.size() < PAYLOAD_SIZE)
	{
		log("TRACK") << "[real] PGN 0xF4 too short (len="
		             << data.size() << ")" << std::endl;
		return std::nullopt;
	}

	// Parse fields
	std::uint8_t sequence = data[0];
	std::uint8_t flags = data[1];
	bool isValid = (flags & 0x01) != 0;
	bool headingSameWay = (flags & 0x02) != 0;
	bool curveMode = (flags & 0x04) != 0;

	std::uint16_t refId = decode_le_u16(data, 2);

	// ISO TRACK (AEF Guideline 053) numbers the reference line's own pass as track 0,
	// with tracks to the right positive. AOG sends howManyPathsAway, which is one lower:
	// - When a line is saved, AOG shifts it half a working width toward the chosen
	//   reference side (FormBuildTracks, isRefRightSide, default right).
	// - howManyPathsAway puts pass n's centre at (n + 0.5) * width from the saved line
	//   (CABLine/CABCurve subtract 0.5 * widthMinusOverlap before rounding).
	// So with the default right side, the pass driven to record the line is AOG pass
	// -1, and AOG = ISO - 1 on both sides of the line. Field tests (18 m/6 m and
	// 12 m/6 m) agree. A line saved with the left reference side makes the driven pass
	// AOG pass 0, and this offset is then one track off; the TC can't tell, because
	// AOG doesn't store the side with the track. The clean fix is for AOG to send the
	// ISO track number in PGN 0xF4.
	static constexpr std::int16_t AOG_TRACK_NUMBER_OFFSET = 1;
	std::int16_t currentTrack = static_cast<std::int16_t>(decode_le_i16(data, 4) + AOG_TRACK_NUMBER_OFFSET);
	std::int16_t trackLeft = static_cast<std::int16_t>(decode_le_i16(data, 6) + AOG_TRACK_NUMBER_OFFSET);
	std::int16_t trackRight = static_cast<std::int16_t>(decode_le_i16(data, 8) + AOG_TRACK_NUMBER_OFFSET);

	// Sequence freshness check: signed delta over the 0-255 wrap must be strictly
	// positive (forward progress). Rejects both frozen/duplicate packets (delta == 0)
	// and reordered/stale packets that arrived out of order (delta < 0).
	const char *outcome;
	bool rejected = false;

	if (lastSequence_.has_value() && static_cast<std::int8_t>(sequence - *lastSequence_) <= 0)
	{
		outcome = "REJECTED (stale/duplicate/out-of-order sequence), keeping the current track";
		rejected = true;
	}
	else
	{
		lastSequence_ = sequence;

		if (!isValid || refId == 0)
		{
			outcome = "guidance OFF (no active track)";
		}
		else
		{
			ctx.guidanceReferenceLineId = refId;
			ctx.actualTrackNumber = currentTrack;
			ctx.trackNumberLeft = trackLeft;
			ctx.trackNumberRight = trackRight;
			ctx.swathWidthMm = decode_le_u16(data, 10);
			ctx.valid = true;
			outcome = "ACCEPTED";
		}
	}

	std::ostringstream content;
	content << "flags=0x" << std::hex << static_cast<int>(flags) << std::dec
	        << " (valid=" << isValid << " sameHeading=" << headingSameWay << " curve=" << curveMode << ")"
	        << " ref=" << refId
	        << " left=" << trackLeft << " actual=" << currentTrack << " right=" << trackRight
	        << " swath=" << decode_le_u16(data, 10) << "mm"
	        << " -> " << outcome;
	if (content.str() != lastLogged_)
	{
		lastLogged_ = content.str();
		log("TRACK") << "[real] seq=" << static_cast<int>(sequence) << ' ' << lastLogged_ << std::endl;
	}

	if (rejected)
	{
		return std::nullopt;
	}
	return ctx;
}

void GuidanceTrackProvider::reset()
{
	lastSequence_.reset();
	lastLogged_.clear();
}

std::optional<std::int32_t> aog_line_deviation_to_mm(std::int32_t aogValue)
{
	const std::int32_t mm = aogValue / 100;
	if (AOG_NO_LINE_DEVIATION_MM == mm)
	{
		return std::nullopt;
	}
	return mm;
}

std::array<std::uint8_t, 8> nmea2000_xte_message(std::uint8_t sequenceId, std::optional<std::int32_t> lineDeviationMm)
{
	constexpr std::uint8_t MODE_DIFFERENTIAL = 0x01; // Bits 0-3
	constexpr std::uint8_t RESERVED_BITS = 0x30; // Bits 4-5
	constexpr std::uint8_t NAVIGATION_TERMINATED = 0x40; // Bits 6-7: 0 = no, 1 = yes
	constexpr std::uint32_t NOT_AVAILABLE = 0x7FFFFFFF;

	const std::uint32_t xte = lineDeviationMm ? static_cast<std::uint32_t>(*lineDeviationMm / 10) : NOT_AVAILABLE; // 0.01 m
	return { sequenceId,
		       static_cast<std::uint8_t>(MODE_DIFFERENTIAL | RESERVED_BITS | (lineDeviationMm ? 0 : NAVIGATION_TERMINATED)),
		       static_cast<std::uint8_t>(xte & 0xFF),
		       static_cast<std::uint8_t>((xte >> 8) & 0xFF),
		       static_cast<std::uint8_t>((xte >> 16) & 0xFF),
		       static_cast<std::uint8_t>((xte >> 24) & 0xFF),
		       0xFF,
		       0xFF };
}
