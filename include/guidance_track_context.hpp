/**
 * @file guidance_track_context.hpp
 * @brief Abstraction layer between AOG input and ISOBUS TRACK (Generation 1) protocol.
 *
 * This header defines the GuidanceTrackContext struct and the GuidanceTrackProvider
 * that consumes AOG PGN 0xF4 guidance-track data.
 *
 * The ISOBUS TRACK sender consumes a GuidanceTrackContext without caring how it
 * was produced. The GuidanceTrackContext maps directly to ISOBUS DDIs 508–511.
 */

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

/**
 * @brief Immutable snapshot of guidance-track state consumed by the ISOBUS TRACK sender.
 *
 * Corresponds to ISOBUS DDIs:
 *   - guidanceReferenceLineId -> DDI 508 (Unique Guidance Reference Line ID)
 *   - actualTrackNumber       -> DDI 509 (Actual Guidance Track Number)
 *   - trackNumberRight        -> DDI 510 (Guidance Track Number to the Right)
 *   - trackNumberLeft         -> DDI 511 (Guidance Track Number to the Left)
 *   - swathWidthMm            -> DDI 512 (Guidance Line Swath Width)
 */
struct GuidanceTrackContext
{
	std::uint32_t guidanceReferenceLineId = 1; ///< DDI 508
	std::int32_t actualTrackNumber = 0; ///< DDI 509 — signed; track 0 is valid
	std::int32_t trackNumberRight = -1; ///< DDI 510
	std::int32_t trackNumberLeft = 1; ///< DDI 511
	std::uint32_t swathWidthMm = 0; ///< DDI 512, distance between adjacent tracks; 0 = not reported by AOG
	bool valid = false; ///< Context has been initialized with at least one update
};

/**
 * @brief Real guidance-track provider that consumes AOG PGN 0xF4 (244) data.
 *
 * PGN 0xF4 payload layout (12 data bytes):
 *   Byte 0: Sequence counter (0–255, wrapping)
 *   Byte 1: Flags (bit 0 = valid, bit 1 = heading same way, bit 2 = curve mode)
 *   Bytes 2-3: Guidance Reference ID (uint16 LE)
 *   Bytes 4-5: Current Track Number (int16 LE, signed)
 *   Bytes 6-7: Track Number Left (int16 LE, signed)
 *   Bytes 8-9: Track Number Right (int16 LE, signed)
 *   Bytes 10-11: Swath Width in mm (uint16 LE)
 *
 * Track numbers (current/left/right) are each shifted by +1 from the raw wire value
 * (see AOG_TRACK_NUMBER_OFFSET in parse()): ISO TRACK numbers the reference line's
 * pass as track 0, AOG numbers it -1 when the line is saved with the default (right)
 * reference side.
 *
 * Sequence tracking:
 *   - Rejects any packet whose sequence number is not strictly ahead of the last
 *     accepted one (signed delta over the 0-255 wrap), catching both frozen/duplicate
 *     data and reordered/stale UDP packets arriving out of order.
 *   - Call reset() after a disconnect to treat the next packet as a fresh start.
 *
 * Returns nothing for a packet that is too short or not fresh, so the caller keeps the context it has
 * until AOG's next packet (it resends PGN 0xF4 at least once per second). Returns a context with
 * valid=false for an accepted "guidance off".
 *
 * A packet is logged only when its content differs from the last one logged, because AOG resends an
 * unchanged track every second.
 */
class GuidanceTrackProvider
{
public:
	/// Payload size. Only early TC test builds of AOG sent 10 bytes, without the swath width.
	static constexpr std::size_t PAYLOAD_SIZE = 12;

	/**
	 * @brief Parse AOG PGN 0xF4 payload and produce a GuidanceTrackContext.
	 *
	 * @param data Payload bytes (after UDP header stripping)
	 * @return Nothing if the packet is rejected (too short, duplicate, out of order). Otherwise the new
	 * context: valid=true when the flags report an active track with a non-zero reference ID.
	 */
	std::optional<GuidanceTrackContext> parse(std::span<const std::uint8_t> data);

	/// @brief Reset sequence tracking (e.g., after AOG disconnect timeout).
	/// The next parse() call is treated as a fresh start — no delta comparison.
	void reset();

private:
	std::optional<std::uint8_t> lastSequence_; ///< Unset until the first packet is accepted
	std::string lastLogged_; ///< Content of the last logged packet, without the sequence number
};

/// AOG's value for "no distance to the guidance line", in mm (CGuidance / CABCurve)
constexpr std::int32_t AOG_NO_LINE_DEVIATION_MM = 32000;

/**
 * @brief Converts the guidance line deviation AOG sends (process data DDI 513 over UDP, in units of
 * 0.01 mm: AOG sends its deviation in mm times 100) to the mm DDI 513 is defined in.
 * @return Nothing when AOG reports that it has no distance to the line.
 */
std::optional<std::int32_t> aog_line_deviation_to_mm(std::int32_t aogValue);

/**
 * @brief Builds the NMEA 2000 Cross Track Error message (PGN 129283).
 * @param lineDeviationMm Without one, the message says "navigation terminated" and the error is "not available",
 *        so an implement does not steer on it.
 */
std::array<std::uint8_t, 8> nmea2000_xte_message(std::uint8_t sequenceId, std::optional<std::int32_t> lineDeviationMm);
