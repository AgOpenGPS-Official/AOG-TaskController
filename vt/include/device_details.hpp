/**
 * @brief The texts of the Device details page on the VT
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

inline constexpr std::size_t DETAIL_LINES_PER_PAGE = 21;

struct DetailLine
{
	std::string label; ///< Empty on the further lines of a long text
	std::string text;
};

/// @brief The decoded NAME of a device (ISO 11783-5)
struct DeviceName
{
	std::uint8_t address = 0;
	std::uint64_t fullName = 0;
	std::uint16_t manufacturer = 0;
	std::uint32_t identity = 0;
	std::uint8_t functionCode = 0;
	std::uint8_t functionInstance = 0;
	std::uint8_t ecuInstance = 0;
	std::uint8_t deviceClass = 0;
	std::uint8_t deviceClassInstance = 0;
	std::uint8_t industryGroup = 0;
	bool canChangeAddress = false;
};

/// @brief What the address claim says, one line per part
std::vector<DetailLine> name_details(const DeviceName &name);

/// @brief Shortens the row names of the Devices page that are too long for the title
std::string details_title(const std::string &name);

/// @brief The track control levels of an implement
/// @param supported Bitmask from DDI 505: bit 0 is level 1
/// @param written The level we wrote to DDI 506, 0: no common level, nullopt: not written
/// @param confirmed Whether the implement confirmed that level
/// @returns Empty when the implement reports no levels
std::string track_level_text(int supported, std::optional<std::int32_t> written, bool confirmed);

/// @brief Splits texts that are wider than a line, at a space where there is one
/// @param width The most characters on a line, at least 1
std::vector<DetailLine> wrap_details(const std::vector<DetailLine> &details, std::size_t width);

/// @returns at least 1
std::size_t detail_page_count(std::size_t lines);
