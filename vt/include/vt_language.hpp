/**
 * @brief The language, country and formats of the ISOBUS Language Command (PGN 0xFE0F)
 */
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace isobus
{
	class LanguageCommandInterface;
}

struct LanguageSetup
{
	std::string language;
	std::string country; ///< Empty: not specified
	std::array<std::uint8_t, 4> formats{}; ///< Bytes 3 to 6 of the Language Command

	bool operator==(const LanguageSetup &) const = default;

	/// @param message The 8 data bytes, byte 1 lowest
	/// @param current Its language is kept when the message has none
	/// @return Nothing for a message without a setup, all 00 or all FF
	static std::optional<LanguageSetup> from_message(std::uint64_t message, const LanguageSetup &current);

	void apply_to(isobus::LanguageCommandInterface &languageInterface) const;
};
