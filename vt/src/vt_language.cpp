#include "vt_language.hpp"

#include "isobus/isobus/isobus_language_command_interface.hpp"

#include <limits>

namespace
{
	// Not isalpha: it depends on the locale, and is undefined for a negative char
	bool is_ascii_letter(std::uint8_t character)
	{
		return ((character >= 'A') && (character <= 'Z')) || ((character >= 'a') && (character <= 'z'));
	}
}

std::optional<LanguageSetup> LanguageSetup::from_message(std::uint64_t message, const LanguageSetup &current)
{
	if ((0 == message) || (std::numeric_limits<std::uint64_t>::max() == message))
	{
		return std::nullopt;
	}

	const auto byte = [message](std::uint8_t index) { return static_cast<std::uint8_t>(message >> (8 * index)); };
	const auto code = [&byte](std::uint8_t index, const std::string &otherwise) {
		if (is_ascii_letter(byte(index)) && is_ascii_letter(byte(index + 1)))
		{
			return std::string{ static_cast<char>(byte(index)), static_cast<char>(byte(index + 1)) };
		}
		return otherwise;
	};

	LanguageSetup setup;
	setup.language = code(0, current.language);
	setup.country = code(6, "");
	// The low bits of byte 3 are reserved
	setup.formats = { static_cast<std::uint8_t>(byte(2) & 0xF0), byte(3), byte(4), byte(5) };
	return setup;
}

void LanguageSetup::apply_to(isobus::LanguageCommandInterface &languageInterface) const
{
	using Interface = isobus::LanguageCommandInterface;
	const auto two_bits = [this](std::uint8_t index, std::uint8_t shift) {
		return static_cast<std::uint8_t>((formats[index] >> shift) & 0x03);
	};

	languageInterface.set_country_code(country);
	languageInterface.set_commanded_time_format(static_cast<Interface::TimeFormats>(two_bits(0, 4)));
	languageInterface.set_commanded_decimal_symbol(static_cast<Interface::DecimalSymbols>(two_bits(0, 6)));
	languageInterface.set_commanded_date_format(static_cast<Interface::DateFormats>(formats[1]));
	languageInterface.set_commanded_mass_units(static_cast<Interface::MassUnits>(two_bits(2, 0)));
	languageInterface.set_commanded_volume_units(static_cast<Interface::VolumeUnits>(two_bits(2, 2)));
	languageInterface.set_commanded_area_units(static_cast<Interface::AreaUnits>(two_bits(2, 4)));
	languageInterface.set_commanded_distance_units(static_cast<Interface::DistanceUnits>(two_bits(2, 6)));
	languageInterface.set_commanded_generic_units(static_cast<Interface::UnitSystem>(two_bits(3, 0)));
	languageInterface.set_commanded_force_units(static_cast<Interface::ForceUnits>(two_bits(3, 2)));
	languageInterface.set_commanded_pressure_units(static_cast<Interface::PressureUnits>(two_bits(3, 4)));
	languageInterface.set_commanded_temperature_units(static_cast<Interface::TemperatureUnits>(two_bits(3, 6)));
	languageInterface.set_language_code(language);
}
