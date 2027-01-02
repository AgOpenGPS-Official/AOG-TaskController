/**
 * @brief Picks the TC number for the automatic setting
 */
#pragma once

#include "isobus/isobus/can_NAME.hpp"

#include <cstdint>
#include <optional>

/// Function instances that TCs on the bus have: bit 0 is TC number 1
using TcNumbersTaken = std::uint32_t;

/// @returns the address to ask for when this TC number has none yet. TC number 1 asks for 247, the TC address of
/// ISO 11783. The others leave it to TC number 1: some VTs reject our object pool after we lose 247 to the tractor's
/// own TC and move (#221). 210 has no preferred user, unlike 128, the first address many implements take.
constexpr std::uint8_t preferred_tc_address(std::uint8_t tcNumber)
{
	return (1 == tcNumber) ? 247 : 210;
}

/// @returns the bit of the TC with this NAME, 0 for any other device. Function codes above 127 depend on the industry
/// group and device class: 130 is only a TC in industry group 2 (agriculture), device class 0 (non-specific).
inline TcNumbersTaken taken_tc_number(const isobus::NAME &name)
{
	const bool isTc = (static_cast<std::uint8_t>(isobus::NAME::Function::TaskController) == name.get_function_code()) &&
	  (2 == name.get_industry_group()) &&
	  (0 == name.get_device_class());
	return isTc ? TcNumbersTaken{ 1 } << (name.get_function_instance() & 0x1F) : 0;
}

/// @brief Keeps the number used before while it is free, like an ECU claims its last address first
/// @param taken The numbers of the other TCs
/// @param last The number used before, 0: none
/// @returns the last number, or else the lowest free one; nullopt when all 32 are taken
inline std::optional<std::uint8_t> choose_tc_number(TcNumbersTaken taken, std::uint8_t last)
{
	const auto isFree = [taken](std::uint8_t number) { return 0 == (taken & (TcNumbersTaken{ 1 } << (number - 1))); };
	if (last >= 1 && last <= 32 && isFree(last))
	{
		return last;
	}
	for (std::uint8_t number = 1; number <= 32; number++)
	{
		if (isFree(number))
		{
			return number;
		}
	}
	return std::nullopt;
}
