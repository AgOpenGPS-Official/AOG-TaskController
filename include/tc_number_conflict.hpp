/**
 * @brief Tells whether another Task Controller on the bus has our TC number
 */
#pragma once

#include "isobus/isobus/can_NAME.hpp"

#include <cstdint>

/// @returns true for the NAME of an ISOBUS Task Controller. Function codes above 127 depend on the industry group
/// and device class: 130 is only a TC in industry group 2 (agriculture), device class 0 (non-specific).
inline bool is_task_controller(const isobus::NAME &name)
{
	return (static_cast<std::uint8_t>(isobus::NAME::Function::TaskController) == name.get_function_code()) &&
	  (2 == name.get_industry_group()) &&
	  (0 == name.get_device_class());
}

/// @brief The number ISO 11783-10 6.7 gives a TC, by which implements and operators tell TCs apart
inline int get_tc_number(const isobus::NAME &name)
{
	return static_cast<int>(name.get_function_instance()) + 1;
}

/// @brief Whether two TCs on one bus have the same number. Which of them holds the preferred address 247 doesn't matter:
/// the other one claims a free address, and implements find a TC by its NAME.
inline bool is_tc_number_conflict(const isobus::NAME &ours, const isobus::NAME &other)
{
	return (ours.get_full_name() != other.get_full_name()) &&
	  is_task_controller(ours) &&
	  is_task_controller(other) &&
	  (ours.get_function_instance() == other.get_function_instance());
}
