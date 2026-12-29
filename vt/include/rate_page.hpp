/**
 * @file rate_page.hpp
 * @brief Turns the TC's rate assignment snapshot into the rows of the VT rate sources page.
 *
 * Output strings are ISO 8859-1 bytes in a std::string; input strings are UTF-8.
 */
#pragma once

#include "task_controller.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

inline constexpr std::size_t RATE_ROWS_PER_PAGE = 8;

struct RateSourceChoice
{
	RateAssignMode mode = RateAssignMode::Auto;
	std::uint8_t source = 0; ///< Used when the mode is Source

	bool operator==(const RateSourceChoice &) const = default;
};

struct RateRowText
{
	std::string element, type, source, now;
};

struct RatePage
{
	std::vector<RateRowText> rows;
	std::string warning;
	std::size_t page = 0;
	std::size_t pages = 1;
	bool canAskAgain = false;
};

/// @brief Works out the rows of one page, the warning line and whether any row, on any page, can be asked again
/// @param page clamped to the last page
/// @param refusal why the last source change was refused, shown before any other warning; empty when it wasn't
/// @param pressedHint the hint of the row the operator pressed, shown before the TC's warning; empty when there is none
RatePage compute_rate_page(const RateAssignmentSnapshot &snapshot, std::size_t page, const std::string &refusal, const std::string &pressedHint);

/// @brief Finds the same element and rate type in a newer snapshot
/// @returns nullptr when it is gone
const RateAssignmentRow *find_rate_row(const RateAssignmentSnapshot &snapshot, const RateAssignmentRow &row);

/// @brief The choice a press moves to: None, Auto, the available sources by id, back to None
/// @returns the next choice; a source that is no longer available moves on to the next higher available id, else None
RateSourceChoice next_rate_source(const RateAssignmentRow &row, const std::vector<RateSourceInfo> &sources);
