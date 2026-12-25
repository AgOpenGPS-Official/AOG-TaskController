/**
 * @file task_page.hpp
 * @brief Turns the stored tasks into the texts of the VT task page.
 *
 * Output strings are ISO 8859-1 bytes in a std::string, not cut to the pool's lengths; input strings are UTF-8.
 */
#pragma once

#include "task_store.hpp"
#include "task_totals.hpp"

#include <cstddef>
#include <cstdint>
#include <ctime>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

inline constexpr std::size_t TASK_TOTALS_PER_PAGE = 8;
inline constexpr std::size_t TASK_TOTAL_NAME_LENGTH = 27; ///< Characters of a total's name on the VT
inline constexpr std::size_t TASK_FIELD_LENGTH = 37; ///< Characters of the field and office task on the VT

struct TaskTotalText
{
	std::string name, value;
};

struct TaskPage
{
	std::string title; ///< "Task", or "Task 1/2"
	std::string field, state, started, implement;
	std::vector<TaskTotalText> totals;
	std::string finishButton; ///< Empty: no button
	std::size_t page = 0;
	std::size_t pages = 1;
};

struct TaskPageInputs
{
	std::function<std::string(std::uint64_t)> implementName; ///< Display name (UTF-8) for a client NAME, empty when not known
	std::map<std::size_t, std::string> readTimes; ///< Last read local time per device index of the connected implements
	std::time_t now;
};

/// @brief One page per implement and TASK_TOTALS_PER_PAGE totals, from the last period of the shown task
/// @param page stops at the last page
TaskPage compute_task_page(const TaskStore &store, const std::optional<ShownTask> &shown, const TaskPageInputs &inputs, std::size_t page);

/// The line above the Import button, and whether the button does something
struct ImportStatus
{
	std::string text;
	bool enabled = false;
};

/// @param lastResult how the last import went, empty when that is old news
ImportStatus import_status(bool folderReady, bool fieldOpen, const std::string &lastResult);

/// @returns the value with its unit, e.g. "12.34 ha" for DDI 116 and 123400
std::string format_total(std::uint16_t ddi, std::int64_t value);
