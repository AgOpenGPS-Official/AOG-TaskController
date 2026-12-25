/**
 * @file task_list.hpp
 * @brief Turns the office tasks on offer into the texts of the VT task list.
 *
 * Output strings are ISO 8859-1 bytes in a std::string, not cut to the pool's lengths; input strings are UTF-8.
 */
#pragma once

#include "office_tasks.hpp"
#include "task_store.hpp"

#include <cstddef>
#include <ctime>
#include <optional>
#include <string>
#include <vector>

inline constexpr std::size_t TASK_LIST_ROWS = 7;
inline constexpr std::size_t TASK_LIST_NAME_LENGTH = 35; ///< Characters of a task's name on the VT
inline constexpr std::size_t TASK_LIST_FIELD_LENGTH = 40; ///< Characters of a task's field on the VT
inline constexpr std::size_t TASK_LIST_WORK_LENGTH = 56; ///< Characters of the line that says which work it is about

struct TaskListRow
{
	std::string name, field, state;
};

struct TaskListPage
{
	std::string title; ///< "Task list", or "Task list 1/2"
	std::string work; ///< Which visit a pick moves
	std::string noneState; ///< "now" when the visit is in no office task
	bool canPick = false; ///< There is a visit to move
	std::vector<TaskListRow> rows;
	std::size_t page = 0;
	std::size_t pages = 1;
};

/// @brief TASK_LIST_ROWS tasks a page
/// @param page stops at the last page
TaskListPage compute_task_list(const TaskStore &store, const std::optional<Visit> &visit, const std::vector<office_tasks::Offered> &offered, std::time_t now, std::size_t page);
