/**
 * @file office_file.hpp
 * @brief Reads the TASKDATA folder farm management software made, and refuses one that can't be used.
 */
#pragma once

#include "task_store.hpp"

#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace isoxml
{
	struct OfficeTask
	{
		std::string id;
		std::string name;
		std::string field; ///< Empty when the task has none, or one that isn't in the file
		int status = 0; ///< 1 planned, 2 running, 3 paused, 4 completed; 0 for any other
		std::vector<OfficeTotal> totals; ///< Of its last recorded TIM, for the implements the file describes
	};

	struct OfficeFile
	{
		std::vector<OfficeTask> tasks; ///< In file order
	};

	/// The file can't be used; what() is the reason, short enough for the VT
	struct OfficeFileRefused : std::runtime_error
	{
		using std::runtime_error::runtime_error;
	};

	/// @brief Reads TASKDATA.XML and the files it refers to, all or nothing
	/// @throws OfficeFileRefused; any other exception means it couldn't be read now, e.g. another program has it open
	OfficeFile read_office_file(const std::filesystem::path &folder);

	/// @returns the entry of the folder with this name in any mix of capitals, nothing when there is none or no folder
	std::optional<std::filesystem::path> find_ignoring_case(const std::filesystem::path &folder, std::string_view name);

	/// @returns true when both are the same, with ASCII letters in any mix of capitals
	bool equals_ignoring_case(std::string_view first, std::string_view second);
}
