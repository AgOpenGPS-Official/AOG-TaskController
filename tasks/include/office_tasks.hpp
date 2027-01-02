/**
 * @file office_tasks.hpp
 * @brief Says which tasks of the office file the operator can pick for a visit.
 */
#pragma once

#include "office_file.hpp"
#include "task_totals.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace office_tasks
{
	struct Offered
	{
		OfficeLink link;
		std::string field; ///< The office's name for it
		int status; ///< 1 planned, 2 running, 3 paused
		bool matches; ///< Its field is the visit's
		bool current; ///< The visit is in it now
	};

	/// @returns true when AgOpenGPS's name is the office's, also with something after a space: its import can add a date
	bool same_field(std::string_view office, std::string_view opened);

	/// @returns the tasks the operator can pick, those of the visit's field first, else in file order
	std::vector<Offered> offered(const TaskStore &store, const std::optional<Visit> &visit, const isoxml::OfficeFile &file, const std::string &folder);
}
