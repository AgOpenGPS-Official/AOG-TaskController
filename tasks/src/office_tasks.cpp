#include "office_tasks.hpp"

#include <algorithm>
#include <map>

namespace
{
	std::string_view without_outer_spaces(std::string_view text)
	{
		const std::size_t first = text.find_first_not_of(' ');
		return std::string_view::npos == first ? std::string_view() : text.substr(first, text.find_last_not_of(' ') - first + 1);
	}
}

namespace office_tasks
{
	bool same_field(std::string_view office, std::string_view opened)
	{
		office = without_outer_spaces(office);
		opened = without_outer_spaces(opened);
		return !office.empty() && isoxml::equals_ignoring_case(office, opened.substr(0, office.size())) && ((opened.size() == office.size()) || (' ' == opened[office.size()]));
	}

	std::vector<Offered> offered(const TaskStore &store, const std::optional<Visit> &visit, const isoxml::OfficeFile &file, const std::string &folder)
	{
		std::map<std::string_view, const Task *> records;
		for (const Task &record : store.tasks)
		{
			if (record.office && (record.office->folder == folder))
			{
				records.emplace(record.office->task, &record);
			}
		}

		const Task *visited = visit ? &store.tasks[visit->task] : nullptr;
		std::vector<Offered> result;
		for (const isoxml::OfficeTask &task : file.tasks)
		{
			const auto found = records.find(task.id);
			const Task *record = records.end() == found ? nullptr : found->second;
			const bool current = visited && (record == visited);
			if (!current && ((task.status < 1) || (task.status > 3) || (record && record->finished)))
			{
				continue;
			}
			const int status = (record && !record->periods.empty()) ? 3 : task.status;
			result.push_back({ { folder, task.id, task.name, task.totals }, task.field, status, visited && same_field(task.field, visited->field), current });
		}
		std::stable_partition(result.begin(), result.end(), [](const Offered &task) { return task.matches; });

		if (visited && visited->office && std::none_of(result.begin(), result.end(), [](const Offered &task) { return task.current; }))
		{
			result.insert(result.begin(), { *visited->office, visited->field, 3, true, true });
		}
		return result;
	}
}
