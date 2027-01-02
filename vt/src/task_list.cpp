#include "task_list.hpp"

#include "ui_status.hpp"

#include <algorithm>

namespace
{
	// Positions in "YYYY-MM-DDTHH:MM:SS"
	constexpr std::size_t DATE_LENGTH = 10;
	constexpr std::size_t MONTH_DAY_START = 5;
	constexpr std::size_t HOURS_MINUTES_START = 11;
	constexpr std::size_t PART_LENGTH = 5;

	std::string time_part(const std::string &time, std::size_t start)
	{
		return time.size() >= start + PART_LENGTH ? time.substr(start, PART_LENGTH) : "?";
	}

	std::string local_date(std::time_t time)
	{
		std::tm local{};
#if defined(_WIN32)
		localtime_s(&local, &time);
#else
		localtime_r(&time, &local);
#endif
		char text[DATE_LENGTH + 1] = "";
		std::strftime(text, sizeof(text), "%Y-%m-%d", &local);
		return text;
	}

	std::string work_text(const std::string &field, const TaskPeriod &period, std::time_t now)
	{
		std::string times = time_part(period.start, HOURS_MINUTES_START);
		if (period.start.compare(0, DATE_LENGTH, local_date(now)) != 0)
		{
			times = time_part(period.start, MONTH_DAY_START) + " " + times;
		}
		times = period.stop.empty() ? "since " + times : times + " to " + time_part(period.stop, HOURS_MINUTES_START);
		const std::string rest = ", " + times + ", belongs to:";
		return shorten(to_latin1(field), TASK_LIST_WORK_LENGTH - rest.size()) + rest;
	}

	std::string shown_name(const office_tasks::Offered &task)
	{
		return shorten(to_latin1(task.link.display_name()), TASK_LIST_NAME_LENGTH);
	}

	std::string shown_field(const office_tasks::Offered &task)
	{
		return shorten(to_latin1(task.field), TASK_LIST_FIELD_LENGTH);
	}

	/// Two tasks that would look the same on the list get their ID
	std::string name_text(const office_tasks::Offered &task, const std::vector<office_tasks::Offered> &offered)
	{
		const std::string name = shown_name(task);
		const std::string field = shown_field(task);
		if (std::count_if(offered.begin(), offered.end(), [&](const office_tasks::Offered &other) { return shown_field(other) == field && shown_name(other) == name; }) < 2)
		{
			return name;
		}
		const std::string id = " (" + to_latin1(task.link.task) + ")";
		return shorten(name, TASK_LIST_NAME_LENGTH - std::min(TASK_LIST_NAME_LENGTH, id.size())) + id;
	}

	const char *state_text(const office_tasks::Offered &task)
	{
		if (task.current)
		{
			return "now";
		}
		return task.status == 1 ? "planned" : (task.status == 2 ? "running" : "paused");
	}
} // namespace

TaskListPage compute_task_list(const TaskStore &store, const std::optional<Visit> &visit, const std::vector<office_tasks::Offered> &offered, std::time_t now, std::size_t page)
{
	TaskListPage result;
	result.pages = std::max<std::size_t>(1, (offered.size() + TASK_LIST_ROWS - 1) / TASK_LIST_ROWS);
	result.page = std::min(page, result.pages - 1);
	result.title = "Task list";
	if (result.pages > 1)
	{
		result.title += " " + std::to_string(result.page + 1) + "/" + std::to_string(result.pages);
	}
	result.work = "Open a field in AgOpenGPS to pick a task";
	if (visit)
	{
		const Task &record = store.tasks[visit->task];
		result.work = work_text(record.field, record.periods[visit->period], now);
		result.noneState = record.office ? "" : "now";
		result.canPick = true;
	}
	for (std::size_t i = result.page * TASK_LIST_ROWS; i < offered.size() && result.rows.size() < TASK_LIST_ROWS; ++i)
	{
		const office_tasks::Offered &task = offered[i];
		result.rows.push_back({ name_text(task, offered), shown_field(task), state_text(task) });
	}
	return result;
}
