#include "task_page.hpp"

#include "isobus/isobus/isobus_data_dictionary.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "ui_status.hpp"

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <ctime>
#include <iomanip>
#include <limits>
#include <map>
#include <optional>
#include <sstream>

namespace
{
	using DDI = isobus::DataDescriptionIndex;

	constexpr const char *SQUARE_METRE = "m\xC2\xB2";
	constexpr std::size_t HOURS_MINUTES_END = 16; // "YYYY-MM-DDTHH:MM"
	constexpr std::size_t HOURS_MINUTES_START = 11;
	constexpr std::size_t SHORT_FIELD_LENGTH = 15;

	std::string decimals(double value, int places, const char *unit)
	{
		char text[48];
		std::snprintf(text, sizeof(text), "%.*f %s", places, value, unit);
		return text;
	}

	std::string clock_text(std::int64_t seconds)
	{
		char text[24];
		std::snprintf(text, sizeof(text), "%lld:%02d:%02d", static_cast<long long>(seconds / 3600), static_cast<int>(seconds / 60 % 60), static_cast<int>(seconds % 60));
		return text;
	}

	/// @param onPart short words, for a row that starts with the part's name
	std::string total_name(std::uint16_t ddi, bool onPart)
	{
		switch (static_cast<DDI>(ddi))
		{
			case DDI::ApplicationTotalVolume_L:
			case DDI::ApplicationTotalVolume_ml:
				return onPart ? "volume" : "Total volume";
			case DDI::ApplicationTotalMass_kg:
			case DDI::ApplicationTotalMassGram_g:
				return onPart ? "mass" : "Total mass";
			case DDI::ApplicationTotalCount:
				return onPart ? "count" : "Total count";
			case DDI::TotalArea:
				return onPart ? "area" : "Implement area";
			case DDI::EffectiveTotalDistance:
				return onPart ? "distance" : "Distance";
			case DDI::EffectiveTotalTime:
				return onPart ? "work time" : "Work time";
			default:
				break;
		}
		const isobus::DataDictionary::Entry &entry = isobus::DataDictionary::get_entry(ddi);
		return entry.ddi == ddi ? to_latin1(entry.name) : "DDI " + std::to_string(ddi);
	}

	std::string unescape(const std::string &text)
	{
		const std::map<std::string, char> named{ { "amp", '&' }, { "lt", '<' }, { "gt", '>' }, { "quot", '"' }, { "apos", '\'' } };
		std::string result;
		for (std::size_t i = 0; i < text.size();)
		{
			const std::size_t end = text[i] == '&' ? text.find(';', i) : std::string::npos;
			if (end != std::string::npos)
			{
				const std::string entity = text.substr(i + 1, end - i - 1);
				const auto found = named.find(entity);
				if (found != named.end() || (!entity.empty() && entity[0] == '#'))
				{
					result += found != named.end() ? found->second : ' ';
					i = end + 1;
					continue;
				}
			}
			result += text[i++];
		}
		return result;
	}

	std::optional<std::string> attribute(const std::string &tag, const std::string &name)
	{
		const std::string key = " " + name + "=\"";
		const std::size_t start = tag.find(key);
		const std::size_t end = start == std::string::npos ? start : tag.find('"', start + key.size());
		if (end == std::string::npos)
		{
			return std::nullopt;
		}
		return tag.substr(start + key.size(), end - start - key.size());
	}

	std::map<std::uint16_t, std::string> element_designators(const std::string &xml)
	{
		std::map<std::uint16_t, std::string> result;
		for (std::size_t at = xml.find("<DET "); at != std::string::npos; at = xml.find("<DET ", at + 1))
		{
			const std::string tag = xml.substr(at, xml.find('>', at) - at);
			const std::optional<std::string> designator = attribute(tag, "D");
			const std::optional<std::string> number = attribute(tag, "E");
			if (!designator || !number)
			{
				continue;
			}
			std::uint16_t element = 0;
			const char *const last = number->data() + number->size();
			const std::from_chars_result parsed = std::from_chars(number->data(), last, element);
			if (parsed.ec == std::errc() && parsed.ptr == last)
			{
				result[element] = unescape(*designator);
			}
		}
		return result;
	}

	// Only a DDI that repeats on a device gets the part's name in front, to keep the rows short
	std::string row_name(const std::string &name, std::uint16_t element, const std::map<std::uint16_t, std::string> &designators, bool duplicate)
	{
		constexpr std::size_t overhead = 2;
		constexpr std::size_t minimum = 3;
		if (!duplicate || TASK_TOTAL_NAME_LENGTH < name.size() + overhead + minimum)
		{
			return name;
		}
		const auto found = designators.find(element);
		const std::string prefix = found == designators.end() || found->second.empty() ? "Element " + std::to_string(element) : to_latin1(found->second);
		return shorten(prefix, TASK_TOTAL_NAME_LENGTH - overhead - name.size()) + ": " + name;
	}

	std::optional<std::time_t> parse_time(const std::string &text)
	{
		std::tm parts{};
		std::istringstream in(text);
		in >> std::get_time(&parts, "%Y-%m-%dT%H:%M:%S");
		if (in.fail())
		{
			return std::nullopt;
		}
		parts.tm_isdst = -1;
		return std::mktime(&parts);
	}

	std::string started_text(const Task &task, std::time_t now)
	{
		if (task.periods.empty())
		{
			return "";
		}
		std::int64_t seconds = 0;
		for (const TaskPeriod &period : task.periods)
		{
			const std::optional<std::time_t> start = parse_time(period.start);
			const std::optional<std::time_t> stop = period.stop.empty() ? std::optional<std::time_t>(now) : parse_time(period.stop);
			if (start && stop && *stop >= *start)
			{
				seconds += static_cast<std::int64_t>(std::difftime(*stop, *start));
			}
		}
		// Whole minutes, so the string goes to the VT once a minute instead of every second
		const std::int64_t minutes = seconds / 60;
		return "Open " + std::to_string(minutes / 60) + " h " + std::to_string(minutes % 60) + " min   periods " + std::to_string(task.periods.size());
	}

	std::string field_text(const Task &task)
	{
		std::string field = to_latin1(task.field);
		if (!task.office)
		{
			return field;
		}
		const std::string name = to_latin1(task.office->display_name());
		if (field.size() + 2 + name.size() > TASK_FIELD_LENGTH)
		{
			field = shorten(field, SHORT_FIELD_LENGTH);
		}
		return field + ": " + name;
	}

	std::string state_text(const Task &task, bool running)
	{
		if (running)
		{
			return task.finished ? "FINISHES ON CLOSE" : "RUNNING";
		}
		return task.finished ? "FINISHED" : "PAUSED";
	}

	std::int64_t largest(const std::vector<TotalValue> &values, DDI ddi)
	{
		std::int64_t result = 0;
		for (const TotalValue &value : values)
		{
			if (static_cast<DDI>(value.ddi) == ddi)
			{
				result = std::max(result, value.value);
			}
		}
		return result;
	}

	std::optional<std::string> per_hectare(std::uint16_t ddi, double perHectare)
	{
		switch (static_cast<DDI>(ddi))
		{
			case DDI::ApplicationTotalVolume_L:
				return decimals(perHectare, 1, "l/ha");
			case DDI::ApplicationTotalVolume_ml:
				return decimals(perHectare / 1000.0, 1, "l/ha");
			case DDI::ApplicationTotalMass_kg:
				return decimals(perHectare, 1, "kg/ha");
			case DDI::ApplicationTotalMassGram_g:
				return decimals(perHectare / 1000.0, 1, "kg/ha");
			case DDI::ApplicationTotalCount:
				return decimals(perHectare, 0, "/ha");
			default:
				return std::nullopt;
		}
	}

	void add_derived_rows(const std::vector<TotalValue> &values, const std::map<std::uint16_t, std::string> &designators, const std::map<std::uint16_t, std::size_t> &ddiCounts, std::vector<TaskTotalText> &rows)
	{
		const std::int64_t deviceArea = largest(values, DDI::TotalArea);
		const std::int64_t time = largest(values, DDI::EffectiveTotalTime);
		if (deviceArea <= 0)
		{
			return;
		}
		if (time > 0)
		{
			rows.push_back({ "Work rate", decimals(deviceArea / 10000.0 / (time / 3600.0), 2, "ha/h") });
		}
		for (const TotalValue &value : values)
		{
			const auto areaValue = std::find_if(values.begin(), values.end(), [&value](const TotalValue &other) { return static_cast<DDI>(other.ddi) == DDI::TotalArea && other.element == value.element; });
			const std::int64_t area = areaValue != values.end() ? areaValue->value : deviceArea;
			if (area <= 0)
			{
				continue;
			}
			const std::optional<std::string> perHectare = per_hectare(value.ddi, value.value / (area / 10000.0));
			if (perHectare)
			{
				const bool duplicate = ddiCounts.at(value.ddi) > 1;
				rows.push_back({ row_name((duplicate ? "avg " : "Average ") + total_name(value.ddi, true), value.element, designators, duplicate), *perHectare });
			}
		}
	}

	struct Chunk
	{
		std::size_t device;
		std::vector<TaskTotalText> rows;
	};

	std::vector<Chunk> chunks_per_device(const TaskStore &store, const Task &task)
	{
		std::map<std::size_t, std::vector<TotalValue>> perDevice;
		if (!task.periods.empty())
		{
			for (const TotalValue &value : task.periods.back().values)
			{
				if (value.settable)
				{
					perDevice[value.device].push_back(value);
				}
			}
		}
		std::vector<Chunk> chunks;
		for (const auto &entry : perDevice)
		{
			const std::map<std::uint16_t, std::string> designators = element_designators(store.devices[entry.first].xml);
			std::map<std::uint16_t, std::size_t> ddiCounts;
			for (const TotalValue &value : entry.second)
			{
				++ddiCounts[value.ddi];
			}
			std::vector<TaskTotalText> rows;
			for (const TotalValue &value : entry.second)
			{
				const bool duplicate = ddiCounts[value.ddi] > 1;
				rows.push_back({ row_name(total_name(value.ddi, duplicate), value.element, designators, duplicate), format_total(value.ddi, value.value) });
			}
			add_derived_rows(entry.second, designators, ddiCounts, rows);
			for (std::size_t first = 0; first < rows.size(); first += TASK_TOTALS_PER_PAGE)
			{
				const std::size_t last = std::min(rows.size(), first + TASK_TOTALS_PER_PAGE);
				chunks.push_back({ entry.first, { rows.begin() + first, rows.begin() + last } });
			}
		}
		return chunks;
	}

	std::string implement_text(const TaskStore &store, std::size_t device, const TaskPageInputs &inputs, bool running)
	{
		const std::string name = inputs.implementName(store.devices[device].name);
		std::string text = name.empty() ? "Implement " + std::to_string(device + 1) : name;
		if (running)
		{
			const auto read = inputs.readTimes.find(device);
			if (read == inputs.readTimes.end())
			{
				text += "   not connected";
			}
			else if (read->second.size() >= HOURS_MINUTES_END)
			{
				text += "   read " + read->second.substr(HOURS_MINUTES_START, HOURS_MINUTES_END - HOURS_MINUTES_START);
			}
		}
		return to_latin1(text);
	}
} // namespace

TaskPage compute_task_page(const TaskStore &store, const std::optional<ShownTask> &shown, const TaskPageInputs &inputs, std::size_t page)
{
	TaskPage result;
	result.title = "Task";
	if (!shown || shown->index >= store.tasks.size())
	{
		result.field = "No field opened yet";
		return result;
	}
	const Task &task = store.tasks[shown->index];
	const std::vector<Chunk> chunks = chunks_per_device(store, task);
	const std::size_t pages = std::max<std::size_t>(1, chunks.size());
	result.page = std::min(page, pages - 1);
	result.pages = pages;
	if (pages > 1)
	{
		result.title = "Task " + std::to_string(result.page + 1) + "/" + std::to_string(pages);
	}
	result.field = field_text(task);
	result.state = state_text(task, shown->running);
	result.started = started_text(task, inputs.now);
	result.finishButton = "Finish task";
	if (task.finished)
	{
		result.finishButton = shown->running ? "Keep task open" : "Reopen task";
	}
	if (!chunks.empty())
	{
		const Chunk &chunk = chunks[result.page];
		result.implement = implement_text(store, chunk.device, inputs, shown->running);
		result.totals = chunk.rows;
	}
	return result;
}

ImportStatus import_status(bool folderReady, bool fieldOpen, const std::string &lastResult)
{
	if (!folderReady)
	{
		return { lastResult.empty() ? "No TASKDATA folder in office/import" : lastResult, false };
	}
	if (fieldOpen)
	{
		return { "Close the field to import", false };
	}
	return { lastResult.empty() ? "TASKDATA folder found, ready to import" : lastResult, true };
}

std::string format_total(std::uint16_t ddi, std::int64_t value)
{
	const isobus::DataDictionary::Entry &entry = isobus::DataDictionary::get_entry(ddi);
	if (entry.ddi != ddi)
	{
		return std::to_string(value);
	}
	const std::string &unit = entry.unitSymbol;
	if (unit == SQUARE_METRE)
	{
		return decimals(value / 10000.0, 2, "ha");
	}
	if (unit == "mm")
	{
		return decimals(value / 1e6, 2, "km");
	}
	if (unit == "s")
	{
		return value < 0 ? std::to_string(value) : clock_text(value);
	}
	if (unit == "ml")
	{
		return decimals(value / 1000.0, 1, "l");
	}
	if (unit == "L")
	{
		return std::to_string(value) + " l";
	}
	if (unit == "g")
	{
		return decimals(value / 1000.0, 1, "kg");
	}
	if (unit == "kg")
	{
		return std::to_string(value) + " kg";
	}
	if (unit == "#")
	{
		return std::to_string(value);
	}
	return to_latin1(entry.format_value(static_cast<std::int32_t>(std::clamp<std::int64_t>(value, std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max()))));
}
