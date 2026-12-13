#include "rate_page.hpp"

#include "AOG_TC.iop.h"
#include "ui_status.hpp"

#include <algorithm>
#include <optional>

namespace
{
	std::optional<std::uint8_t> lowest_available_above(const RateAssignmentRow &row, const std::vector<RateSourceInfo> &sources, std::uint8_t above)
	{
		std::optional<std::uint8_t> lowest;
		for (const RateSourceInfo &source : sources)
		{
			if (source.ddi == row.ddi && source.id > above && (!lowest || source.id < *lowest))
			{
				lowest = source.id;
			}
		}
		return lowest;
	}

	std::string element_text(const RateAssignmentRow &row)
	{
		// the label is the designator, then " (2)" for the implement when more than one is connected
		const std::string suffix = row.label.substr(row.designator.size()) + (row.share < 100 ? " " + std::to_string(row.share) + "%" : "");
		const std::string designator = row.designator.empty() ? "Element " + std::to_string(row.elementNumber) : to_latin1(row.designator);
		return designator.substr(0, RateElement0_LEN - suffix.size()) + suffix;
	}

	std::string type_text(std::uint16_t ddi)
	{
		switch (static_cast<isobus::DataDescriptionIndex>(ddi))
		{
			case isobus::DataDescriptionIndex::SetpointVolumePerAreaApplicationRate:
				return "Volume per area";
			case isobus::DataDescriptionIndex::SetpointMassPerAreaApplicationRate:
				return "Mass per area";
			case isobus::DataDescriptionIndex::SetpointCountPerAreaApplicationRate:
				return "Count per area";
			default:
				return "";
		}
	}

	std::string source_text(const RateAssignmentRow &row, const std::vector<RateSourceInfo> &sources)
	{
		switch (row.mode)
		{
			case RateAssignMode::None:
				return "None";
			case RateAssignMode::Auto:
				return "Auto";
			default:
				break;
		}
		const auto found = std::find_if(sources.begin(), sources.end(), [&](const RateSourceInfo &source) { return source.id == row.source; });
		const std::string id = std::to_string(row.source);
		return found != sources.end() && !found->name.empty() ? id + " " + to_latin1(found->name) : id;
	}

	std::string warning_text(const RateAssignmentSnapshot &snapshot, const std::string &refusal, const std::string &pressedHint)
	{
		if (!refusal.empty())
		{
			return refusal;
		}
		if (!pressedHint.empty())
		{
			return to_latin1(pressedHint);
		}
		if (!snapshot.warning.empty())
		{
			return to_latin1(snapshot.warning);
		}
		return "Press a source to change it.";
	}
} // namespace

RatePage compute_rate_page(const RateAssignmentSnapshot &snapshot, std::size_t page, const std::string &refusal, const std::string &pressedHint)
{
	const std::vector<RateAssignmentRow> &rows = snapshot.rows;
	RatePage result;
	result.pages = std::max<std::size_t>(1, (rows.size() + RATE_ROWS_PER_PAGE - 1) / RATE_ROWS_PER_PAGE);
	result.page = std::min(page, result.pages - 1);
	const std::size_t first = result.page * RATE_ROWS_PER_PAGE;
	const std::size_t last = std::min(rows.size(), first + RATE_ROWS_PER_PAGE);
	for (std::size_t i = first; i < last; ++i)
	{
		result.rows.push_back({ element_text(rows[i]), type_text(rows[i].ddi), source_text(rows[i], snapshot.sources), to_latin1(rows[i].now) });
	}
	result.warning = warning_text(snapshot, refusal, pressedHint);
	result.canAskAgain = std::any_of(rows.begin(), rows.end(), [](const RateAssignmentRow &row) { return row.canAskAgain; });
	return result;
}

const RateAssignmentRow *find_rate_row(const RateAssignmentSnapshot &snapshot, const RateAssignmentRow &row)
{
	const auto found = std::find_if(snapshot.rows.begin(), snapshot.rows.end(), [&](const RateAssignmentRow &candidate) {
		return candidate.clientName == row.clientName && candidate.elementNumber == row.elementNumber && candidate.ddi == row.ddi;
	});
	return found != snapshot.rows.end() ? &*found : nullptr;
}

RateSourceChoice next_rate_source(const RateAssignmentRow &row, const std::vector<RateSourceInfo> &sources)
{
	if (RateAssignMode::None == row.mode)
	{
		return { RateAssignMode::Auto, 0 };
	}
	const std::uint8_t above = RateAssignMode::Source == row.mode ? row.source : 0;
	const std::optional<std::uint8_t> next = lowest_available_above(row, sources, above);
	return next ? RateSourceChoice{ RateAssignMode::Source, *next } : RateSourceChoice{ RateAssignMode::None, 0 };
}
