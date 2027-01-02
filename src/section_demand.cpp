#include "section_demand.hpp"

#include "logging_utils.hpp"

#include <algorithm>
#include <cstddef>
#include <sstream>

bool SectionDemand::receive(const std::vector<bool> &states, std::uint32_t nowMs)
{
	const bool resumed = !lastReceivedMs || ((nowMs - *lastReceivedMs) >= TIMEOUT_MS);
	lastReceivedMs = nowMs;
	if (states != demand)
	{
		demand = states;
		changesSinceLog++;
	}
	return resumed;
}

bool SectionDemand::log_due(std::uint32_t nowMs) const
{
	return (0 != changesSinceLog) && ((nowMs - lastLogMs) >= LOG_INTERVAL_MS);
}

void SectionDemand::write_log(std::uint8_t numberOfSections, std::uint32_t nowMs)
{
	if (demand != loggedDemand)
	{
		std::ostream &line = log("AOG");
		line << "Section demand (PGN 229): " << describe(demand, numberOfSections);
		if (changesSinceLog > 1)
		{
			line << " (" << (changesSinceLog - 1) << " intermediate changes not logged)";
		}
		line << std::endl;
		loggedDemand = demand;
	}
	changesSinceLog = 0;
	lastLogMs = nowMs;
}

void SectionDemand::update_arriving(std::uint32_t nowMs)
{
	const bool arrivingNow = lastReceivedMs && ((nowMs - *lastReceivedMs) < TIMEOUT_MS);
	if (arrivingNow == arriving)
	{
		return;
	}
	arriving = arrivingNow;
	log("AOG") << (arriving ? "Section demand (PGN 229) started arriving"
	                        : "Section demand (PGN 229) stopped arriving (AOG sends it only while a field is open)")
	           << std::endl;
}

bool SectionDemand::is_arriving() const
{
	return arriving;
}

SectionDemand::Warning SectionDemand::check_working(std::uint64_t name, const std::string &client, bool automatic, const std::vector<bool> &actual, std::uint32_t nowMs, const std::vector<std::uint8_t> &aogSectionOf)
{
	// Demanded: AOG asks for any of the sections this implement follows (by default its own, one to one)
	bool demanded = false;
	const std::size_t followed = aogSectionOf.empty() ? actual.size() : aogSectionOf.size();
	for (std::size_t i = 0; arriving && !demanded && (i < followed); i++)
	{
		const std::size_t demandIndex = aogSectionOf.empty() ? i : aogSectionOf[i];
		demanded = (demandIndex < demand.size()) && demand[demandIndex];
	}
	const bool workingNow = (actual.end() != std::find(actual.begin(), actual.end(), true));

	if (!automatic || !workingNow || demanded)
	{
		const auto tracked = working.find(name);
		if (working.end() == tracked)
		{
			return Warning::None;
		}
		const bool warned = tracked->second.warned;
		working.erase(tracked);
		if (!warned)
		{
			return Warning::None;
		}
		log("AOG") << "Client " << client << " sections follow AOG's section control again" << std::endl;
		return Warning::Cleared;
	}

	auto &tracked = working.try_emplace(name, Working{ nowMs, false }).first->second;
	if (tracked.warned || ((nowMs - tracked.sinceMs) < WORKING_WITHOUT_DEMAND_WARNING_MS))
	{
		return Warning::None;
	}
	tracked.warned = true;
	log("AOG") << "WARNING: client " << client << " has been in automatic and working for "
	           << (WORKING_WITHOUT_DEMAND_WARNING_MS / 1000) << " s (actual: " << describe(actual, 0) << ") but AOG "
	           << (arriving ? "asks for no sections. Is AOG's section Auto button on?"
	                        : "sends no section states. Is a field open in AOG?")
	           << std::endl;
	return Warning::Raised;
}

bool SectionDemand::is_warned(std::uint64_t name) const
{
	const auto tracked = working.find(name);
	return (working.end() != tracked) && tracked->second.warned;
}

void SectionDemand::forget(std::uint64_t name)
{
	working.erase(name);
}

SectionDemand::Warning SectionDemand::check_unrecorded(bool workingNow, bool recorded, std::uint32_t nowMs)
{
	if (!workingNow || recorded)
	{
		const bool warned = is_unrecorded();
		unrecorded.reset();
		return warned ? Warning::Cleared : Warning::None;
	}

	if (!unrecorded)
	{
		unrecorded = Working{ nowMs, false };
	}
	if (unrecorded->warned || ((nowMs - unrecorded->sinceMs) < WORKING_WITHOUT_DEMAND_WARNING_MS))
	{
		return Warning::None;
	}
	unrecorded->warned = true;
	log("AOG") << "WARNING: an implement has been working for " << (WORKING_WITHOUT_DEMAND_WARNING_MS / 1000)
	           << " s but no task is running, so the work is not recorded. Is a field open in AOG?" << std::endl;
	return Warning::Raised;
}

bool SectionDemand::is_unrecorded() const
{
	return unrecorded && unrecorded->warned;
}

void SectionDemand::forget_unrecorded()
{
	unrecorded.reset();
}

std::string SectionDemand::describe(const std::vector<bool> &demand, std::uint8_t numberOfSections)
{
	std::ostringstream ranges;
	std::size_t onCount = 0;
	std::size_t count = (0 == numberOfSections) ? demand.size() : std::min<std::size_t>(numberOfSections, demand.size());
	for (std::size_t i = 0; i < count; i++)
	{
		if (!demand[i] || ((i > 0) && demand[i - 1]))
		{
			onCount += demand[i] ? 1 : 0;
			continue;
		}
		std::size_t last = i;
		while ((last + 1 < count) && demand[last + 1])
		{
			last++;
		}
		ranges << ((0 == onCount) ? "" : ",") << (i + 1);
		if (last > i)
		{
			ranges << "-" << (last + 1);
		}
		onCount++;
	}
	if (0 == onCount)
	{
		return "all off";
	}
	return std::to_string(onCount) + " on: " + ranges.str();
}
