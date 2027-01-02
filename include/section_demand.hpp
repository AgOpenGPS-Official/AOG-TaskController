/**
 * @file section_demand.hpp
 * @brief AOG's section demand (PGN 229), and the implements that work while AOG asks for none of their sections.
 */
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

class SectionDemand
{
public:
	static constexpr std::uint32_t TIMEOUT_MS = 2000; ///< AOG sends PGN 229 every frame while a field is open
	static constexpr std::uint32_t LOG_INTERVAL_MS = 200;
	static constexpr std::uint32_t WORKING_WITHOUT_DEMAND_WARNING_MS = 10000;

	enum class Warning
	{
		None,
		Raised,
		Cleared
	};

	/// @returns true when PGN 229 starts arriving after a gap. Older AOG versions send no field name, but PGN 229
	/// only flows while a field is open, so this marks a field opening.
	bool receive(const std::vector<bool> &states, std::uint32_t nowMs);
	/// @returns true when the demand changed and LOG_INTERVAL_MS passed since the last write_log()
	bool log_due(std::uint32_t nowMs) const;
	/// @param numberOfSections the most sections of any implement, 0 = log every section
	void write_log(std::uint8_t numberOfSections, std::uint32_t nowMs);
	/// @brief Logs when PGN 229 starts and stops arriving
	void update_arriving(std::uint32_t nowMs);
	bool is_arriving() const;
	/// @brief Warns when an implement in automatic is working while AOG asks for none of its sections, e.g. AOG's
	/// own section Auto button is off after a field change
	/// @param client the implement's address, for the log
	/// @param automatic whether the implement's section control is on
	/// @param aogSectionOf the AOG section each implement section follows (grouped sections share one); empty = section i follows AOG section i
	Warning check_working(std::uint64_t name, const std::string &client, bool automatic, const std::vector<bool> &actual, std::uint32_t nowMs, const std::vector<std::uint8_t> &aogSectionOf = {});
	bool is_warned(std::uint64_t name) const;
	void forget(std::uint64_t name);
	/// @brief Warns when an implement works while no task records it
	/// @param workingNow whether any implement reports a section on
	/// @param recorded whether a task runs, or none is expected
	Warning check_unrecorded(bool workingNow, bool recorded, std::uint32_t nowMs);
	bool is_unrecorded() const; ///< the warning of check_unrecorded() is up
	void forget_unrecorded();

	/// @returns e.g. "3 on: 1-2,4", or "all off"
	/// @param numberOfSections how many to describe, 0 = all
	static std::string describe(const std::vector<bool> &demand, std::uint8_t numberOfSections);

private:
	struct Working
	{
		std::uint32_t sinceMs = 0;
		bool warned = false;
	};

	std::vector<bool> demand;
	std::vector<bool> loggedDemand;
	std::uint32_t changesSinceLog = 0;
	std::optional<std::uint32_t> lastReceivedMs;
	std::uint32_t lastLogMs = 0;
	bool arriving = false;
	std::map<std::uint64_t, Working> working; ///< Per client NAME
	std::optional<Working> unrecorded;
};
