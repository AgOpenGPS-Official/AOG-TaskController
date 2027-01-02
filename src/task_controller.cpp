/**
 * @author Daan Steenbergen
 * @brief An ISOBUS Task Controller for AgOpenGPS
 * @version 0.1
 * @date 2025-1-20
 *
 * @copyright 2025 Daan Steenbergen
 */
#include "task_controller.hpp"
#include "logging_utils.hpp"
#include "settings.hpp"

#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool_helpers.hpp"
#include "isobus/isobus/isobus_task_controller_server.hpp"
#include "isobus/utility/system_timing.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <bitset>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <utility>

/// Delay between pool activation and applying the initial section control state, so the implement
/// has settled and answered the measurement commands before it is switched to automatic.
static constexpr std::uint32_t INITIAL_SECTION_CONTROL_DELAY_MS = 2000;

// Sanitize a string for use as a filename by replacing invalid characters with underscores
static std::string sanitize_filename(const std::string &input)
{
	std::string result = input;
	// Characters invalid on Windows (and / is invalid on POSIX too)
	const std::string invalid_chars = "\\/*:?\"<>|";
	for (char &c : result)
	{
		if (invalid_chars.find(c) != std::string::npos)
		{
			c = '_';
		}
	}
	return result;
}

// Finds the number of the first device element that lists the process data object as a child.
static bool find_owning_element_number(isobus::DeviceDescriptorObjectPool &pool,
                                       const isobus::task_controller_object::DeviceProcessDataObject &processData,
                                       std::uint16_t &elementNumber)
{
	for (std::uint32_t i = 0; i < pool.size(); i++)
	{
		auto object = pool.get_object_by_index(i);
		if (!object || object->get_object_type() != isobus::task_controller_object::ObjectTypes::DeviceElement)
		{
			continue;
		}

		auto elementObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(object);
		if (!elementObject)
		{
			continue;
		}

		for (std::uint16_t childId : elementObject->get_child_object_ids())
		{
			if (childId == processData.get_object_id())
			{
				elementNumber = elementObject->get_element_number();
				return true;
			}
		}
	}
	return false;
}

// The DDIs the TC pushes to implements as guidance data.
static bool is_guidance_data_ddi(std::uint16_t ddi)
{
	switch (static_cast<isobus::DataDescriptionIndex>(ddi))
	{
		case isobus::DataDescriptionIndex::GNSSQuality:
		case isobus::DataDescriptionIndex::GuidanceTrackSequenceNumber:
		case isobus::DataDescriptionIndex::UniqueGuidanceReferenceLineID:
		case isobus::DataDescriptionIndex::ActualGuidanceTrackNumber:
		case isobus::DataDescriptionIndex::GuidanceTrackNumberToTheRight:
		case isobus::DataDescriptionIndex::GuidanceTrackNumberToTheLeft:
		case isobus::DataDescriptionIndex::GuidanceLineSwathWidth:
		case isobus::DataDescriptionIndex::GuidanceLineDeviation:
			return true;
		default:
			return false;
	}
}

// The DDIs used to negotiate a track control level and report the control state.
static bool is_track_control_ddi(std::uint16_t ddi)
{
	switch (static_cast<isobus::DataDescriptionIndex>(ddi))
	{
		case isobus::DataDescriptionIndex::SupportedTrackControlLevels:
		case isobus::DataDescriptionIndex::SetpointTrackControlLevel:
		case isobus::DataDescriptionIndex::TrackControlState:
			return true;
		default:
			return false;
	}
}

// The device element with the given element number, nullptr when there is none.
static std::shared_ptr<isobus::task_controller_object::DeviceElementObject> element_by_number(isobus::DeviceDescriptorObjectPool &pool, std::uint16_t elementNumber)
{
	std::shared_ptr<isobus::task_controller_object::DeviceElementObject> result;
	for (std::uint32_t i = 0; i < pool.size() && !result; i++)
	{
		auto object = pool.get_object_by_index(i);
		if (object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceElement)
		{
			auto elementObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(object);
			if (elementObject && elementObject->get_element_number() == elementNumber)
			{
				result = elementObject;
			}
		}
	}
	return result;
}

// The designator of the device element with the given number, "" when there is none.
static std::string element_designator(isobus::DeviceDescriptorObjectPool &pool, std::uint16_t elementNumber)
{
	const auto element = element_by_number(pool, elementNumber);
	return element ? element->get_designator() : std::string();
}

// The process data object with the given DDI among the element's children, nullptr when there is none.
static std::shared_ptr<isobus::task_controller_object::DeviceProcessDataObject> child_process_data(isobus::DeviceDescriptorObjectPool &pool,
                                                                                                   const isobus::task_controller_object::DeviceElementObject &element,
                                                                                                   std::uint16_t ddi)
{
	std::shared_ptr<isobus::task_controller_object::DeviceProcessDataObject> result;
	for (std::uint16_t childId : element.get_child_object_ids())
	{
		auto object = pool.get_object_by_id(childId);
		if (!result && object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceProcessData)
		{
			auto processData = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(object);
			if (processData && processData->get_ddi() == ddi)
			{
				result = processData;
			}
		}
	}
	return result;
}

// Logs and keeps the DDOP bytes exactly as received, so pools from different sessions can be compared byte for byte.
// Files are named by hash, so each distinct pool is written once. Never affects activation.
static void save_received_ddop(std::uint64_t clientName, const std::vector<std::uint8_t> &rawPool, const std::vector<std::size_t> &chunkSizes)
{
	// FNV-1a 64-bit
	std::uint64_t hash = 0xcbf29ce484222325ULL;
	for (auto byte : rawPool)
	{
		hash = (hash ^ byte) * 0x100000001b3ULL;
	}
	std::ostringstream hashText;
	hashText << std::hex << std::setw(16) << std::setfill('0') << hash;

	std::ostringstream chunks;
	for (std::size_t i = 0; i < chunkSizes.size(); i++)
	{
		chunks << (i ? "/" : "") << chunkSizes[i];
	}

	auto fileName = std::to_string(clientName) + "/received/" + hashText.str() + ".ddop";
	auto &out = log("TC Server") << "Client " << clientName << " received DDOP: " << rawPool.size() << " bytes in "
	                             << chunkSizes.size() << " chunk(s) [" << chunks.str() << "], fnv1a64=" << hashText.str();
	try
	{
		auto path = Settings::get_filename_path(fileName);
		if (std::filesystem::exists(path))
		{
			out << " (already saved)" << std::endl;
			return;
		}
		std::ofstream outFile(path, std::ios::binary);
		outFile.write(reinterpret_cast<const char *>(rawPool.data()), static_cast<std::streamsize>(rawPool.size()));
		out << (outFile ? ", saved to " + fileName : ", failed to save " + fileName) << std::endl;
	}
	catch (const std::exception &e)
	{
		out << ", failed to save: " << e.what() << std::endl;
	}
}

void ClientState::set_number_of_sections(std::uint8_t number)
{
	numberOfSections = number;
	sectionSetpointStates.resize(number);
	sectionActualStates.resize(number);
	sectionToElementNumber.resize(number, 0); // Initialize all sections mapped to element 0 by default
	sectionGeometry.resize(number);
	aogSectionMap = section_layout::identity_map(number);
}

void ClientState::set_section_setpoint_state(std::uint8_t section, std::uint8_t state)
{
	if (section < numberOfSections)
	{
		sectionSetpointStates[section] = state;
	}
}

void ClientState::set_section_actual_state(std::uint8_t section, std::uint8_t state)
{
	if (section < numberOfSections)
	{
		sectionActualStates[section] = state;
	}
}

std::uint16_t ClientState::get_element_number_for_section(std::uint8_t section) const
{
	if (section < numberOfSections && section < sectionToElementNumber.size())
	{
		return sectionToElementNumber[section];
	}
	return 0;
}

void ClientState::note_section_reported_by(std::uint8_t section, std::uint16_t elementNumber)
{
	if (0 == get_element_number_for_section(section))
	{
		set_element_number_for_section(section, elementNumber);
	}
}

void ClientState::set_element_number_for_section(std::uint8_t section, std::uint16_t elementNumber)
{
	if (section < numberOfSections && section < sectionToElementNumber.size())
	{
		sectionToElementNumber[section] = elementNumber;
		elementToSection[elementNumber] = section;
	}
}

bool ClientState::try_get_section_for_element(std::uint16_t elementNumber, std::uint8_t &section) const
{
	auto it = elementToSection.find(elementNumber);
	if (it != elementToSection.end())
	{
		section = it->second;
		return true;
	}
	return false;
}

std::uint8_t ClientState::get_number_of_sections() const
{
	return numberOfSections;
}

std::uint8_t ClientState::get_section_setpoint_state(std::uint8_t section) const
{
	if (section < numberOfSections)
	{
		return sectionSetpointStates[section];
	}
	return SectionState::NOT_INSTALLED;
}

std::uint8_t ClientState::get_section_actual_state(std::uint8_t section) const
{
	if (section < numberOfSections)
	{
		// Per-element devices report each section in DDI 141, which on_value_command
		// stores in sectionActualStates directly, so no parent lookup is needed.
		if (usesPerElementControl)
		{
			return sectionActualStates[section];
		}

		// For modern/old devices using condensed DDIs, check parent hierarchy
		std::uint16_t elementNumber = get_element_number_for_section(section);
		if (is_element_or_parent_off(elementNumber))
		{
			return SectionState::OFF;
		}
		return sectionActualStates[section];
	}
	return SectionState::NOT_INSTALLED;
}

bool ClientState::update_owner_setpoint_work_state(std::uint16_t elementNumber, bool on)
{
	const auto found = ownerSetpointWorkStates.find(elementNumber);
	if ((found != ownerSetpointWorkStates.end()) && (found->second == on))
	{
		return false;
	}
	ownerSetpointWorkStates[elementNumber] = on;
	return true;
}

bool ClientState::is_any_section_setpoint_on() const
{
	for (std::uint8_t state : sectionSetpointStates)
	{
		if (state == SectionState::ON)
		{
			return true;
		}
	}
	return false;
}

bool ClientState::is_applying() const
{
	bool applying = actualWorkState;
	for (std::uint8_t section = 0; (section < numberOfSections) && !applying; section++)
	{
		applying = (get_section_actual_state(section) == SectionState::ON);
	}
	return applying;
}

bool ClientState::get_setpoint_work_state() const
{
	return setpointWorkState;
}

void ClientState::set_setpoint_work_state(bool state)
{
	setpointWorkState = state;
}

bool ClientState::get_actual_work_state() const
{
	return actualWorkState;
}

void ClientState::set_actual_work_state(bool state)
{
	actualWorkState = state;
}

bool ClientState::is_section_control_enabled() const
{
	return isSectionControlEnabled;
}

void ClientState::set_section_control_enabled(bool state)
{
	isSectionControlEnabled = state;
	// Commanded for every boom, including booms that have not reported DDI 160 yet, so one boom's report
	// is never aggregated against a missing entry for another; each boom's next report corrects its own entry
	for (std::uint16_t element : sectionControlStateElements)
	{
		elementSectionControlStates[element] = state;
	}
	for (auto &entry : elementSectionControlStates)
	{
		entry.second = state;
	}
}

void ClientState::schedule_initial_section_control(std::uint32_t dueMs)
{
	initialSectionControlDueMs = dueMs;
}

bool ClientState::take_due_initial_section_control(std::uint32_t nowMs)
{
	// Signed difference so the comparison survives timestamp wrap-around
	if (!initialSectionControlDueMs || static_cast<std::int32_t>(nowMs - *initialSectionControlDueMs) < 0)
	{
		return false;
	}
	initialSectionControlDueMs.reset();
	return true;
}

bool ClientState::uses_per_element_control() const
{
	return usesPerElementControl;
}

void ClientState::set_uses_per_element_control(bool state)
{
	usesPerElementControl = state;
}

std::uint16_t ClientState::get_per_element_setpoint_ddi() const
{
	return perElementSetpointDDI;
}

void ClientState::set_per_element_setpoint_ddi(std::uint16_t ddi)
{
	perElementSetpointDDI = ddi;
}

isobus::DeviceDescriptorObjectPool &ClientState::get_pool()
{
	return pool;
}

void ClientState::queue_geometry_command(const GeometryCommand &command)
{
	if (!command.changeThreshold)
	{
		unansweredGeometryRequests.insert({ command.ddi, command.element });
	}
	else if (std::find(geometryChangeThresholds.begin(), geometryChangeThresholds.end(), command) == geometryChangeThresholds.end())
	{
		geometryChangeThresholds.push_back(command);
	}
	geometryQueue.push_back(command);
}

void ClientState::requeue_geometry_change_thresholds()
{
	for (const auto &command : geometryChangeThresholds)
	{
		// One in flight may have reached the implement before it stopped its measurements, so it goes again too
		if (std::find(geometryQueue.begin(), geometryQueue.end(), command) == geometryQueue.end())
		{
			geometryQueue.push_back(command);
		}
	}
}

GeometryStep ClientState::next_geometry_command(std::uint32_t nowMs)
{
	constexpr std::uint32_t RESPONSE_TIMEOUT_MS = 1250; // T3
	constexpr std::uint8_t MAX_TRIES = 3;
	GeometryStep step;
	nowMs = std::max<std::uint32_t>(nowMs, 1);
	if (geometryInFlight)
	{
		if ((nowMs - geometrySentMs) < RESPONSE_TIMEOUT_MS)
		{
			return step;
		}
		if (!geometryInFlight->changeThreshold && geometryTries < MAX_TRIES)
		{
			geometryTries++;
			geometrySentMs = nowMs;
			step.send = geometryInFlight;
			step.retry = true;
			return step;
		}
		if (!geometryInFlight->changeThreshold)
		{
			step.abandoned = geometryInFlight;
			unansweredGeometryRequests.erase({ geometryInFlight->ddi, geometryInFlight->element });
		}
		geometryInFlight.reset();
	}
	if (!geometryQueue.empty())
	{
		geometryInFlight = geometryQueue.front();
		geometryQueue.pop_front();
		geometryTries = 1;
		geometrySentMs = nowMs;
		if (0 == geometryFirstAskedMs)
		{
			geometryFirstAskedMs = nowMs;
		}
		step.send = geometryInFlight;
	}
	return step;
}

bool ClientState::on_geometry_answer(std::uint16_t ddi, std::uint16_t element)
{
	if (geometryInFlight && geometryInFlight->ddi == ddi && geometryInFlight->element == element)
	{
		geometryInFlight.reset();
	}
	return unansweredGeometryRequests.erase({ ddi, element }) > 0;
}

std::size_t ClientState::get_unanswered_geometry_requests() const
{
	return unansweredGeometryRequests.size();
}

std::optional<std::int32_t> ClientState::set_geometry_value(std::uint16_t ddi, std::uint16_t element, std::int32_t value)
{
	std::optional<std::int32_t> previous;
	const auto key = std::make_pair(ddi, element);
	if (const auto found = geometryValues.find(key); found != geometryValues.end())
	{
		previous = found->second;
	}
	geometryValues[key] = value;
	return previous;
}

std::optional<std::int32_t> ClientState::get_geometry_value(std::uint16_t ddi, std::uint16_t element) const
{
	if (const auto found = geometryValues.find(std::make_pair(ddi, element)); found != geometryValues.end())
	{
		return found->second;
	}
	return std::nullopt;
}

bool ClientState::is_geometry_settled(std::uint32_t nowMs) const
{
	constexpr std::uint32_t MAX_WAIT_MS = 2000;
	return unansweredGeometryRequests.empty() || (0 != geometryFirstAskedMs && (nowMs - geometryFirstAskedMs) >= MAX_WAIT_MS);
}

std::int32_t ClientState::get_section_width_mm(std::uint8_t section) const
{
	return section < sectionWidthsMm.size() ? sectionWidthsMm[section] : 0;
}

void ClientState::apply_requested_section_width(std::uint8_t section, std::int32_t widthMm)
{
	const bool givenByDdop = section < sectionWidthsMm.size() && sectionWidthsMm[section] > 0 && 0 == sectionsWithRequestedWidth.count(section);
	if (section < numberOfSections && !givenByDdop)
	{
		set_section_width_mm(section, widthMm);
		sectionsWithRequestedWidth.insert(section);
	}
}

bool ClientState::are_measurement_commands_sent() const
{
	return areMeasurementCommandsSent;
}

void ClientState::mark_measurement_commands_sent()
{
	areMeasurementCommandsSent = true;
}

std::uint16_t ClientState::get_element_number_for_ddi(isobus::DataDescriptionIndex ddi) const
{
	auto it = ddiToElementNumber.find(ddi);
	if (it != ddiToElementNumber.end())
	{
		return it->second;
	}
	log() << "Cached element number not found for DDI " << static_cast<int>(ddi) << std::endl;
	return 0;
}

void ClientState::set_element_number_for_ddi(isobus::DataDescriptionIndex ddi, std::uint16_t elementNumber)
{
	ddiToElementNumber[ddi] = elementNumber;
}

bool ClientState::has_element_number_for_ddi(isobus::DataDescriptionIndex ddi) const
{
	return ddiToElementNumber.find(ddi) != ddiToElementNumber.end();
}

bool ClientState::is_element_or_parent_off(std::uint16_t elementNumber) const
{
	// Called per section from the heartbeat and the VT section map, so this only walks the cached
	// parent map; searching the pool here cost milliseconds per call on large pools (#100).
	return element_hierarchy::any_in_chain(elementParents, elementNumber, [this](std::uint16_t element) {
		bool elementWorkState;
		return try_get_element_work_state(element, elementWorkState) && !elementWorkState;
	});
}

void ClientState::build_element_hierarchy()
{
	elementParents = element_hierarchy::build_parent_map(pool);
}

const element_hierarchy::ParentMap &ClientState::get_element_parents() const
{
	return elementParents;
}

void ClientState::set_element_work_state(std::uint16_t elementNumber, bool isWorking)
{
	elementWorkStates[elementNumber] = isWorking;
}

bool ClientState::try_get_element_work_state(std::uint16_t elementNumber, bool &isWorking) const
{
	auto it = elementWorkStates.find(elementNumber);
	if (it != elementWorkStates.end())
	{
		isWorking = it->second;
		return true;
	}
	return false;
}

std::uint32_t ClientState::update_guidance_track_sequence(std::int32_t trackNumber, std::uint32_t referenceLineId)
{
	// A line switch can land on the same track index, so compare the reference line too.
	if ((trackNumber != lastSentTrackNumber) || (referenceLineId != lastSentReferenceLineId))
	{
		guidanceTrackSequenceNumber++;
		lastSentTrackNumber = trackNumber;
		lastSentReferenceLineId = referenceLineId;
	}
	return guidanceTrackSequenceNumber;
}

int ClientState::get_supported_track_control_levels() const
{
	return supportedTrackControlLevels;
}

void ClientState::set_supported_track_control_levels(int levels)
{
	supportedTrackControlLevels = levels;
}

std::optional<std::int32_t> ClientState::get_written_track_control_level() const
{
	return writtenTrackControlLevel;
}

void ClientState::set_written_track_control_level(std::int32_t level)
{
	writtenTrackControlLevel = level;
}

bool ClientState::are_track_control_ddis_mapped() const
{
	return trackControlDdisMapped;
}

void ClientState::mark_track_control_ddis_mapped()
{
	trackControlDdisMapped = true;
}

bool ClientState::is_track_negotiation_complete() const
{
	return trackNegotiationComplete;
}

void ClientState::set_track_negotiation_complete(bool complete)
{
	trackNegotiationComplete = complete;
}

void ClientState::set_condensed_owners(std::vector<section_layout::CondensedOwner> owners, std::uint16_t setpointBaseDdi)
{
	condensedOwners = std::move(owners);
	condensedSetpointBaseDdi = setpointBaseDdi;
}

const std::vector<section_layout::CondensedOwner> &ClientState::get_condensed_owners() const
{
	return condensedOwners;
}

bool ClientState::has_multiple_condensed_owners() const
{
	return condensedOwners.size() > 1;
}

std::uint16_t ClientState::get_condensed_setpoint_base_ddi() const
{
	return condensedSetpointBaseDdi;
}

void ClientState::set_condensed_reporters(std::vector<section_layout::CondensedOwner> reporters)
{
	condensedReporters = std::move(reporters);
}

bool ClientState::try_get_reported_section(std::uint16_t reportingElement, std::uint8_t localSection, std::uint8_t &section) const
{
	for (const auto &owner : condensedReporters.empty() ? condensedOwners : condensedReporters)
	{
		if ((owner.elementNumber == reportingElement) && (localSection < owner.count))
		{
			section = owner.firstSection + localSection;
			return true;
		}
	}
	return false;
}

void ClientState::set_element_section_control_state(std::uint16_t elementNumber, bool enabled)
{
	elementSectionControlStates[elementNumber] = enabled;
	bool anyEnabled = false;
	for (const auto &entry : elementSectionControlStates)
	{
		anyEnabled = anyEnabled || entry.second;
	}
	isSectionControlEnabled = anyEnabled;
}

void ClientState::add_section_control_state_element(std::uint16_t elementNumber)
{
	if (std::find(sectionControlStateElements.begin(), sectionControlStateElements.end(), elementNumber) == sectionControlStateElements.end())
	{
		sectionControlStateElements.push_back(elementNumber);
		// Until it reports, assume the boom is in the mode last commanded
		elementSectionControlStates.try_emplace(elementNumber, isSectionControlEnabled);
	}
}

const std::vector<std::uint16_t> &ClientState::get_section_control_state_elements() const
{
	return sectionControlStateElements;
}

void ClientState::set_section_elements(const std::vector<std::uint16_t> &elements)
{
	sectionElements = elements;
}

const std::vector<std::uint16_t> &ClientState::get_section_elements() const
{
	return sectionElements;
}

bool ClientState::set_section_geometry_value(std::uint16_t elementNumber, std::uint16_t ddi, std::int32_t value)
{
	for (std::size_t i = 0; (i < sectionElements.size()) && (i < sectionGeometry.size()); i++)
	{
		if (sectionElements[i] != elementNumber)
		{
			continue;
		}
		const bool isOffset = (ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::DeviceElementOffsetY));
		if (i < fixedSectionGeometry.size())
		{
			// A fixed value in the DDOP wins over an answer to a request
			const auto &fixed = fixedSectionGeometry[i];
			if (isOffset ? fixed.yOffset_mm.has_value() : fixed.width_mm.has_value())
			{
				return false;
			}
		}
		auto &geometry = sectionGeometry[i];
		std::optional<std::int32_t> &target = isOffset ? geometry.yOffset_mm : geometry.width_mm;
		if (target == value)
		{
			return false;
		}
		target = value;
		return true;
	}
	return false;
}

const std::vector<section_layout::SectionGeometry> &ClientState::get_section_geometry() const
{
	return sectionGeometry;
}

void ClientState::set_section_geometry(std::vector<section_layout::SectionGeometry> geometry)
{
	fixedSectionGeometry = geometry;
	sectionGeometry = std::move(geometry);
}

void ClientState::set_aog_section_map(const section_layout::AogSectionMap &map)
{
	aogSectionMap = map;
}

const section_layout::AogSectionMap &ClientState::get_aog_section_map() const
{
	return aogSectionMap;
}

void ClientState::set_proposed_aog_section_map(const section_layout::AogSectionMap &map)
{
	proposedAogSectionMap = map;
}

const section_layout::AogSectionMap &ClientState::get_proposed_aog_section_map() const
{
	return proposedAogSectionMap;
}

std::uint8_t ClientState::get_aog_section_for_section(std::uint8_t section) const
{
	return (section < aogSectionMap.aogSectionForSection.size()) ? aogSectionMap.aogSectionForSection[section] : section;
}

std::uint8_t ClientState::get_number_of_aog_sections() const
{
	return (aogSectionMap.aogSectionForSection.size() == numberOfSections) ? aogSectionMap.numberOfAogSections : numberOfSections;
}

bool ClientState::is_aog_section_on(std::uint8_t aogSection) const
{
	const bool mapped = (aogSectionMap.aogSectionsForSection.size() == numberOfSections) && (aogSectionMap.reportsToAog.size() == numberOfSections);
	for (std::uint8_t i = 0; i < numberOfSections; i++)
	{
		if (get_section_actual_state(i) != SectionState::ON)
		{
			continue;
		}
		if (!mapped)
		{
			if (i == aogSection)
			{
				return true;
			}
			continue;
		}
		// Only the narrowest sections over a strip report it (a covering section follows them, #136)
		const auto &covered = aogSectionMap.aogSectionsForSection[i];
		if (aogSectionMap.reportsToAog[i] && (std::find(covered.begin(), covered.end(), aogSection) != covered.end()))
		{
			return true;
		}
	}
	return false;
}

bool ClientState::is_section_demanded(std::uint8_t section, const std::vector<bool> &demand) const
{
	if ((aogSectionMap.aogSectionsForSection.size() != numberOfSections) || (section >= numberOfSections))
	{
		return (section < demand.size()) && demand[section];
	}
	for (const auto aogSection : aogSectionMap.aogSectionsForSection[section])
	{
		if ((aogSection < demand.size()) && demand[aogSection])
		{
			return true;
		}
	}
	return false;
}

std::vector<std::uint8_t> ClientState::get_aog_sections() const
{
	std::vector<std::uint8_t> result;
	for (std::uint8_t i = 0; i < numberOfSections; i++)
	{
		if (aogSectionMap.aogSectionsForSection.size() != numberOfSections)
		{
			result.push_back(i);
			continue;
		}
		for (const auto aogSection : aogSectionMap.aogSectionsForSection[i])
		{
			if (std::find(result.begin(), result.end(), aogSection) == result.end())
			{
				result.push_back(aogSection);
			}
		}
	}
	return result;
}

void ClientState::clear_rate_elements()
{
	rateElements.clear();
	rxGroups.clear();
	sourceGroups.clear();
	rateSubscriptions.clear();
	storedAbsentAssignments.clear();
	rateSubscribed = false;
	rateReported = false;
}

std::vector<RateSubscription> &ClientState::get_rate_subscriptions()
{
	return rateSubscriptions;
}

std::vector<RateSubscription> &ClientState::get_measurement_subscriptions()
{
	return measurementSubscriptions;
}

std::map<std::uint16_t, RxGroup> &ClientState::get_rx_groups()
{
	return rxGroups;
}

std::map<std::uint16_t, SourceGroup> &ClientState::get_source_groups()
{
	return sourceGroups;
}

const std::vector<RateElement> &ClientState::get_rate_elements() const
{
	return rateElements;
}

std::vector<RateElement> &ClientState::get_rate_elements_mutable()
{
	return rateElements;
}

void ClientState::store_rate_value(std::uint16_t elementNumber, std::uint16_t ddi, std::int32_t value, std::uint32_t nowMs)
{
	for (auto &element : rateElements)
	{
		if (element.actualDdi == ddi && element.elementNumber == elementNumber)
		{
			element.actualValue = value;
			element.actualMs = nowMs;
		}
		if (element.totalDdi == ddi && element.totalElement == elementNumber)
		{
			element.totalValue = value; // a parent's total is kept by every rate element under it
			element.totalMs = nowMs;
		}
		if (ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkingWidth) && element.hasWidth && element.widthElement == elementNumber)
		{
			element.widthValue = value; // a parent's width (the boom) is kept by every rate element under it
			element.widthMs = nowMs;
		}
		if (ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::TotalArea) && element.hasArea && element.areaElement == elementNumber)
		{
			element.areaValue = value;
			element.areaMs = nowMs;
		}
	}
}

void ClientState::set_section_width_mm(std::uint8_t section, std::int32_t widthMm)
{
	if (section < numberOfSections)
	{
		if (sectionWidthsMm.size() < numberOfSections)
		{
			sectionWidthsMm.resize(numberOfSections, 0);
		}
		sectionWidthsMm[section] = std::max<std::int32_t>(0, widthMm);
	}
}

std::int32_t ClientState::get_active_section_width_mm() const
{
	std::int64_t result = 0;
	for (std::uint8_t i = 0; i < numberOfSections && i < sectionWidthsMm.size(); i++)
	{
		if (get_section_actual_state(i) == SectionState::ON)
		{
			result += sectionWidthsMm[i];
		}
	}
	return static_cast<std::int32_t>(std::min<std::int64_t>(result, INT32_MAX));
}

void ClientState::add_fallback_area(std::int32_t widthMm, std::int32_t speedMmPerSecond, std::uint32_t nowMs)
{
	if (fallbackAreaMs != 0)
	{
		const std::uint32_t elapsedMs = nowMs - fallbackAreaMs;
		if (elapsedMs <= 5000 && widthMm > 0) // a long gap (no updates) counts nothing
		{
			fallbackAreaM2 += (static_cast<double>(widthMm) / 1000.0) * (std::abs(static_cast<double>(speedMmPerSecond)) / 1000.0) * (elapsedMs / 1000.0);
		}
	}
	fallbackAreaMs = std::max<std::uint32_t>(nowMs, 1);
}

std::int32_t ClientState::get_fallback_area_m2() const
{
	return static_cast<std::int32_t>(std::min<double>(fallbackAreaM2, INT32_MAX));
}

MyTCServer::MyTCServer(std::shared_ptr<isobus::InternalControlFunction> internalControlFunction,
                       isobus::TaskControllerServer::TaskControllerVersion version,
                       bool tcGeo) :
  TaskControllerServer(internalControlFunction,
                       1, // AOG limits to 1 boom
                       64, // AOG limits to 16 sections of unique width but can be 64 by using zones
                       64, // 64 channels for position based control
                       isobus::TaskControllerOptions()
                         .with_documentation() // We collect the task totals
                         .with_implement_section_control() // We support section control
                         .with_tc_geo_without_position_based_control(tcGeo), // the TC sends rate setpoints (RateController's map)
                       version)
{
}

void MyTCServer::initialize_without_language_interface()
{
	// The rest of TaskControllerServer::initialize(), so compare the two when the stack is updated
	auto *server = static_cast<isobus::TaskControllerServer *>(this);
	auto &network = isobus::CANNetworkManager::CANNetwork;
	network.add_any_control_function_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::ProcessData), store_rx_message, server);
	network.add_any_control_function_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::WorkingSetMaster), store_rx_message, server);
	initialized = true;
}

MyTCServer::~MyTCServer()
{
	if (staleClientDetectionStarted)
	{
		isobus::CANNetworkManager::CANNetwork.remove_any_control_function_parameter_group_number_callback(
		  static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::ProcessData), on_process_data_for_stale_check, this);
	}
}

void MyTCServer::start_stale_client_detection()
{
	if (!staleClientDetectionStarted)
	{
		isobus::CANNetworkManager::CANNetwork.add_any_control_function_parameter_group_number_callback(
		  static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::ProcessData), on_process_data_for_stale_check, this);
		staleClientDetectionStarted = true;
	}
}

void MyTCServer::on_process_data_for_stale_check(const isobus::CANMessage &message, void *parentPointer)
{
	// Runs on the CAN thread: only collect here, the active client list is checked on the update() thread
	auto server = static_cast<MyTCServer *>(parentPointer);
	if ((nullptr == server) ||
	    (isobus::CAN_DATA_LENGTH != message.get_data_length()) ||
	    (nullptr == message.get_source_control_function()) ||
	    (server->serverControlFunction != message.get_destination_control_function()))
	{
		return;
	}

	// A client sends these only once it considers itself connected
	const auto command = static_cast<ProcessDataCommands>(message.get_data()[0] & 0x0F);
	if ((ProcessDataCommands::ClientTask == command) ||
	    (ProcessDataCommands::Value == command) ||
	    (ProcessDataCommands::SetValueAndAcknowledge == command))
	{
		std::lock_guard<std::mutex> lock(server->staleCandidatesMutex);
		if (server->staleCandidates.end() == std::find(server->staleCandidates.begin(), server->staleCandidates.end(), message.get_source_control_function()))
		{
			server->staleCandidates.push_back(message.get_source_control_function());
		}
	}
}

std::vector<std::shared_ptr<isobus::ControlFunction>> MyTCServer::take_stale_client_candidates()
{
	std::vector<std::shared_ptr<isobus::ControlFunction>> candidates;
	std::lock_guard<std::mutex> lock(staleCandidatesMutex);
	candidates.swap(staleCandidates);
	return candidates;
}

std::vector<std::shared_ptr<isobus::ControlFunction>> MyTCServer::find_stale_clients(const std::vector<std::shared_ptr<isobus::ControlFunction>> &candidates)
{
	// The candidates were taken before update(), which has now processed everything that arrived before
	// them, so a client that just reconnected is already active
	std::vector<std::shared_ptr<isobus::ControlFunction>> staleClients;
	for (const auto &candidate : candidates)
	{
		if (candidate->get_address_valid() && (nullptr == get_active_client(candidate)))
		{
			staleClients.push_back(candidate);
		}
	}
	return staleClients;
}

void MyTCServer::clear_stale_clients()
{
	std::lock_guard<std::mutex> lock(staleCandidatesMutex);
	staleCandidates.clear();
}

void MyTCServer::discard_queued_messages()
{
#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
	const std::lock_guard<std::mutex> lock(messagesMutex);
#endif
	rxMessageQueue.clear();
}

bool MyTCServer::activate_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF, ObjectPoolActivationError &activationError, ObjectPoolErrorCodes &objectPoolError, std::uint16_t &parentObjectIDOfFaultyObject, std::uint16_t &faultyObjectID)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);

	// Default to "no error" / "no faulty object" up front, so every early-return path
	// below only needs to override what's actually wrong, per the meaning documented on
	// TaskControllerServer::activate_object_pool() in the base class.
	activationError = ObjectPoolActivationError::NoErrors;
	objectPoolError = ObjectPoolErrorCodes::NoErrors;
	parentObjectIDOfFaultyObject = isobus::NULL_OBJECT_ID;
	faultyObjectID = isobus::NULL_OBJECT_ID;

	log("TC Server") << "Client " << partnerCF->get_NAME().get_full_name() << " requesting object pool activation" << std::endl;
	// Safety check to make sure partnerCF has uploaded a DDOP
	if (uploadedPools.find(partnerCF) == uploadedPools.end())
	{
		// Not a DDOP content problem (there's no DDOP to have one) — this is a client
		// requesting activation without ever uploading, which isn't covered by a more
		// specific error code.
		activationError = ObjectPoolActivationError::AnyOtherError;
		return false;
	}

	// Initialize a new client state
	auto state = ClientState();
	// state.get_pool().set_task_controller_compatibility_level(get_active_client(partnerCF)->reportedVersion);
	state.get_pool().set_task_controller_compatibility_level(static_cast<std::uint8_t>(TaskControllerVersion::SecondEditionDraft));

	bool deserialized = false;
	std::vector<std::uint8_t> receivedPool;
	std::vector<std::size_t> receivedChunkSizes;
	while (!uploadedPools[partnerCF].empty())
	{
		auto binaryPool = uploadedPools[partnerCF].front();
		uploadedPools[partnerCF].pop_front();
		receivedPool.insert(receivedPool.end(), binaryPool.begin(), binaryPool.end());
		receivedChunkSizes.push_back(binaryPool.size());
		deserialized = state.get_pool().deserialize_binary_object_pool(binaryPool.data(), static_cast<std::uint32_t>(binaryPool.size()), partnerCF->get_NAME());
	}
	save_received_ddop(partnerCF->get_NAME().get_full_name(), receivedPool, receivedChunkSizes);
	if (deserialized)
	{
		log() << "Successfully deserialized device descriptor object pool." << std::endl;
		state.build_element_hierarchy();

		// Save to NVM
		std::shared_ptr<isobus::task_controller_object::DeviceObject> deviceObject;
		for (std::uint16_t i = 0; i < state.get_pool().size(); i++)
		{
			auto object = state.get_pool().get_object_by_index(i);
			if (object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::Device)
			{
				deviceObject = std::static_pointer_cast<isobus::task_controller_object::DeviceObject>(object);
				break;
			}
		}

		if (!deviceObject)
		{
			// A spec-compliant pool always has exactly one Device object at its root.
			// If it's missing — a malformed pool, or a multi-chunk transfer that didn't
			// concatenate correctly upstream — reject the activation instead of crashing
			// on the dereference below. There's no single faulty object ID to point at
			// here (the problem is an absence, not a bad object), so parent/faulty stay
			// NULL_OBJECT_ID.
			log("TC Server") << "Client " << partnerCF->get_NAME().get_full_name()
			                 << " activation REJECTED: deserialized pool (" << state.get_pool().size()
			                 << " objects) has no Device object." << std::endl;
			activationError = ObjectPoolActivationError::ThereAreErrorsInTheDDOP;
			objectPoolError = ObjectPoolErrorCodes::UnknownObjectReference;
			return false;
		}

		auto labelBytes = deviceObject->get_localization_label();
		std::string label(reinterpret_cast<const char *>(labelBytes.data()), labelBytes.size());
		// trim at first non-printable character (control chars, DEL, etc.)
		auto it = std::find_if(label.begin(), label.end(), [](unsigned char c) { return c < 0x20 || c >= 0x7F; });
		label.erase(it, label.end());

		auto fileName = std::to_string(partnerCF->get_NAME().get_full_name()) + "/" + sanitize_filename(label) + ".ddop";
		std::vector<std::uint8_t> binaryPool;
		if (state.get_pool().generate_binary_object_pool(binaryPool))
		{
			std::ofstream outFile(Settings::get_filename_path(fileName), std::ios::binary);
			if (outFile.is_open())
			{
				outFile.write(reinterpret_cast<const char *>(binaryPool.data()), binaryPool.size());
				outFile.close();
				log() << "Saved DDOP to file: " << fileName << std::endl;
			}
			else
			{
				log() << "Unable to save DDOP to NVM. (Failed to open file) file: " << fileName << std::endl;
			}
		}
		else
		{
			log() << "Unable to save DDOP to NVM. (Failed to generate binary object pool)" << std::endl;
		}

		auto implement = isobus::DeviceDescriptorObjectPoolHelper::get_implement_geometry(state.get_pool());
		std::uint8_t numberOfSections = 0;

		// Build a flat list of section element numbers in the same order as the geometry enumeration
		std::vector<std::uint16_t> sectionElementNumbers;

		// One row per section, in the same order as sectionElementNumbers (the row index is AOG's section index)
		struct GeometryRow
		{
			std::uint16_t elementNumber;
			std::uint16_t boomElement;
			std::string subBoomElement; // "-" for sections attached directly to a boom
			isobus::DeviceDescriptorObjectPoolHelper::Section section;
		};
		std::vector<GeometryRow> geometryRows;

		for (const auto &boom : implement.booms)
		{
			for (const auto &subBoom : boom.subBooms)
			{
				for (const auto &section : subBoom.sections)
				{
					numberOfSections++;
					sectionElementNumbers.push_back(section.elementNumber);
					geometryRows.push_back({ section.elementNumber, boom.elementNumber, std::to_string(subBoom.elementNumber), section });
				}
			}
			for (const auto &section : boom.sections)
			{
				numberOfSections++;
				sectionElementNumbers.push_back(section.elementNumber);
				geometryRows.push_back({ section.elementNumber, boom.elementNumber, "-", section });
			}
		}

		// Values missing from the DDOP are shown as "-" rather than a misleading 0
		auto mm = [](const isobus::DeviceDescriptorObjectPoolHelper::ObjectPoolValue &value) {
			return value.exists() ? std::to_string(value.get()) : std::string("-");
		};
		log() << "Implement geometry: " << implement.booms.size() << " boom(s), " << static_cast<int>(numberOfSections) << " section(s)" << std::endl;
		if (!geometryRows.empty())
		{
			auto printRow = [](const std::string &idx, const std::string &element, const std::string &boom, const std::string &subBoom, const std::string &x, const std::string &y, const std::string &z, const std::string &width) {
				log() << std::right << std::setw(4) << idx << "  " << std::setw(7) << element << "  " << std::setw(4) << boom << "  " << std::setw(7) << subBoom
				      << "  " << std::setw(7) << x << "  " << std::setw(7) << y << "  " << std::setw(7) << z << "  " << std::setw(10) << width << std::endl;
			};
			printRow("Idx", "Element", "Boom", "SubBoom", "X (mm)", "Y (mm)", "Z (mm)", "Width (mm)");
			printRow("----", "-------", "----", "-------", "-------", "-------", "-------", "----------");
			for (std::size_t i = 0; i < geometryRows.size(); i++)
			{
				const auto &row = geometryRows[i];
				printRow(std::to_string(i), std::to_string(row.elementNumber), std::to_string(row.boomElement), row.subBoomElement, mm(row.section.xOffset_mm), mm(row.section.yOffset_mm), mm(row.section.zOffset_mm), mm(row.section.width_mm));
			}
		}
		state.set_number_of_sections(numberOfSections);

		// Map each section index to its element number from the geometry
		for (std::uint8_t i = 0; i < numberOfSections && i < sectionElementNumbers.size(); i++)
		{
			state.set_element_number_for_section(i, sectionElementNumbers[i]);
			// the DDOP width (DDI 68), for the working width of an implement without DDI 67 (see PROTOCOL.md "Width and area")
			if (i < geometryRows.size() && geometryRows[i].section.width_mm.exists())
			{
				state.set_section_width_mm(i, geometryRows[i].section.width_mm.get());
			}
		}
		state.set_section_elements(sectionElementNumbers);

		// Lateral geometry the DDOP gives as fixed values; the rest is requested after activation
		std::vector<section_layout::SectionGeometry> geometry(numberOfSections);
		for (std::size_t i = 0; (i < geometryRows.size()) && (i < geometry.size()); i++)
		{
			const auto &section = geometryRows[i].section;
			if (section.yOffset_mm.exists())
			{
				geometry[i].yOffset_mm = section.yOffset_mm.get();
			}
			if (section.width_mm.exists())
			{
				geometry[i].width_mm = section.width_mm.get();
			}
		}
		state.set_section_geometry(geometry);

		// Scan the DDOP to determine which section control method the device supports
		bool hasCondensedSetpoint = false; // Modern: DDI 290+ (paired with DDI 289 for global work state)
		bool hasSettableCondensedActual = false; // Old: DDI 161+ settable
		bool hasSettableActualWorkState = false; // Oldest: DDI 141 per-element settable

		for (std::uint32_t i = 0; i < state.get_pool().size(); i++)
		{
			auto object = state.get_pool().get_object_by_index(i);
			if (object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceProcessData)
			{
				auto processDataObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(object);
				auto ddi = processDataObject->get_ddi();

				if (ddi >= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointCondensedWorkState1_16) &&
				    ddi <= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointCondensedWorkState241_256))
				{
					hasCondensedSetpoint = true;
				}
				if (ddi >= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState1_16) &&
				    ddi <= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState241_256) &&
				    processDataObject->has_property(isobus::task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable))
				{
					hasSettableCondensedActual = true;
				}
				if (ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkState) &&
				    processDataObject->has_property(isobus::task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable))
				{
					hasSettableActualWorkState = true;
				}
			}
		}

		// Announce and configure the section control method (hierarchy: Modern > Old > Oldest)
		if (0 == numberOfSections)
		{
			// e.g. a tractor ECU describing hitch or GNSS geometry: nothing to control, nothing wrong,
			// even if it declares section control DDIs
			log("TC Server") << "Non-section client: the DDOP has no section elements, section control not applicable." << std::endl;
		}
		else if (hasCondensedSetpoint)
		{
			// Modern: condensed setpoint DDI 290+ (always paired with DDI 289 for global work state)
			log("TC Server") << "Attempting Section Control via: DDI 290 (SetpointCondensedWorkState) + DDI 289 (SetpointWorkState)"
			                 << " for " << static_cast<int>(numberOfSections) << " sections." << std::endl;
		}
		else if (hasSettableCondensedActual)
		{
			// Old: settable condensed actual DDI 161+
			log("TC Server") << "Attempting Section Control via: DDI 161 (ActualCondensedWorkState, settable)"
			                 << " for " << static_cast<int>(numberOfSections) << " sections." << std::endl;
		}
		else if (hasSettableActualWorkState)
		{
			// Oldest: per-element settable DDI 141
			state.set_uses_per_element_control(true);
			state.set_per_element_setpoint_ddi(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkState));
			log("TC Server") << "Attempting Section Control via: DDI 141 (ActualWorkState, settable per-element)"
			                 << " for " << static_cast<int>(numberOfSections) << " sections." << std::endl;
			for (std::uint8_t i = 0; i < numberOfSections; i++)
			{
				log() << "  Section " << static_cast<int>(i) << " -> element " << sectionElementNumbers[i] << std::endl;
			}
		}
		else
		{
			log("TC Server") << "WARNING: No supported section control method detected! "
			                 << "Device has no DDI 290, 161 (settable), or 141 (settable)." << std::endl;
		}

		// Several booms that each carry their own condensed DDIs (e.g. one Function per product) number their
		// sections from 1 each; give every one of them its own setpoint and DDI 160.
		if (hasCondensedSetpoint || hasSettableCondensedActual)
		{
			const auto firstDdi = static_cast<std::uint16_t>(hasCondensedSetpoint ? isobus::DataDescriptionIndex::SetpointCondensedWorkState1_16 : isobus::DataDescriptionIndex::ActualCondensedWorkState1_16);
			const auto lastDdi = static_cast<std::uint16_t>(hasCondensedSetpoint ? isobus::DataDescriptionIndex::SetpointCondensedWorkState241_256 : isobus::DataDescriptionIndex::ActualCondensedWorkState241_256);
			// DDI 161 is only a command target where it is settable; a read-only one just reports
			const auto parents = element_hierarchy::build_parent_map(state.get_pool());
			auto owners = section_layout::resolve_condensed_owners(state.get_pool(), parents, sectionElementNumbers, firstDdi, lastDdi, !hasCondensedSetpoint);
			state.set_condensed_reporters(section_layout::resolve_condensed_owners(state.get_pool(), parents, sectionElementNumbers, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState1_16), static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState241_256)));
			// A boom with its own DDI 289 gets its own work state; otherwise only the element DDI 289 maps to gets one
			for (auto &owner : owners)
			{
				for (std::uint16_t i = 0; i < state.get_pool().size(); i++)
				{
					auto object = state.get_pool().get_object_by_index(i);
					if (object && (object->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceElement))
					{
						const auto element = std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(object);
						if (element->get_element_number() == owner.elementNumber)
						{
							const auto workState = static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointWorkState);
							owner.hasSetpointWorkState = section_layout::element_links_ddi(state.get_pool(), *element, workState, workState, true);
							break;
						}
					}
				}
			}
			if (owners.size() > 1)
			{
				log("TC Server") << "Sections are split over " << owners.size() << " elements with their own condensed DDIs:" << std::endl;
				for (const auto &owner : owners)
				{
					log() << "  Element " << owner.elementNumber << ": sections " << (owner.firstSection + 1) << "-" << (owner.firstSection + owner.count)
					      << (owner.hasSetpointWorkState ? ", own DDI 289" : "") << std::endl;
				}
			}
			state.set_condensed_owners(std::move(owners), firstDdi);
		}
	}
	else
	{
		log() << "Failed to deserialize device descriptor object pool." << std::endl;
		activationError = ObjectPoolActivationError::ThereAreErrorsInTheDDOP;
		objectPoolError = ObjectPoolErrorCodes::AnyOtherError;
		return false;
	}

	clients[partnerCF] = state;
	taskTotals.client_connected(partnerCF->get_NAME().get_full_name(), clients[partnerCF].get_pool());
	log("TC Server") << "Client " << partnerCF->get_NAME().get_full_name() << " registered successfully with "
	                 << static_cast<int>(state.get_number_of_sections()) << " sections." << std::endl;
	update_aog_section_maps();
	return true;
}

bool MyTCServer::change_designator(std::shared_ptr<isobus::ControlFunction>, std::uint16_t, const std::vector<std::uint8_t> &)
{
	return true;
}

bool MyTCServer::deactivate_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	taskTotals.client_left(partnerCF->get_NAME().get_full_name());
	if (clients.erase(partnerCF) > 0)
	{
		match_rate_elements_after_client_change(); // an Auto element held back by this implement's may resolve now
		update_aog_section_maps(); // the strips may change without this implement
	}
	uploadedPools.erase(partnerCF);
	return true;
}

bool MyTCServer::delete_device_descriptor_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF, ObjectPoolDeletionErrors &)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	taskTotals.client_left(partnerCF->get_NAME().get_full_name());
	if (clients.erase(partnerCF) > 0)
	{
		match_rate_elements_after_client_change();
		update_aog_section_maps(); // the strips may change without this implement
	}
	uploadedPools.erase(partnerCF);
	return true;
}

bool MyTCServer::get_is_stored_device_descriptor_object_pool_by_structure_label(std::shared_ptr<isobus::ControlFunction>, const std::vector<std::uint8_t> &, const std::vector<std::uint8_t> &)
{
	clientConnected = true; // every client asks this, but not every one answers our version request
	return false;
}

bool MyTCServer::get_is_stored_device_descriptor_object_pool_by_localization_label(std::shared_ptr<isobus::ControlFunction>, const std::array<std::uint8_t, 7> &)
{
	return false;
}

bool MyTCServer::get_is_enough_memory_available(std::uint32_t numberBytesRequired)
{
	return numberBytesRequired <= MAX_POOL_BYTES;
}

void MyTCServer::identify_task_controller(std::uint8_t tcNumber)
{
	// ISO 11783-10 B.5.4/B.5.5: Identify Task Controller message
	// When this is called, the TC shall display its TC number for 3 seconds
	// TC Number = Function Instance + 1 (range 1-32)
	//
	// Since this is a console application without GUI, we log to console
	// In a GUI application, this would display the TC number visually
	log() << "========================================" << std::endl;
	log() << "=== TC NUMBER " << static_cast<int>(tcNumber) << " IDENTIFIED ===" << std::endl;
	log() << "========================================" << std::endl;
}

void MyTCServer::on_client_timeout(std::shared_ptr<isobus::ControlFunction> partner)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	log("TC Server") << "Client " << partner->get_NAME().get_full_name() << " has timed out!" << std::endl;
	taskTotals.client_left(partner->get_NAME().get_full_name());
	if (clients.erase(partner) > 0)
	{
		match_rate_elements_after_client_change();
		update_aog_section_maps(); // the strips may change without this implement
	}
	uploadedPools.erase(partner);
}

void MyTCServer::on_client_version_received(std::shared_ptr<isobus::ControlFunction> clientControlFunction, std::uint8_t version)
{
	log("TC Server") << "Client " << clientControlFunction->get_NAME().get_full_name()
	                 << " reported TC version " << static_cast<int>(version) << std::endl;
	clientConnected = true;
}

static bool is_geometry_ddi(std::uint16_t ddi);

std::shared_ptr<isobus::task_controller_object::DeviceElementObject> boom_of_section(isobus::DeviceDescriptorObjectPool &pool,
                                                                                     std::shared_ptr<isobus::task_controller_object::DeviceElementObject> section)
{
	using isobus::task_controller_object::DeviceElementObject;
	auto current = section;
	for (int depth = 0; current && depth < 8; depth++)
	{
		const auto parent = std::dynamic_pointer_cast<DeviceElementObject>(pool.get_object_by_id(current->get_parent_object()));
		if (!parent || parent == current)
		{
			return nullptr;
		}
		if (DeviceElementObject::Type::Device == parent->get_type())
		{
			return (current == section) ? parent : current;
		}
		current = parent;
	}
	return nullptr;
}

void MyTCServer::on_process_data_acknowledge(std::shared_ptr<isobus::ControlFunction> partner,
                                             std::uint16_t dataDescriptionIndex,
                                             std::uint16_t elementNumber,
                                             std::uint8_t errorCodesFromClient,
                                             ProcessDataCommands processDataCommand)
{
	// This callback lets you know when a client sends a process data acknowledge (PDACK) message to you
	log() << "Received process data acknowledge from client " << int(partner->get_address()) << " for DDI " << dataDescriptionIndex << " element " << elementNumber << " with error codes " << std::bitset<8>(errorCodesFromClient) << " and command " << static_cast<int>(processDataCommand) << std::endl;
	if (is_geometry_ddi(dataDescriptionIndex))
	{
		// A refused request, or a measurement command taken or refused: either way the next one may go
		std::lock_guard<std::recursive_mutex> lock(clientsMutex);
		if (const auto found = clients.find(partner); found != clients.end())
		{
			found->second.on_geometry_answer(dataDescriptionIndex, elementNumber);
		}
	}
}

std::int32_t read_geometry_value(std::uint16_t ddi, std::int32_t value)
{
	const bool offset = (ddi >= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::DeviceElementOffsetX)) &&
	  (ddi <= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::DeviceElementOffsetZ));
	return (offset && value >= 0x8000 && value <= 0xFFFF) ? static_cast<std::int16_t>(value) : value;
}

// Geometry DDIs that some implements keep as process data instead of a property, so only a request shows them
static bool is_geometry_ddi(std::uint16_t ddi)
{
	switch (static_cast<isobus::DataDescriptionIndex>(ddi))
	{
		case isobus::DataDescriptionIndex::ActualWorkingWidth:
		case isobus::DataDescriptionIndex::DefaultWorkingWidth:
		case isobus::DataDescriptionIndex::MinimumWorkingWidth:
		case isobus::DataDescriptionIndex::MaximumWorkingWidth:
		case isobus::DataDescriptionIndex::DeviceElementOffsetX:
		case isobus::DataDescriptionIndex::DeviceElementOffsetY:
		case isobus::DataDescriptionIndex::DeviceElementOffsetZ:
		case isobus::DataDescriptionIndex::ConnectorType:
			return true;
		default:
			return false;
	}
}

void MyTCServer::request_geometry_values(std::shared_ptr<isobus::ControlFunction> client, ClientState &state)
{
	// Asks every element once for the geometry DDIs its DDOP lists as process data; on_value_command() logs and
	// keeps the answers. A process data object can be a child of several elements, so the elements' child lists
	// are walked rather than looking for one owner per object. The values come first, the change thresholds after.
	auto &pool = state.get_pool();
	std::set<std::pair<std::uint16_t, std::uint16_t>> asked;
	std::vector<GeometryCommand> requests;
	std::vector<GeometryCommand> changeThresholds;
	for (std::uint32_t i = 0; i < pool.size(); i++)
	{
		auto element = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(pool.get_object_by_index(i));
		if (!element)
		{
			continue;
		}
		for (const std::uint16_t childId : element->get_child_object_ids())
		{
			auto data = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(pool.get_object_by_id(childId));
			if (!data || !is_geometry_ddi(data->get_ddi()) || !asked.insert({ data->get_ddi(), element->get_element_number() }).second)
			{
				continue;
			}
			requests.push_back({ data->get_ddi(), element->get_element_number(), false });
			// Follow the values that can change while working, e.g. the actual width of a plough with adjustable furrows
			if (data->has_trigger_method(isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::OnChange))
			{
				changeThresholds.push_back({ data->get_ddi(), element->get_element_number(), true });
			}
		}
	}
	// The widths first: the connect message waits at most 2 s, and a spreader's 62 answers can take longer
	const auto rank = [](std::uint16_t ddi) {
		switch (static_cast<isobus::DataDescriptionIndex>(ddi))
		{
			case isobus::DataDescriptionIndex::ActualWorkingWidth:
			case isobus::DataDescriptionIndex::DefaultWorkingWidth:
				return 0;
			case isobus::DataDescriptionIndex::MinimumWorkingWidth:
			case isobus::DataDescriptionIndex::MaximumWorkingWidth:
				return 1;
			default:
				return 2;
		}
	};
	std::stable_sort(requests.begin(), requests.end(), [&rank](const GeometryCommand &a, const GeometryCommand &b) { return rank(a.ddi) < rank(b.ddi); });
	for (const auto &command : requests)
	{
		state.queue_geometry_command(command);
	}
	for (const auto &command : changeThresholds)
	{
		state.queue_geometry_command(command);
	}
	if (!asked.empty())
	{
		log("Geometry") << "Client " << static_cast<int>(client->get_address()) << ": asking for " << asked.size() << " geometry values (DDI 67-70, 134-136, 157) one at a time, "
		                << changeThresholds.size() << " of them on change" << std::endl;
	}
	send_geometry_values(client, state);
}

void MyTCServer::send_geometry_values(std::shared_ptr<isobus::ControlFunction> client, ClientState &state)
{
	if (!client)
	{
		return;
	}
	const GeometryStep step = state.next_geometry_command(isobus::SystemTiming::get_timestamp_ms());
	if (step.abandoned)
	{
		log("Geometry") << "Client " << static_cast<int>(client->get_address()) << ", element " << step.abandoned->element << ": no answer for DDI " << step.abandoned->ddi << " after 3 tries" << std::endl;
	}
	if (!step.send)
	{
		return;
	}
	if (step.retry)
	{
		log("Geometry") << "Client " << static_cast<int>(client->get_address()) << ", element " << step.send->element << ": no answer for DDI " << step.send->ddi << " in 1.25 s, asking again" << std::endl;
	}
	if (step.send->changeThreshold)
	{
		send_change_threshold_measurement_command(client, step.send->ddi, step.send->element, 1);
	}
	else
	{
		send_request_value(client, step.send->ddi, step.send->element);
	}
}

// Feeds a geometry answer into the lateral position used to group overlapping sections: the Y offset, and the
// width in the order actual, maximum, default. True if a section's position changed.
static bool update_section_lateral_geometry(ClientState &state, std::uint16_t ddi, std::uint16_t elementNumber)
{
	using isobus::DataDescriptionIndex;
	if (ddi == static_cast<std::uint16_t>(DataDescriptionIndex::DeviceElementOffsetY))
	{
		const auto value = state.get_geometry_value(ddi, elementNumber);
		return value && state.set_section_geometry_value(elementNumber, ddi, *value);
	}
	if ((ddi != static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth)) && (ddi != static_cast<std::uint16_t>(DataDescriptionIndex::MaximumWorkingWidth)) &&
	    (ddi != static_cast<std::uint16_t>(DataDescriptionIndex::DefaultWorkingWidth)))
	{
		return false;
	}
	for (const auto widthDdi : { DataDescriptionIndex::ActualWorkingWidth, DataDescriptionIndex::MaximumWorkingWidth, DataDescriptionIndex::DefaultWorkingWidth })
	{
		if (const auto width = state.get_geometry_value(static_cast<std::uint16_t>(widthDdi), elementNumber))
		{
			return state.set_section_geometry_value(elementNumber, static_cast<std::uint16_t>(DataDescriptionIndex::ActualWorkingWidth), *width);
		}
	}
	return false;
}

bool MyTCServer::on_value_command(std::shared_ptr<isobus::ControlFunction> partner,
                                  std::uint16_t dataDescriptionIndex,
                                  std::uint16_t elementNumber,
                                  std::int32_t processDataValue,
                                  std::uint8_t &errorCodes)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	if (const auto found = clients.find(partner); found != clients.end() && is_geometry_ddi(dataDescriptionIndex))
	{
		auto &state = found->second;
		const bool asked = state.on_geometry_answer(dataDescriptionIndex, elementNumber);
		const std::int32_t value = read_geometry_value(dataDescriptionIndex, processDataValue);
		const auto previous = state.set_geometry_value(dataDescriptionIndex, elementNumber, value);
		if (asked || (previous && *previous != value))
		{
			const std::string read = (value != processDataValue) ? " (read as " + std::to_string(value) + ": 16 bits without the sign)" : "";
			const std::string was = (previous && *previous != value) ? " (was " + std::to_string(*previous) + ")" : "";
			log("Geometry") << "Client " << static_cast<int>(partner->get_address()) << ", element " << elementNumber << ": DDI " << dataDescriptionIndex << " (" << isobus::DataDictionary::get_entry(dataDescriptionIndex).to_string() << ") = " << processDataValue << read << was << std::endl;
		}
		std::uint8_t section = 0;
		if (dataDescriptionIndex == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkingWidth) && state.try_get_section_for_element(elementNumber, section))
		{
			state.apply_requested_section_width(section, value);
		}
		if (update_section_lateral_geometry(state, dataDescriptionIndex, elementNumber))
		{
			update_aog_section_maps();
		}
	}
	switch (dataDescriptionIndex)
	{
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState1_16):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState17_32):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState33_48):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState49_64):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState65_80):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState81_96):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState97_112):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState113_128):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState129_144):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState145_160):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState161_176):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState177_192):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState193_208):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState209_224):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState225_240):
		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState241_256):
		{
			std::uint8_t sectionIndexOffset = NUMBER_SECTIONS_PER_CONDENSED_MESSAGE * static_cast<std::uint8_t>(dataDescriptionIndex - static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState1_16));

			if (clients[partner].has_multiple_condensed_owners())
			{
				// Sections are numbered within the reporting element
				for (std::uint_fast8_t i = 0; i < NUMBER_SECTIONS_PER_CONDENSED_MESSAGE; i++)
				{
					std::uint8_t section;
					if (clients[partner].try_get_reported_section(elementNumber, static_cast<std::uint8_t>(sectionIndexOffset + i), section))
					{
						clients[partner].set_section_actual_state(section, ((processDataValue >> (2 * i)) & 0x03));
					}
				}
				break;
			}

			for (std::uint_fast8_t i = 0; i < NUMBER_SECTIONS_PER_CONDENSED_MESSAGE; i++)
			{
				std::uint8_t sectionState = ((processDataValue >> (2 * i)) & 0x03);
				clients[partner].set_section_actual_state(i + sectionIndexOffset, sectionState);
				clients[partner].note_section_reported_by(i + sectionIndexOffset, elementNumber);
			}
		}
		break;

		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SectionControlState):
		{
			if (clients[partner].has_multiple_condensed_owners())
			{
				clients[partner].set_element_section_control_state(elementNumber, processDataValue == 1);
			}
			else
			{
				clients[partner].set_section_control_enabled(processDataValue == 1);
			}
		}
		break;

		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkState):
		{
			// Store the work state per element (used for parent-off checks)
			clients[partner].set_element_work_state(elementNumber, processDataValue == 1);

			// For legacy per-element devices only: propagate to section actual states
			// so the heartbeat (PGN 0xF0) can report them to AOG.
			// Modern implements may report both DDI 141 and condensed DDIs (161/290)
			// on the same element — only overwrite section states when per-element
			// control is the active section control method.
			if (clients[partner].uses_per_element_control())
			{
				std::uint8_t sectionIndex;
				if (clients[partner].try_get_section_for_element(elementNumber, sectionIndex))
				{
					clients[partner].set_section_actual_state(sectionIndex, (processDataValue == 1) ? SectionState::ON : SectionState::OFF);
				}
			}
		}
		break;

		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SupportedTrackControlLevels):
		{
			// DDI 505 is a BITMASK: bit 0 = Level 1, bit 1 = Level 2, bit 2 = Level 3, so a value
			// of 3 means Level 1 and 2 are supported (not "Level 3"). DDI 506, which the TC writes
			// in answer, is an ENUM instead: 0 = no common level, 1 = Level 1, 2 = Level 2, 3 = Level 3.
			log("TC") << "Implement reports supported track control levels=" << processDataValue
			          << " (L1=" << ((processDataValue & static_cast<int>(TrackControlLevel::Level1)) ? "yes" : "no")
			          << " L2=" << ((processDataValue & static_cast<int>(TrackControlLevel::Level2)) ? "yes" : "no")
			          << " L3=" << ((processDataValue & static_cast<int>(TrackControlLevel::Level3)) ? "yes" : "no") << ")" << std::endl;
			auto &state = clients[partner];
			state.set_supported_track_control_levels(processDataValue);

			// Only Level 1 is implemented, so ask for it whenever the implement supports it, even if it
			// also advertises Level 2 or 3. DDI 505 can change while connected, so write DDI 506 again
			// whenever the answer changes; the negotiation is open until the implement echoes the new level.
			const std::int32_t requestedLevel = (processDataValue & static_cast<int>(TrackControlLevel::Level1)) ? 1 : 0;
			if ((state.get_written_track_control_level() != requestedLevel) &&
			    state.has_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointTrackControlLevel))
			{
				send_set_value(partner,
				               static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointTrackControlLevel),
				               state.get_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointTrackControlLevel),
				               requestedLevel);
				state.set_written_track_control_level(requestedLevel);
				state.set_track_negotiation_complete(false);
				log("TC") << "Wrote track control level " << requestedLevel << std::endl;
			}
		}
		break;

		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointTrackControlLevel):
		{
			// The implement's echo of the level we wrote completes the negotiation. An echo of an
			// earlier write, crossing a newer one, does not.
			auto &state = clients[partner];
			const bool agreed = (processDataValue == 1) && (state.get_written_track_control_level() == 1);
			log("TC") << "Implement confirmed track control level " << processDataValue
			          << (agreed ? " — negotiation complete" : " — no common level") << std::endl;
			const bool newlyAgreed = agreed && !state.is_track_negotiation_complete();
			state.set_track_negotiation_complete(agreed);

			// DDI 160 may have gone out before the negotiation completed, so send this implement's state now,
			// off as well: the one DDI 160 gave it, which follows sectionControlOnConnect, and not AOG's Auto.
			// After Level 1 went away and came back the implement may still hold an earlier 515 = 1.
			if (newlyAgreed)
			{
				apply_track_control_state(partner, state, state.is_section_control_enabled());
			}
		}
		break;

		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::TrackControlState):
		{
			log("TC") << "Implement reports track control state=" << processDataValue << std::endl;
		}
		break;
	}

	// prescription control state / mode and default rates of the rate elements
	on_rx_value(partner, clients[partner], dataDescriptionIndex, elementNumber, processDataValue);

	// actual rates and totals of the rate elements, for RateController (PGN 0xF5)
	clients[partner].store_rate_value(elementNumber, dataDescriptionIndex, processDataValue, std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1));

	taskTotals.on_value(partner->get_NAME().get_full_name(), elementNumber, dataDescriptionIndex, processDataValue);

	return true;
}

bool MyTCServer::store_device_descriptor_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF, const std::vector<std::uint8_t> &binaryPool, bool appendToPool)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	log("TC Server") << "Client " << partnerCF->get_NAME().get_full_name() << " requesting object pool transfer of " << binaryPool.size() << " bytes" << std::endl;
	auto &chunks = uploadedPools[partnerCF];
	const std::size_t queuedBytes = std::accumulate(chunks.begin(), chunks.end(), binaryPool.size(), [](std::size_t sum, const auto &chunk) { return sum + chunk.size(); });
	if (queuedBytes > MAX_POOL_BYTES)
	{
		log("TC Server") << "Client " << partnerCF->get_NAME().get_full_name() << " uploaded more than " << MAX_POOL_BYTES << " bytes without activating, dropping its upload" << std::endl;
		uploadedPools.erase(partnerCF);
		return false;
	}
	chunks.push_back(binaryPool);
	return true;
}

std::map<std::shared_ptr<isobus::ControlFunction>, ClientState> MyTCServer::get_clients()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return clients; // copy, taken while locked — see the declaration's comment
}

void MyTCServer::map_track_control_ddis(std::shared_ptr<isobus::ControlFunction> client, ClientState &state)
{
	// Unlike the guidance data, the implement reports these (supported levels, the echo of the level
	// we write, its control state), so subscribe to them.
	for (std::uint32_t i = 0; i < state.get_pool().size(); i++)
	{
		auto object = state.get_pool().get_object_by_index(i);
		if (!object || object->get_object_type() != isobus::task_controller_object::ObjectTypes::DeviceProcessData)
		{
			continue;
		}

		auto processDataObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(object);
		if (!processDataObject || !is_track_control_ddi(processDataObject->get_ddi()))
		{
			continue;
		}

		std::uint16_t elementNumber = 0;
		if (!find_owning_element_number(state.get_pool(), *processDataObject, elementNumber))
		{
			continue;
		}

		const auto ddi = processDataObject->get_ddi();
		const auto &entry = isobus::DataDictionary::get_entry(ddi);
		state.set_element_number_for_ddi(static_cast<isobus::DataDescriptionIndex>(ddi), elementNumber);
		if (processDataObject->has_trigger_method(isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::OnChange))
		{
			send_subscription(client, state.get_measurement_subscriptions().emplace_back(RateSubscription{ ddi, elementNumber, 0 }));
			log() << "Subscribed (OnChange) to DDI " << ddi << " (" << entry.to_string() << ") for element " << elementNumber << std::endl;
		}
		else
		{
			log() << "Mapped (no OnChange) DDI " << ddi << " (" << entry.to_string() << ") to element " << elementNumber << std::endl;
		}
	}
}

void MyTCServer::request_measurement_commands()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	resend_measurements_after_totals_change();
	for (auto &client : clients)
	{
		send_geometry_values(client.first, client.second);
	}
	for (auto &client : clients)
	{
		// Skip clients with 0 sections (e.g. tractors) - sending measurement commands to a tractor ECU can cause unexpected behavior
		if (!client.second.are_measurement_commands_sent() && client.second.get_number_of_sections() > 0)
		{
			// Find all actual (condensed) work state DDIs and request them to trigger "On Change" and "Time Interval"
			for (std::uint32_t i = 0; i < client.second.get_pool().size(); i++)
			{
				auto object = client.second.get_pool().get_object_by_index(i);
				if (object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceProcessData)
				{
					auto processDataObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(object);
					if (processDataObject->get_ddi() == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkState) ||
					    (processDataObject->get_ddi() >= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState1_16) &&
					     processDataObject->get_ddi() <= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState241_256)) ||
					    (processDataObject->get_ddi() >= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::CondensedSectionOverrideState1_16) &&
					     processDataObject->get_ddi() <= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::CondensedSectionOverrideState241_256)))
					{
						// Loop over all objects to find the elements that are the parents of the actual condensed work state objects
						for (std::uint32_t j = 0; j < client.second.get_pool().size(); j++)
						{
							auto parentObject = client.second.get_pool().get_object_by_index(j);
							if (parentObject && parentObject->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceElement)
							{
								auto elementObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(parentObject);
								for (std::uint16_t elementObjectChild : elementObject->get_child_object_ids())
								{
									if (elementObjectChild == processDataObject->get_object_id())
									{
										// TODO: This is a bit of a hack, but it works for now
										client.second.set_element_number_for_ddi(static_cast<isobus::DataDescriptionIndex>(processDataObject->get_ddi()), elementObject->get_element_number());
										const auto &entryB = isobus::DataDictionary::get_entry(processDataObject->get_ddi());
										log() << "Mapped DDI " << processDataObject->get_ddi() << " (" << entryB.to_string() << ") to element "
										      << elementObject->get_element_number() << std::endl;

										if (processDataObject->has_trigger_method(isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::OnChange))
										{
											send_subscription(client.first, client.second.get_measurement_subscriptions().emplace_back(RateSubscription{ processDataObject->get_ddi(), elementObject->get_element_number(), 0 }));
											log() << "Subscribed (OnChange) to DDI " << processDataObject->get_ddi() << " (" << entryB.to_string() << ") for element "
											      << elementObject->get_element_number() << std::endl;
										}
										if (processDataObject->has_trigger_method(isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::TimeInterval))
										{
											send_subscription(client.first, client.second.get_measurement_subscriptions().emplace_back(RateSubscription{ processDataObject->get_ddi(), elementObject->get_element_number(), 1 }));
										}
									}
								}
							}
						}
					}
				}
			}

			// Find all section control state DDIs and request them to trigger "On Change"
			for (std::uint32_t i = 0; i < client.second.get_pool().size(); i++)
			{
				auto object = client.second.get_pool().get_object_by_index(i);
				if (object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceProcessData)
				{
					auto processDataObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(object);
					if (processDataObject->get_ddi() == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SectionControlState) ||
					    processDataObject->get_ddi() == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointWorkState) ||
					    (processDataObject->get_ddi() >= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointCondensedWorkState1_16) &&
					     processDataObject->get_ddi() <= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointCondensedWorkState241_256)))
					{
						// Loop over all objects to find the elements that are the parents of the section control state objects
						for (std::uint32_t j = 0; j < client.second.get_pool().size(); j++)
						{
							auto parentObject = client.second.get_pool().get_object_by_index(j);
							if (parentObject && parentObject->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceElement)
							{
								auto elementObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(parentObject);
								for (std::uint16_t elementObjectChild : elementObject->get_child_object_ids())
								{
									if (elementObjectChild == processDataObject->get_object_id())
									{
										// TODO: This is a bit of a hack, but it works for now
										client.second.set_element_number_for_ddi(static_cast<isobus::DataDescriptionIndex>(processDataObject->get_ddi()), elementObject->get_element_number());
										const auto &entryB = isobus::DataDictionary::get_entry(processDataObject->get_ddi());
										if (processDataObject->get_ddi() == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SectionControlState))
										{
											client.second.add_section_control_state_element(elementObject->get_element_number());
										}

										if (processDataObject->has_trigger_method(isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::OnChange))
										{
											send_subscription(client.first, client.second.get_measurement_subscriptions().emplace_back(RateSubscription{ processDataObject->get_ddi(), elementObject->get_element_number(), 0 }));
											log() << "Subscribed (OnChange) to DDI " << processDataObject->get_ddi() << " (" << entryB.to_string() << ") for element "
											      << elementObject->get_element_number() << std::endl;
										}
										else
										{
											log() << "Mapped (no OnChange) DDI " << processDataObject->get_ddi() << " (" << entryB.to_string() << ") to element "
											      << elementObject->get_element_number() << std::endl;
										}
									}
								}
							}
						}
					}
				}
			}

			// Map the guidance DDIs so the send_* methods know which element to address.
			// Mapping only: these are values the TC pushes to the implement, not ones to subscribe to.
			for (std::uint32_t i = 0; i < client.second.get_pool().size(); i++)
			{
				auto object = client.second.get_pool().get_object_by_index(i);
				if (!object || object->get_object_type() != isobus::task_controller_object::ObjectTypes::DeviceProcessData)
				{
					continue;
				}

				auto processDataObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(object);
				if (!processDataObject || !is_guidance_data_ddi(processDataObject->get_ddi()))
				{
					continue;
				}

				if (!processDataObject->has_property(isobus::task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable))
				{
					log() << "DDI " << processDataObject->get_ddi() << " (" << isobus::DataDictionary::get_entry(processDataObject->get_ddi()).to_string() << ") is declared but not settable, so it is not sent" << std::endl;
					continue;
				}

				std::uint16_t elementNumber = 0;
				if (find_owning_element_number(client.second.get_pool(), *processDataObject, elementNumber))
				{
					client.second.set_element_number_for_ddi(static_cast<isobus::DataDescriptionIndex>(processDataObject->get_ddi()), elementNumber);
					log() << "Mapped DDI " << processDataObject->get_ddi() << " (" << isobus::DataDictionary::get_entry(processDataObject->get_ddi()).to_string() << ") to element "
					      << elementNumber << std::endl;
				}
			}

			request_geometry_values(client.first, client.second);

			// List the settable rate DDIs (1/6/11); match_rate_elements() puts each on the channel of the same type.
			// Interim until RateController can assign a channel per element.
			client.second.clear_rate_elements();
			for (std::uint32_t i = 0; i < client.second.get_pool().size(); i++)
			{
				auto object = client.second.get_pool().get_object_by_index(i);
				if (!object || object->get_object_type() != isobus::task_controller_object::ObjectTypes::DeviceProcessData)
				{
					continue;
				}

				auto processDataObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(object);
				if (!processDataObject || !is_rate_setpoint_ddi(processDataObject->get_ddi()))
				{
					continue;
				}

				const auto &entry = isobus::DataDictionary::get_entry(processDataObject->get_ddi());
				if (!processDataObject->has_property(isobus::task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable))
				{
					log("Rate") << "DDI " << processDataObject->get_ddi() << " (" << entry.to_string() << ") is declared but not settable, so no rate is sent to it" << std::endl;
					continue;
				}

				std::uint16_t elementNumber = 0;
				if (find_owning_element_number(client.second.get_pool(), *processDataObject, elementNumber))
				{
					const std::string designator = element_designator(client.second.get_pool(), elementNumber);
					RateElement rateElement{ processDataObject->get_ddi(), elementNumber, 0, designator };

					// the setpoint's presentation (DVP), if declared: the implement's own unit for RateController
					std::string dvpLog = "no DVP";
					auto dvpObject = client.second.get_pool().get_object_by_id(processDataObject->get_device_value_presentation_object_id());
					if (dvpObject && dvpObject->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceValuePresentation)
					{
						auto dvp = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceValuePresentationObject>(dvpObject);
						if (dvp)
						{
							std::string text = dvp->get_designator();
							while (!text.empty() && (text.back() == ' ' || text.back() == '\0'))
							{
								text.pop_back();
							}
							if (text.size() > 32)
							{
								text.resize(32);
							}
							rateElement.dvpScale = dvp->get_scale();
							rateElement.dvpText = text;
							std::ostringstream dvpText;
							dvpText << "DVP \"" << text << "\" x " << rateElement.dvpScale;
							dvpLog = dvpText.str();
						}
					}
					client.second.get_rate_elements_mutable().push_back(rateElement);
					log("Rate") << "Rate element " << elementNumber << " \"" << designator << "\": DDI " << processDataObject->get_ddi()
					            << " (" << entry.to_string() << "), " << dvpLog << std::endl;
				}
			}
			for (auto &element : client.second.get_rate_elements_mutable())
			{
				subscribe_rate_actuals(client.first, client.second, element);
				find_rx_ddis(client.first, client.second, element);
			}
			load_rate_assignments(client.first->get_NAME().get_full_name(), client.second);
			match_rate_elements(client.first, client.second, true); // logged; shown on AOG only once RateController is heard
			match_rate_elements_after_client_change(); // the others: the Auto rule looks at every implement
			client.second.rateReported = rcHeard && isobus::SystemTiming::time_expired_ms(rcHeardMs, RC_INFO_SETTLE_MS);

			log() << "Measurement commands sent." << std::endl;
			client.second.mark_measurement_commands_sent();
			update_rate_subscriptions(client.first, client.second); // RC already there: the rate subscriptions now

			// Switch the implement to automatic shortly after it connects, so AOG's SC button
			// does not need pressing on every connect. With the setting off, send nothing, as before.
			if (sectionControlOnConnect)
			{
				client.second.schedule_initial_section_control(isobus::SystemTiming::get_timestamp_ms() + INITIAL_SECTION_CONTROL_DELAY_MS);
			}
		}

		// Track control does not depend on sections, so this runs for every client. Only a pool that
		// declares DDI 505, 506 or 515 gets measurement commands from it.
		if (!client.second.are_track_control_ddis_mapped())
		{
			map_track_control_ddis(client.first, client.second);
			client.second.mark_track_control_ddis_mapped();
		}
		if (client.second.take_due_initial_section_control(isobus::SystemTiming::get_timestamp_ms()))
		{
			log("TC") << "Applying initial section control state: " << (desiredSectionControlEnabled ? "enabled" : "disabled") << std::endl;
			apply_section_control_state(client.first, client.second, desiredSectionControlEnabled);
		}
	}
}

void MyTCServer::update_section_states(std::vector<bool> &sectionStates)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	aogSectionDemand = sectionStates;
	lastSectionDemandMs = isobus::SystemTiming::get_timestamp_ms();
	if (0 == lastSectionDemandMs)
	{
		lastSectionDemandMs = 1; // 0 means "never"
	}
	send_changed_setpoints(sectionStates);
}

void MyTCServer::set_quiet(bool isQuiet)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	quiet = isQuiet;
	rcSettlingMs = isobus::SystemTiming::get_timestamp_ms(); // RC's channel info was ignored while quiet
}

void MyTCServer::update_section_control_enabled(bool enabled)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	desiredSectionControlEnabled = enabled;
	if (quiet)
	{
		return; // Implements are reconnecting; they get the desired state when they connect
	}
	for (auto &client : clients)
	{
		apply_section_control_state(client.first, client.second, enabled);
	}
}

void MyTCServer::turn_all_sections_off()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	if (quiet)
	{
		return; // Implements are reconnecting; they get the section states when they connect
	}
	for (auto &client : clients)
	{
		auto &state = client.second;
		if (!state.is_section_control_enabled() || (0 == state.get_number_of_sections()))
		{
			continue;
		}
		for (std::uint8_t i = 0; i < state.get_number_of_sections(); i++)
		{
			state.set_section_setpoint_state(i, SectionState::OFF);
		}
		send_all_section_setpoint_states(client.first);
	}
}

void MyTCServer::set_section_control_on_connect(bool enabled)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	sectionControlOnConnect = enabled;
	desiredSectionControlEnabled = enabled;
}

void MyTCServer::apply_section_control_state(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, bool enabled)
{
	// Always update the local flag
	state.set_section_control_enabled(enabled);

	// Before the sections check: a track-only implement has none
	apply_track_control_state(client, state, enabled);

	if (state.get_number_of_sections() == 0)
	{
		return;
	}

	// Only send ISOBUS command to clients that support SectionControlState DDI
	if (state.has_element_number_for_ddi(isobus::DataDescriptionIndex::SectionControlState))
	{
		send_section_control_state(client, enabled);
	}

	if (enabled)
	{
		// ISO 11783-10 F.3.5.3 b): after switching to automatic, send the setpoint. update_section_states()
		// only sends changes, so an all-off demand (AOG's Auto off after a field change) would never reach
		// the implement and it would keep running on its own state. A demand older than
		// SECTION_DEMAND_TIMEOUT_MS (no field open) counts as all off.
		const bool demandCurrent = is_section_demand_current();
		for (std::uint8_t i = 0; i < state.get_number_of_sections(); i++)
		{
			// On while any AOG section it follows is demanded (identity mapping unless grouped)
			const bool on = demandCurrent && state.is_section_demanded(i, aogSectionDemand);
			state.set_section_setpoint_state(i, on ? SectionState::ON : SectionState::OFF);
		}
		send_all_section_setpoint_states(client);
	}
}

bool MyTCServer::is_section_demand_current() const
{
	return (0 != lastSectionDemandMs) && !isobus::SystemTiming::time_expired_ms(lastSectionDemandMs, SECTION_DEMAND_TIMEOUT_MS);
}

void MyTCServer::send_changed_setpoints(const std::vector<bool> &demand)
{
	if (quiet)
	{
		return; // Only record the demand; implements get it when they reconnect
	}
	for (auto &client : clients)
	{
		auto &state = client.second;
		if (!state.is_section_control_enabled())
		{
			// Section setpoint states are only sent in auto mode
			continue;
		}

		if (state.get_number_of_sections() == 0)
		{
			continue;
		}

		const bool multipleOwners = state.has_multiple_condensed_owners();
		bool requiresUpdate = false;
		bool anyUpdate = false;
		for (std::uint8_t i = 0; i < state.get_number_of_sections(); i++)
		{
			if ((i % NUMBER_SECTIONS_PER_CONDENSED_MESSAGE == 0) && requiresUpdate && !multipleOwners)
			{
				std::uint8_t ddiOffset = (i / NUMBER_SECTIONS_PER_CONDENSED_MESSAGE) - 1;
				send_section_setpoint_states(client.first, ddiOffset);
				requiresUpdate = false;
			}

			// On while any AOG section it follows is demanded (identity mapping unless grouped)
			const bool on = state.is_section_demanded(i, demand);
			if (on != (state.get_section_setpoint_state(i) == SectionState::ON))
			{
				state.set_section_setpoint_state(i, on ? SectionState::ON : SectionState::OFF);
				requiresUpdate = true;
				anyUpdate = true;
			}
		}
		if (multipleOwners)
		{
			if (anyUpdate)
			{
				send_owner_section_setpoint_states(client.first);
			}
		}
		else if (requiresUpdate)
		{
			std::uint8_t ddiOffset = (state.get_number_of_sections() - 1) / NUMBER_SECTIONS_PER_CONDENSED_MESSAGE;
			send_section_setpoint_states(client.first, ddiOffset);
		}
	}
}

void MyTCServer::send_all_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	if (clients[client].has_multiple_condensed_owners())
	{
		send_owner_section_setpoint_states(client, true);
		return;
	}
	const std::uint8_t numberOfSections = clients[client].get_number_of_sections();
	for (std::uint8_t block = 0; block * NUMBER_SECTIONS_PER_CONDENSED_MESSAGE < numberOfSections; block++)
	{
		send_section_setpoint_states(client, block, true);
	}
}

bool MyTCServer::is_rate_setpoint_ddi(std::uint16_t ddi)
{
	return ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointVolumePerAreaApplicationRate) ||
	  ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointMassPerAreaApplicationRate) ||
	  ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointCountPerAreaApplicationRate);
}

void MyTCServer::send_rate_to_elements(std::uint8_t channel, std::uint16_t ddi, std::int32_t value)
{
	for (auto &client : clients)
	{
		for (const auto &element : client.second.get_rate_elements())
		{
			if (element.channel == channel && element.ddi == ddi &&
			    (element.rxState == RxState::Starting || element.rxState == RxState::Active))
			{
				send_set_value(client.first, ddi, element.elementNumber, value);
			}
		}
	}
}

std::string MyTCServer::rate_element_text(const RateElement &element)
{
	return "Element " + std::to_string(element.elementNumber) + " \"" + element.designator + "\"";
}

std::string MyTCServer::rate_element_to_default(std::shared_ptr<isobus::ControlFunction> client, RateElement &element, RxState newState)
{
	std::string how;
	// ISO 11783-10 DDI 287 = 2 (Prescription Default): 158 stays 1, 287 = 2 labels the setpoint, the implement applies it.
	if (element.hasDefault)
	{
		how = "default rate " + std::to_string(element.defaultRate);
		element.rxState = newState;
		element.rxWanted = 1;
		element.heldRate = false;
		element.no158Last = false; // on its default now, not on the last rate
		ClientState &state = clients[client];
		if (element.has287)
		{
			update_source_group(client, state, element.sourceElement); // 2 once no member of the 287 is on RC's rate
		}
		if (element.has158 && newState == RxState::Default)
		{
			update_rx_group(client, state, element.rxElement); // 158 = 1 again after VR off; nothing when it already is
		}
		// RC lost (FALLBACK): no 158 command, the 158 stays as it is
		send_element_rate(client, element);
	}
	else if (element.has158)
	{
		hand_back_rate_element(client, element, (newState == RxState::Default) ? RxState::Off : newState);
		how = (element.rxState == RxState::Blocked) ? "blocked (158 shared with an element on RC's rate), holds the last rate" : "handed back (158 = 0)";
	}
	else
	{
		element.rxState = newState;
		how = release_without_158(client, element, newState != RxState::Fallback); // FALLBACK raises its own "RC lost" alert
	}
	return how;
}

std::string MyTCServer::release_without_158(std::shared_ptr<isobus::ControlFunction> client, RateElement &element, bool alert)
{
	element.rxWanted = 0;
	element.heldRate = false;
	if (element.hasDefault)
	{
		send_set_value(client, element.ddi, element.elementNumber, element.defaultRate);
		return "no 158, its default rate " + std::to_string(element.defaultRate) + " sent once";
	}
	const std::string how = "no 158 and no default rate: no setpoint sent, the implement keeps the last rate";
	if (!element.no158Last)
	{
		element.no158Last = true;
		log("Rate") << rate_element_text(element) << ": " << how << std::endl;
		if (alert)
		{
			pendingRateAlerts.push_back(element.designator + ": no prescription on/off, keeps the last rate");
		}
	}
	return how;
}

void MyTCServer::send_element_rate(std::shared_ptr<isobus::ControlFunction> client, const RateElement &element)
{
	switch (element.rxState)
	{
		case RxState::Starting:
		case RxState::Active:
			if (element.channel != 0)
			{
				const RateChannel &rate = rateChannels[element.channel - 1];
				if (rate.ddi == element.ddi && rate.lastReceivedMs != 0)
				{
					send_set_value(client, element.ddi, element.elementNumber, rate.value);
				}
			}
			break;

		case RxState::Default:
		case RxState::Fallback:
		case RxState::Blocked:
		case RxState::NotReleased:
			if (element.hasDefault)
			{
				send_set_value(client, element.ddi, element.elementNumber, element.defaultRate);
			}
			break;

		default:
			break;
	}
}

void MyTCServer::ask_default_rate(std::shared_ptr<isobus::ControlFunction> client, RateElement &element)
{
	const std::uint32_t now = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1);
	send_request_value(client, static_cast<std::uint16_t>(element.ddi + 2), element.defaultElement);
	if (element.defaultFirstAskMs == 0)
	{
		element.defaultFirstAskMs = now;
	}
	element.defaultAskMs = now;
}

void MyTCServer::update_default_requests(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint32_t now)
{
	for (auto &element : state.get_rate_elements_mutable())
	{
		// asked once and not arrived; only while RC is heard (no rate traffic for an AOG user without RC)
		if (!element.liveDefault || element.hasDefault || element.defaultFirstAskMs == 0 || !rcHeard)
		{
			continue;
		}
		const bool fast = !isobus::SystemTiming::time_expired_ms(element.defaultFirstAskMs, DEFAULT_ASK_FAST_MS);
		if (!isobus::SystemTiming::time_expired_ms(element.defaultAskMs, fast ? 1000 : 10000))
		{
			continue;
		}
		if (!fast && (element.defaultAskMs - element.defaultFirstAskMs) < DEFAULT_ASK_FAST_MS)
		{
			// the first slow ask: once in the log
			log("Rate") << rate_element_text(element) << ": no answer to the default rate request (DDI " << element.ddi + 2 << " on element "
			            << element.defaultElement << ") for " << DEFAULT_ASK_FAST_MS / 1000 << " s, still asking every 10 s" << std::endl;
		}
		send_request_value(client, static_cast<std::uint16_t>(element.ddi + 2), element.defaultElement);
		element.defaultAskMs = std::max<std::uint32_t>(now, 1);
	}
}

void MyTCServer::update_source_group(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t groupElement, bool force)
{
	constexpr std::uint16_t DDI_RX_SOURCE = 287; // Setpoint Prescription Mode
	bool onRate = false;
	bool onDefault = false;
	for (const auto &member : state.get_rate_elements())
	{
		if (!member.has287 || member.sourceElement != groupElement)
		{
			continue;
		}
		switch (member.rxState)
		{
			case RxState::Starting:
			case RxState::Active:
				onRate = true;
				break;

			case RxState::Default:
			case RxState::Fallback:
			case RxState::Blocked:
			case RxState::NotReleased:
				onDefault = onDefault || member.hasDefault;
				break;

			default:
				break;
		}
	}

	SourceGroup &group = state.get_source_groups()[groupElement];
	// one 287 for several elements: 1 while any of them is on RC's rate; an element on its default meanwhile gets the
	// default as its setpoint under 287 = 1 (the numbers are right, only its label isn't)
	const std::int8_t wanted = onRate ? 1 : (onDefault ? 2 : -1);
	if (wanted == -1)
	{
		group.sent = -1; // nothing under RC's control: leave it, and send it again when something is
		return;
	}
	if (wanted != group.sent || force)
	{
		send_set_value(client, DDI_RX_SOURCE, groupElement, wanted);
		group.sent = wanted;
	}
}

void MyTCServer::update_rx_group(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t groupElement, bool freshRequest)
{
	constexpr std::uint16_t DDI_RX_STATE = 158; // Prescription Control State
	RxGroup &group = state.get_rx_groups()[groupElement];

	bool anyWants = false;
	for (const auto &member : state.get_rate_elements())
	{
		if (member.has158 && member.rxElement == groupElement && member.rxWanted == 1 && member.rxState != RxState::Refused)
		{
			anyWants = true;
		}
	}

	// one command for the whole group: 1 while any member wants RC's rate, 0 only when none does
	const std::int8_t desired = anyWants ? 1 : 0;
	const bool alreadyOn = (group.reported == 1) && !group.confirming;
	if (desired != group.commanded || (freshRequest && desired == 1 && !alreadyOn))
	{
		send_set_value(client, DDI_RX_STATE, groupElement, desired);
		group.commanded = desired;
		group.confirming = true;
		group.commandMs = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1);
		group.asked = false;
		group.tries = 1;
		group.noReply = false;
		log("Rate") << "158 on element " << groupElement << ": " << int(desired) << " sent" << std::endl;
	}

	// members that want the implement's own rate: blocked while the 158 stays 1, off with it
	for (auto &member : state.get_rate_elements_mutable())
	{
		if (!member.has158 || member.rxElement != groupElement || member.rxWanted != 0 || member.rxState == RxState::Refused)
		{
			continue;
		}
		if (desired == 1 && member.rxState != RxState::Blocked)
		{
			member.rxState = RxState::Blocked;
			member.heldRate = !member.hasDefault;
			log("Rate") << rate_element_text(member) << ": blocked, 158 on element " << groupElement << " stays on for another element, "
			            << (member.hasDefault ? "its default rate " + std::to_string(member.defaultRate) : std::string("holds the last rate")) << std::endl;
			if (member.has287)
			{
				update_source_group(client, state, member.sourceElement);
			}
			send_element_rate(client, member);
		}
		else if (desired == 0 && member.rxState == RxState::Blocked)
		{
			member.rxState = RxState::Off;
			member.heldRate = false;
			log("Rate") << rate_element_text(member) << ": off with 158 on element " << groupElement << std::endl;
		}
	}
}

void MyTCServer::start_rate_element(std::shared_ptr<isobus::ControlFunction> client, RateElement &element, const RateChannel &rate, bool freshRequest)
{
	(void)rate; // the setpoint is the channel's (send_element_rate)
	element.rxWanted = 1;
	element.heldRate = false;
	element.no158Last = false; // the TC's rate again
	ClientState &state = clients[client];
	if (!element.has158)
	{
		element.rxState = RxState::Active;
		if (element.has287)
		{
			update_source_group(client, state, element.sourceElement);
		}
		send_element_rate(client, element);
		return;
	}

	// ON in this order: 287 = 1 (TC rate), 158 = 1, then the setpoint straight after, without waiting
	element.rxState = RxState::Starting;
	if (element.has287)
	{
		update_source_group(client, state, element.sourceElement);
	}
	update_rx_group(client, state, element.rxElement, freshRequest);
	const RxGroup &group = state.get_rx_groups()[element.rxElement];
	if (group.commanded == 1 && !group.confirming && group.reported == 1)
	{
		element.rxState = RxState::Active; // its 158 is shared and already on
		log("Rate") << rate_element_text(element) << ": on RC's rate (158 on element " << element.rxElement << " already on)" << std::endl;
	}
	else
	{
		log("Rate") << rate_element_text(element) << ": asking for prescription control (287 = 1, 158 = 1)" << std::endl;
	}
	send_element_rate(client, element);
}

void MyTCServer::hand_back_rate_element(std::shared_ptr<isobus::ControlFunction> client, RateElement &element, RxState newState)
{
	element.rxState = newState;
	element.rxWanted = 0;
	element.heldRate = false;
	if (element.has158)
	{
		ClientState &state = clients[client];
		if (element.has287)
		{
			update_source_group(client, state, element.sourceElement);
		}
		update_rx_group(client, state, element.rxElement); // no 0 setpoint: in manual the implement uses its own rate
	}
	else
	{
		release_without_158(client, element, true); // never a 0 setpoint: that would stop it, not hand it back
	}
}

void MyTCServer::update_rx_confirm(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t groupElement, std::uint32_t now)
{
	constexpr std::uint16_t DDI_RX_STATE = 158;
	RxGroup &group = state.get_rx_groups()[groupElement];
	if (!group.confirming)
	{
		return;
	}

	if (!group.asked)
	{
		if (isobus::SystemTiming::time_expired_ms(group.commandMs, RX_CONFIRM_MS))
		{
			// a lost command causes no change, so the implement wouldn't report anything: ask for it
			send_request_value(client, DDI_RX_STATE, groupElement);
			group.asked = true;
			group.askedMs = std::max<std::uint32_t>(now, 1);
		}
	}
	else if (isobus::SystemTiming::time_expired_ms(group.askedMs, RX_CONFIRM_MS))
	{
		if (group.tries < RX_TRIES)
		{
			// not answered: resend; for ON also each member's 287 and rate (as the first command)
			send_set_value(client, DDI_RX_STATE, groupElement, group.commanded);
			group.tries++;
			group.commandMs = std::max<std::uint32_t>(now, 1);
			group.asked = false;
			if (group.commanded == 1)
			{
				for (auto &member : state.get_rate_elements_mutable())
				{
					if (member.has158 && member.rxElement == groupElement && member.rxWanted == 1 && member.rxState != RxState::Refused)
					{
						if (member.has287)
						{
							update_source_group(client, state, member.sourceElement, true);
						}
						send_element_rate(client, member);
					}
				}
			}
		}
		else
		{
			group.confirming = false;
			group.noReply = true;
			log("Rate") << "158 on element " << groupElement << ": no reply to prescription control state" << std::endl;
			if (group.commanded == 1)
			{
				std::string names;
				for (auto &member : state.get_rate_elements_mutable())
				{
					if (member.has158 && member.rxElement == groupElement && member.rxWanted == 1 && member.rxState != RxState::Refused)
					{
						member.rxState = RxState::Refused;
						names += (names.empty() ? "" : ", ") + member.designator;
					}
					else if (member.has158 && member.rxElement == groupElement && member.rxState == RxState::Blocked)
					{
						member.rxState = RxState::Off; // 158 = 1 got no reply: not counted as on, so not blocked by it
						member.heldRate = false;
						log("Rate") << rate_element_text(member) << ": off, no reply to 158 = 1 on element " << groupElement << std::endl;
					}
				}
				group.commanded = -1; // unknown: the next request sends 158 = 1 again
				if (!names.empty())
				{
					pendingRateAlerts.push_back(names + ": no reply to prescription control");
				}
			}
			// for OFF: the members stay OFF, setpoints stop anyway
		}
	}
}

void MyTCServer::on_rx_group_value(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t groupElement, std::int32_t value)
{
	RxGroup &group = state.get_rx_groups()[groupElement];
	const std::int32_t before = group.reported;
	group.reported = value;
	group.reportedMs = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1);
	group.noReply = false;

	auto isMember = [groupElement](const RateElement &element) {
		return element.has158 && element.rxElement == groupElement;
	};
	auto underRc = [](const RateElement &element) {
		return element.rxWanted == 1 && element.rxState != RxState::Refused;
	};
	auto valueText = [value](bool wasOn) {
		if (value == 2)
		{
			return std::string("reports a prescription control error");
		}
		if (value == 3)
		{
			return std::string("reports prescription control not installed");
		}
		return std::string(wasOn ? "turned prescription control off" : "refused prescription control");
	};

	if (group.confirming)
	{
		const bool matches = (value == group.commanded) || (group.commanded == 0 && value == 3); // 3 = not installed answers OFF too
		if (!matches && !group.asked)
		{
			// no sequence number on the bus: before our request this report may predate the command, so it is only stored
			if (before != value)
			{
				log("Rate") << "158 on element " << groupElement << ": " << value << " reported before the answer to " << int(group.commanded) << ", waiting" << std::endl;
			}
			return;
		}
		group.confirming = false;

		if (group.commanded == 1)
		{
			if (value == 1)
			{
				for (auto &member : state.get_rate_elements_mutable())
				{
					if (isMember(member) && member.rxState == RxState::Starting)
					{
						member.rxState = RxState::Active;
						log("Rate") << rate_element_text(member) << ": prescription control on" << std::endl;
					}
				}
			}
			else
			{
				// refused (a refusal is an answer): every member that wanted RC's rate, one alert. Never asked again by itself.
				std::string names;
				bool wasOn = false;
				for (auto &member : state.get_rate_elements_mutable())
				{
					if (isMember(member) && underRc(member))
					{
						wasOn = wasOn || member.rxState != RxState::Starting;
						member.rxState = RxState::Refused;
						names += (names.empty() ? "" : ", ") + member.designator;
					}
					else if (isMember(member) && member.rxState == RxState::Blocked)
					{
						member.rxState = RxState::Off; // wanted its own rate: has it now
						member.heldRate = false;
						log("Rate") << rate_element_text(member) << ": off, the implement refused 158 = 1 on element " << groupElement << std::endl;
					}
				}
				group.commanded = 0; // the implement's choice; "Ask again" sends 1 again
				log("Rate") << "158 on element " << groupElement << ": implement " << valueText(wasOn) << " (" << names << ")" << std::endl;
				if (!names.empty())
				{
					pendingRateAlerts.push_back(names + ": " + valueText(wasOn));
				}
			}
		}
		else if (value == 0 || value == 3)
		{
			log("Rate") << "158 on element " << groupElement << ": prescription control off" << std::endl;
		}
		else
		{
			// the implement keeps prescription control: an answer, not "no reply"; the OFF isn't resent by itself
			std::string names;
			for (auto &member : state.get_rate_elements_mutable())
			{
				if (isMember(member) && member.rxWanted == 0 && member.rxState != RxState::Refused)
				{
					member.rxState = RxState::NotReleased;
					member.heldRate = !member.hasDefault;
					names += (names.empty() ? "" : ", ") + member.designator;
					if (member.has287)
					{
						update_source_group(client, state, member.sourceElement);
					}
					send_element_rate(client, member);
				}
			}
			log("Rate") << "158 on element " << groupElement << ": implement answered " << value << " to 158 = 0, keeps prescription control (" << names << ")" << std::endl;
			if (!names.empty())
			{
				pendingRateAlerts.push_back(names + ": implement keeps prescription control");
			}
		}
		return;
	}

	if (before == value)
	{
		return;
	}

	if (value == 1)
	{
		// the implement or its operator turned prescription control on. A REFUSED member follows RC's setpoints again while
		// RC's VR is on (setpoints only go to STARTING / ACTIVE elements), starting with the current one.
		bool reactivated = false;
		for (auto &member : state.get_rate_elements_mutable())
		{
			if (!isMember(member) || member.rxState != RxState::Refused || member.channel == 0)
			{
				continue;
			}
			const RateChannel &rate = rateChannels[member.channel - 1];
			if (!rate.vrOn || rate.lost)
			{
				continue;
			}
			if (!reactivated)
			{
				group.commanded = 1; // already on: no 158 command for it
				reactivated = true;
			}
			if (rate.offMap)
			{
				log("Rate") << rate_element_text(member) << ": implement turned prescription control on, off the map" << std::endl;
				rate_element_to_default(client, member, RxState::Default);
			}
			else
			{
				member.rxState = RxState::Active;
				member.rxWanted = 1;
				log("Rate") << rate_element_text(member) << ": implement turned prescription control on" << std::endl;
				if (member.has287)
				{
					update_source_group(client, state, member.sourceElement);
				}
				send_element_rate(client, member);
			}
		}
		if (reactivated)
		{
			update_rx_group(client, state, groupElement); // members that want their own rate are blocked now
		}
		else
		{
			log("Rate") << "158 on element " << groupElement << ": prescription control state 1" << std::endl;
		}
		return;
	}

	// 0, 2 or 3 with nothing pending: the implement or its operator chose this, for the whole group
	std::string names;
	bool wasOn = false;
	for (auto &member : state.get_rate_elements_mutable())
	{
		if (!isMember(member))
		{
			continue;
		}
		if (underRc(member) && member.rxState != RxState::Off)
		{
			wasOn = wasOn || member.rxState != RxState::Starting;
			member.rxState = RxState::Refused;
			names += (names.empty() ? "" : ", ") + member.designator;
		}
		else if (member.rxState == RxState::Blocked || (member.rxState == RxState::NotReleased && value != 2))
		{
			member.rxState = RxState::Off; // wanted its own rate: has it now
			member.heldRate = false;
			log("Rate") << rate_element_text(member) << ": off, the implement turned 158 on element " << groupElement << " to " << value << std::endl;
		}
	}
	group.commanded = 0;
	if (!names.empty())
	{
		log("Rate") << "158 on element " << groupElement << ": implement " << valueText(wasOn) << " (" << names << ")" << std::endl;
		pendingRateAlerts.push_back(names + ": " + valueText(wasOn));
	}
	else
	{
		log("Rate") << "158 on element " << groupElement << ": prescription control state " << value << std::endl;
	}
}

void MyTCServer::on_rx_value(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t ddi, std::uint16_t elementNumber, std::int32_t value)
{
	constexpr std::uint16_t DDI_RX_STATE = 158;
	constexpr std::uint16_t DDI_RX_MODE = 288; // Actual Prescription Mode

	if (ddi == DDI_RX_STATE)
	{
		if (state.get_rx_groups().count(elementNumber) != 0)
		{
			on_rx_group_value(client, state, elementNumber, value); // once for the 158, not per element under it
		}
		return;
	}

	for (auto &element : state.get_rate_elements_mutable())
	{
		if (ddi == DDI_RX_MODE && element.has288 && element.modeElement == elementNumber)
		{
			element.modeReported = value;
		}

		if (element.liveDefault && element.defaultElement == elementNumber && ddi == element.ddi + 2) // 1 -> 3, 6 -> 8, 11 -> 13
		{
			// live default (DDI 3 / 8 / 13 as process data, e.g. edited on the implement's VT): an element on its default rate (DEFAULT, FALLBACK, BLOCKED,
			// NOT_RELEASED) gets the new one at once; only this element, so another product's setpoint never moves
			const bool first = !element.hasDefault;
			const bool changed = first || element.defaultRate != value;
			element.hasDefault = true;
			element.defaultRate = value;
			if (element.rxState == RxState::Blocked || element.rxState == RxState::NotReleased)
			{
				element.heldRate = false;
			}

			// the first default after the element was handed back for want of one (off the map, or RC lost, before the
			// requested default arrived): now it goes to that default, as it would have with it known
			const RateChannel *rate = (element.channel != 0) ? &rateChannels[element.channel - 1] : nullptr;
			const bool waiting = first && rate && element.rxWanted == 0 && element.rxState != RxState::Refused;
			if (waiting && (rate->lost || (rate->vrOn && rate->offMap)))
			{
				const RxState to = rate->lost ? RxState::Fallback : RxState::Default;
				const std::string how = rate_element_to_default(client, element, to);
				log("Rate") << rate_element_text(element) << ": default rate known, " << (rate->lost ? "fallback, " : "off the map, ") << how << std::endl;
			}
			else if (changed && (element.rxState == RxState::Default || element.rxState == RxState::Fallback || element.rxState == RxState::Blocked || element.rxState == RxState::NotReleased))
			{
				log("Rate") << rate_element_text(element) << ": default rate now " << value << ", sent" << std::endl;
				send_element_rate(client, element);
			}
		}
	}
}

void MyTCServer::find_rx_ddis(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, RateElement &element)
{
	using Trigger = isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods;
	constexpr std::uint16_t DDI_RX_STATE = 158;
	constexpr std::uint16_t DDI_RX_SOURCE = 287;
	constexpr std::uint16_t DDI_RX_MODE = 288;
	const std::uint16_t defaultDdi = element.ddi + 2; // 3 volume, 8 mass, 13 count per area
	auto &pool = state.get_pool();

	auto onChange = [&](isobus::task_controller_object::DeviceProcessDataObject &processData, std::uint16_t elementNumber) {
		if (processData.has_trigger_method(Trigger::OnChange))
		{
			state.get_rate_subscriptions().push_back({ processData.get_ddi(), elementNumber, 0 }); // sent once RC is heard
		}
		else if (processData.has_trigger_method(Trigger::TimeInterval))
		{
			state.get_rate_subscriptions().push_back({ processData.get_ddi(), elementNumber, 1 });
		}
		// else: the confirm requests it after each command
	};

	// the element, then each parent element up to the device (the activation's parent map; a cycle can't loop)
	element_hierarchy::any_in_chain(state.get_element_parents(), element.elementNumber, [&](std::uint16_t number) {
		auto level = element_by_number(pool, number);
		if (!level)
		{
			return true;
		}
		if (!element.has158)
		{
			auto processData = child_process_data(pool, *level, DDI_RX_STATE);
			if (processData)
			{
				element.has158 = true;
				element.rxElement = number;
				// one group per 158: an element under a 158 another rate element already has joins its group
				if (state.get_rx_groups().count(number) == 0)
				{
					state.get_rx_groups()[number] = RxGroup{};
					onChange(*processData, number);
				}
				else
				{
					log("Rate") << rate_element_text(element) << ": shares 158 on element " << number << " with another rate element" << std::endl;
				}
			}
		}
		if (!element.has287)
		{
			auto processData = child_process_data(pool, *level, DDI_RX_SOURCE);
			if (processData && processData->has_property(isobus::task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable))
			{
				element.has287 = true;
				element.sourceElement = number;
				state.get_source_groups()[number]; // its 287 group (shared when another rate element is under the same 287)
			}
		}
		if (!element.has288)
		{
			auto processData = child_process_data(pool, *level, DDI_RX_MODE);
			if (processData)
			{
				element.has288 = true;
				element.modeElement = number;
				onChange(*processData, number);
			}
		}
		if (!element.hasDefault && !element.liveDefault)
		{
			// the default rate as a fixed property, or as process data the implement is asked for
			for (std::uint16_t childId : level->get_child_object_ids())
			{
				auto object = pool.get_object_by_id(childId);
				if (!element.hasDefault && object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceProperty)
				{
					auto property = std::dynamic_pointer_cast<isobus::task_controller_object::DevicePropertyObject>(object);
					if (property && property->get_ddi() == defaultDdi)
					{
						element.hasDefault = true;
						element.defaultRate = property->get_value();
					}
				}
			}
			if (!element.hasDefault)
			{
				auto processData = child_process_data(pool, *level, defaultDdi);
				if (processData)
				{
					element.defaultElement = number;
					element.liveDefault = true;
					state.get_rate_subscriptions().push_back({ defaultDdi, number, 2 });
					onChange(*processData, number); // live: a VT base-rate edit arrives without a DDOP re-upload
				}
			}
		}
		return false; // on to the parent
	});

	log("Rate") << rate_element_text(element) << ": 158 " << (element.has158 ? "on element " + std::to_string(element.rxElement) : std::string("no"))
	            << ", 287 " << (element.has287 ? "on element " + std::to_string(element.sourceElement) : std::string("no"))
	            << ", 288 " << (element.has288 ? "on element " + std::to_string(element.modeElement) : std::string("no"))
	            << ", default rate " << (element.hasDefault ? std::to_string(element.defaultRate) : (element.liveDefault ? std::string("requested") : std::string("no")))
	            << std::endl;
}

void MyTCServer::update_rate_rx_request(std::uint8_t channel, std::int32_t value)
{
	if (channel < 1 || channel > MAX_RATE_CHANNELS)
	{
		return;
	}

	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	note_rc_heard();
	RateChannel &rate = rateChannels[channel - 1];
	rate.lastRcMs = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1);
	if (quiet)
	{
		return; // Implements are reconnecting; RC repeats its request every second, so it acts once they are back
	}
	rate.lost = false;

	if (value == 0)
	{
		// VR off: the implement's own rate. Repeating 0 is harmless; only a change acts.
		if (rate.vrOn || !rate.vrOffLogged)
		{
			log("Rate") << "Channel " << int(channel) << ": VR off, elements use their own rate (158 = 0)" << std::endl;
		}
		rate.vrOn = false;
		rate.vrOffLogged = true;
		rate.offMap = false;
		for (auto &client : clients)
		{
			for (auto &element : client.second.get_rate_elements_mutable())
			{
				// also an element that is OFF but never commanded (just connected) and not known to be off; one that already
				// wants its own rate (OFF, BLOCKED, NOT_RELEASED) stays as it is
				bool neverCommanded = false;
				if (element.has158 && element.rxState == RxState::Off)
				{
					const RxGroup &group = client.second.get_rx_groups()[element.rxElement];
					neverCommanded = (group.commanded == -1) && (group.reported != 0);
				}
				if (element.channel == channel && (element.rxWanted == 1 || neverCommanded))
				{
					hand_back_rate_element(client.first, element, RxState::Off);
				}
			}
		}
	}
	else if (value == 1)
	{
		// "Ask again": a fresh request for elements that refused, didn't reply, or are blocked / not released
		log("Rate") << "Channel " << int(channel) << ": RateController asks again for prescription control" << std::endl;
		for (auto &client : clients)
		{
			for (auto &element : client.second.get_rate_elements_mutable())
			{
				const bool noReply = element.has158 && client.second.get_rx_groups()[element.rxElement].noReply;
				const bool waiting = element.rxState == RxState::Refused || element.rxState == RxState::Blocked || element.rxState == RxState::NotReleased;
				if (element.channel == channel && (waiting || noReply))
				{
					if (rate.offMap)
					{
						rate_element_to_default(client.first, element, RxState::Default); // off the map: not the last zone rate
					}
					else
					{
						start_rate_element(client.first, element, rate);
					}
				}
			}
		}
	}
	else if (value == 2)
	{
		// RC's OffMap (see PROTOCOL.md; an RC value, not ISO 158 = 2): 158 stays 1, each element on its
		// default rate (287 = 2). Not a hand-back, so the implement shows no fault. Sent every
		// second; only the first acts. REFUSED stays until "Ask again".
		if (!rate.offMap)
		{
			log("Rate") << "Channel " << int(channel) << ": off the map, elements on their default rate (RC OffMap; ISO 158 stays 1, 287 = 2)" << std::endl;
			rate.offMap = true;
			rate.vrOn = true;
			rate.vrOffLogged = false;
			for (auto &client : clients)
			{
				for (auto &element : client.second.get_rate_elements_mutable())
				{
					if (element.channel == channel && element.rxState != RxState::Refused && element.rxState != RxState::Default)
					{
						const std::string how = rate_element_to_default(client.first, element, RxState::Default);
						log("Rate") << rate_element_text(element) << ": off the map, " << how << std::endl;
					}
				}
			}
		}
	}
}

std::vector<std::string> MyTCServer::take_rate_alerts()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	std::vector<std::string> result;
	result.swap(pendingRateAlerts);
	return result;
}

void MyTCServer::update_rate_setpoint(std::uint8_t channel, std::uint16_t ddi, std::int32_t value)
{
	if (channel < 1 || channel > MAX_RATE_CHANNELS || !is_rate_setpoint_ddi(ddi))
	{
		return;
	}

	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	note_rc_heard();
	RateChannel &rate = rateChannels[channel - 1];
	const std::uint32_t now = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1);
	value = std::max<std::int32_t>(value, 0);
	if (quiet)
	{
		rate.lastRcMs = now; // RC is there: no FALLBACK when the quiet period ends
		return; // Implements are reconnecting; RC repeats its setpoint every second, so it is sent once they are back
	}

	if (rate.ddi != 0 && rate.ddi != ddi && !rate.lost)
	{
		// the channel changed DDI: the elements on the old one go back to their own rate, as when they leave a channel
		for (auto &client : clients)
		{
			for (auto &element : client.second.get_rate_elements_mutable())
			{
				if (element.channel == channel && element.ddi == rate.ddi && element.rxWanted == 1)
				{
					hand_back_rate_element(client.first, element, RxState::Off);
				}
			}
		}
	}

	const bool changed = (rate.lastReceivedMs == 0) || rate.lost || (rate.ddi != ddi) || (rate.value != value);
	if (rate.lost)
	{
		log("Rate") << "Channel " << int(channel) << ": RateController heard again, setpoints resumed" << std::endl;
	}
	if (!rate.vrOn && rate.lastReceivedMs != 0)
	{
		log("Rate") << "Channel " << int(channel) << ": VR on, RateController's rate" << std::endl;
	}
	if (rate.offMap)
	{
		log("Rate") << "Channel " << int(channel) << ": on the map again, RateController's rate" << std::endl;
		rate.offMap = false;
	}
	const bool typeChanged = !rate.infoReceived && rate.ddi != ddi; // without channel info the setpoints give the type
	rate.ddi = ddi;
	rate.value = value;
	rate.lastReceivedMs = now;
	rate.lastRcMs = now;
	rate.lost = false;
	rate.vrOn = true;

	if (typeChanged)
	{
		match_rate_elements();
	}

	if (changed)
	{
		log("Rate") << "Channel " << int(channel) << ": DDI " << ddi << " setpoint " << value << std::endl;
		send_rate_to_elements(channel, ddi, value);
		rate.lastSentMs = now;
	}

	// OFF (VR was off, or a new implement / DDOP), FALLBACK, DEFAULT (back on the map: 287 = 1 again), BLOCKED and
	// NOT_RELEASED want RC's rate again; REFUSED waits for "Ask again"
	for (auto &client : clients)
	{
		for (auto &element : client.second.get_rate_elements_mutable())
		{
			if (element.channel == channel && element.ddi == ddi &&
			    (element.rxState == RxState::Off || element.rxState == RxState::Fallback || element.rxState == RxState::Default ||
			     element.rxState == RxState::Blocked || element.rxState == RxState::NotReleased))
			{
				start_rate_element(client.first, element, rate, false);
			}
		}
	}
}

void MyTCServer::update_rate_setpoints()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	const std::uint32_t now = isobus::SystemTiming::get_timestamp_ms();
	for (auto &client : clients)
	{
		update_rate_subscriptions(client.first, client.second); // once RC is heard: none without RateController
		if (!quiet)
		{
			update_default_requests(client.first, client.second, now); // a live default not answered yet: ask again
		}
	}

	if (rcSettling && !quiet && isobus::SystemTiming::time_expired_ms(rcSettlingMs, RC_INFO_SETTLE_MS))
	{
		finish_rc_settling(); // a sender that doesn't announce every channel
	}

	// an Auto element that kept its channel only because it was applying: matched again once its implement has stopped
	bool stopped = false;
	for (const auto &client : clients)
	{
		const auto &elements = client.second.get_rate_elements();
		const bool held = std::any_of(elements.begin(), elements.end(), [](const RateElement &element) { return element.autoHeld; });
		stopped |= held && !client.second.is_applying();
	}
	if (stopped)
	{
		log("Rate") << "Stopped applying: rate sources matched again" << std::endl;
		match_rate_elements();
	}

	// confirm 158 after each command, whatever RC is doing: per 158 group, also for members off any channel (an element
	// that left its channel keeps its group, so its hand-back is confirmed too)
	for (auto &client : clients)
	{
		for (auto &group : client.second.get_rx_groups())
		{
			update_rx_confirm(client.first, client.second, group.first, now);
		}
	}

	for (std::uint8_t i = 0; i < MAX_RATE_CHANNELS; i++)
	{
		RateChannel &rate = rateChannels[i];
		const std::uint8_t channel = i + 1;

		if (rate.lastRcMs == 0 || rate.lost)
		{
			continue;
		}

		if (isobus::SystemTiming::time_expired_ms(rate.lastRcMs, RATE_TIMEOUT_MS))
		{
			// FALLBACK: nothing from RC (no setpoint, no 158 = 0). Per element on RC's rate: its default rate with 287 = 2 if
			// the DDOP has one, else hand back (158 = 0, or BLOCKED); without 158 either, no setpoint: it keeps the last rate
			// (rate_element_to_default). OFF, REFUSED and DEFAULT (already on the default rate) stay as they are.
			log("Rate") << "Channel " << int(channel) << ": nothing from RateController for " << RATE_TIMEOUT_MS / 1000 << " s, fallback" << std::endl;
			rate.lost = true;
			rate.offMap = false; // RC's next OffMap acts again
			bool alerted = false;
			bool hasElements = false;
			for (auto &client : clients)
			{
				for (auto &element : client.second.get_rate_elements_mutable())
				{
					hasElements |= (element.channel == channel);
					if (element.channel != channel || (element.rxState != RxState::Starting && element.rxState != RxState::Active))
					{
						continue;
					}

					const std::string how = rate_element_to_default(client.first, element, RxState::Fallback);
					log("Rate") << rate_element_text(element) << ": fallback, " << how << std::endl;
					pendingRateAlerts.push_back(element.designator + ": RC lost, " + how);
					alerted = true;
				}
			}
			if (!alerted && hasElements)
			{
				// no element on RC's rate (VR off, or OFF / REFUSED): nothing changes on the implement, but RC is gone. Not for a
				// channel with no elements: RC announces products with nothing on them too
				pendingRateAlerts.push_back("Channel " + std::to_string(int(channel)) + ": RC lost (implements on their own rate)");
			}
		}
		else if (rate.vrOn && rate.lastReceivedMs != 0 && isobus::SystemTiming::time_expired_ms(rate.lastSentMs, RATE_RESEND_MS))
		{
			// sent continuously to the elements on RC's rate, so one that reconnects gets it within a second
			send_rate_to_elements(channel, rate.ddi, rate.value);
			rate.lastSentMs = now;
		}
	}
}

std::uint16_t MyTCServer::rate_channel_ddi(std::uint8_t channel) const
{
	const RateChannel &rate = rateChannels[channel - 1];
	return rate.infoReceived ? rate.infoDdi : rate.ddi;
}

void MyTCServer::update_rate_channel_info(std::uint8_t channel, std::uint16_t ddi, const std::string &name)
{
	if (channel < 1 || channel > MAX_RATE_CHANNELS)
	{
		return;
	}
	if (!is_rate_setpoint_ddi(ddi))
	{
		ddi = 0; // not a rate type: the channel is not in use
	}

	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	note_rc_heard();
	if (quiet)
	{
		return; // Implements are reconnecting; RC repeats its channel info every 2 s, so a change acts once they are back
	}
	RateChannel &rate = rateChannels[channel - 1];
	const std::uint16_t before = rate_channel_ddi(channel);
	const bool first = !rate.infoReceived;
	const bool renamed = rate.name != name;
	rate.infoReceived = true;
	rate.infoFresh = true;
	rate.infoDdi = ddi;
	rate.name = name;
	if (ddi == 0)
	{
		// RC stopped the channel on purpose (DDI 0 hands its elements back): no FALLBACK or "RC lost" for it.
		// Its timer starts again with the next setpoint or DDI 158 once the channel is back in use.
		rate.lastRcMs = 0;
		rate.lost = false;
	}

	if (first || renamed || before != ddi)
	{
		log("Rate") << "Channel " << int(channel) << " \"" << name << "\": " << (ddi != 0 ? "DDI " + std::to_string(ddi) : std::string("not in use")) << std::endl;
	}
	if (before != ddi)
	{
		match_rate_elements();
	}
	else if (ddi != 0 && (first || renamed))
	{
		// same type, new name (or the first info after the setpoints already matched elements): log their mapping with it.
		// Nothing on AOG: its message has the product's number, not the name
		for (auto &client : clients)
		{
			for (const auto &element : client.second.get_rate_elements())
			{
				if (element.channel == channel)
				{
					log("Rate") << "Element " << element.elementNumber << " \"" << element.designator << "\" (DDI " << element.ddi
					            << ") -> channel " << int(channel) << " \"" << name << "\"" << std::endl;
				}
			}
		}
	}

	if (rcSettling && std::all_of(rateChannels.begin(), rateChannels.end(), [](const RateChannel &other) { return other.infoFresh; }))
	{
		finish_rc_settling();
	}
}

void MyTCServer::on_rate_controller_restarted()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	start_rc_settling();
}

// RC's channels don't arrive all at once, and after a restart the old ones are still here: RC first says only "channel 1 not
// in use", so for a moment another product could look like the only one of its type. Auto would take it, and keep it for the
// rest of the pass while applying.
void MyTCServer::start_rc_settling()
{
	rcSettling = true;
	rcSettlingMs = isobus::SystemTiming::get_timestamp_ms();
	for (auto &rate : rateChannels)
	{
		rate.infoFresh = false;
	}
}

void MyTCServer::finish_rc_settling()
{
	rcSettling = false;
	const bool anyFresh = std::any_of(rateChannels.begin(), rateChannels.end(), [](const RateChannel &rate) { return rate.infoFresh; });
	for (std::size_t i = 0; i < rateChannels.size(); i++)
	{
		RateChannel &rate = rateChannels[i];
		if (anyFresh && !rate.infoFresh && rate.infoReceived && rate.infoDdi != 0)
		{
			log("Rate") << "Channel " << (i + 1) << " \"" << rate.name << "\": not announced since RateController came back, not in use" << std::endl;
			rate.infoDdi = 0;
			rate.name.clear();
			rate.lastRcMs = 0; // as when RC announces DDI 0
			rate.lost = false;
		}
	}
	match_rate_elements();
}

std::vector<std::string> MyTCServer::take_rate_messages()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	std::vector<std::string> result;
	result.swap(pendingRateMessages);
	return result;
}

void MyTCServer::note_rc_heard()
{
	const std::uint32_t now = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1);
	if (!rcHeard)
	{
		rcHeard = true;
		rcHeardMs = now;
		log("Rate") << "RateController heard: rate subscriptions start" << std::endl;
		start_rc_settling();
	}
	else if (isobus::SystemTiming::time_expired_ms(rcLastHeardMs, RATE_TIMEOUT_MS))
	{
		log("Rate") << "RateController is back: Auto waits for its channels" << std::endl;
		start_rc_settling();
	}
	rcLastHeardMs = now;
}

void MyTCServer::resend_measurements_after_totals_change()
{
	if (get_task_totals_active() != lastTaskTotalsActive)
	{
		lastTaskTotalsActive = get_task_totals_active();
		statusSentBeforeTotalsChange = lastStatusMessageSentTimestamp_ms;
	}
	if (quiet || !statusSentBeforeTotalsChange || (lastStatusMessageSentTimestamp_ms == *statusSentBeforeTotalsChange))
	{
		return;
	}
	statusSentBeforeTotalsChange.reset();
	totalsBitStatusSent_ms = lastStatusMessageSentTimestamp_ms;
	for (auto &[client, state] : clients)
	{
		for (const auto &subscription : state.get_measurement_subscriptions())
		{
			send_subscription(client, subscription);
		}
		state.requeue_geometry_change_thresholds(); // sent one at a time by send_geometry_values()
		state.rateSubscribed = false;
		update_rate_subscriptions(client, state);
	}
	if (!clients.empty())
	{
		log("TC") << "Measurements sent again: the task totals active bit changed" << std::endl;
	}
}

void MyTCServer::send_subscription(std::shared_ptr<isobus::ControlFunction> client, const RateSubscription &subscription)
{
	switch (subscription.kind)
	{
		case 0:
			send_change_threshold_measurement_command(client, subscription.ddi, subscription.element, 1);
			break;

		case 1:
			send_time_interval_measurement_command(client, subscription.ddi, subscription.element, 1000);
			break;

		default:
			send_request_value(client, subscription.ddi, subscription.element);
			break;
	}
}

void MyTCServer::update_rate_subscriptions(std::shared_ptr<isobus::ControlFunction> client, ClientState &state)
{
	if (!rcHeard || quiet || !state.are_measurement_commands_sent())
	{
		return; // no RateController (an AOG user without it): no rate traffic on the bus
	}

	if (!state.rateSubscribed)
	{
		state.rateSubscribed = true;
		for (const auto &subscription : state.get_rate_subscriptions())
		{
			send_subscription(client, subscription);
		}
		log("Rate") << state.get_rate_subscriptions().size() << " rate subscriptions / requests sent" << std::endl;
		std::erase_if(state.get_rate_subscriptions(), [](const RateSubscription &subscription) { return 2 == subscription.kind; });
		const std::uint32_t now = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1);
		for (auto &element : state.get_rate_elements_mutable())
		{
			if (element.liveDefault && !element.hasDefault && element.defaultFirstAskMs == 0)
			{
				element.defaultFirstAskMs = now; // the default request above: asked again until it arrives (update_default_requests)
				element.defaultAskMs = now;
			}
		}
	}

	if (!state.rateReported && isobus::SystemTiming::time_expired_ms(rcHeardMs, RC_INFO_SETTLE_MS))
	{
		state.rateReported = true;
		match_rate_elements(client, state, true); // RC's channels are known now: each element's match on AOG once
	}
}

void MyTCServer::subscribe_rate_actuals(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, RateElement &element)
{
	using Trigger = isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods;
	auto &pool = state.get_pool();

	// time interval 1 s if offered, else on change, else the caller requests it every second
	auto subscribe = [&](isobus::task_controller_object::DeviceProcessDataObject &processData, std::uint16_t elementNumber, bool &poll, bool *onChange = nullptr) -> std::string {
		std::string how;
		if (processData.has_trigger_method(Trigger::TimeInterval))
		{
			state.get_rate_subscriptions().push_back({ processData.get_ddi(), elementNumber, 1 });
			how = "every 1 s";
		}
		else if (processData.has_trigger_method(Trigger::OnChange))
		{
			state.get_rate_subscriptions().push_back({ processData.get_ddi(), elementNumber, 0 }); // sent once RC is heard
			how = "on change";
			if (onChange)
			{
				*onChange = true; // a steady value isn't sent again: valid while the implement is connected
			}
		}
		else
		{
			poll = true;
			how = "requested every 1 s";
		}
		return how;
	};

	std::string actualText = "no actual rate";
	auto rateElement = element_by_number(pool, element.elementNumber);
	if (rateElement)
	{
		auto actual = child_process_data(pool, *rateElement, element.ddi + 1); // 1 -> 2, 6 -> 7, 11 -> 12
		if (actual)
		{
			element.actualDdi = actual->get_ddi();
			actualText = "actual DDI " + std::to_string(element.actualDdi) + " " + subscribe(*actual, element.elementNumber, element.pollActual, &element.actualOnChange);
		}
	}

	// a total of the same kind, the finer one first, on the element or the nearest parent that has one
	std::vector<std::uint16_t> totalDdis;
	if (element.ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointVolumePerAreaApplicationRate))
	{
		totalDdis = { static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalVolume_ml), static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalVolume_L) };
	}
	else if (element.ddi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointMassPerAreaApplicationRate))
	{
		totalDdis = { static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalMassGram_g), static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalMass_kg) };
	}
	else
	{
		totalDdis = { static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalCount) };
	}

	std::string totalText = "no total";
	element_hierarchy::any_in_chain(state.get_element_parents(), element.elementNumber, [&](std::uint16_t number) {
		auto level = element_by_number(pool, number);
		if (!level)
		{
			return true;
		}
		for (std::uint16_t ddi : totalDdis)
		{
			auto total = (element.totalDdi == 0) ? child_process_data(pool, *level, ddi) : nullptr;
			if (total)
			{
				element.totalDdi = ddi;
				element.totalElement = level->get_element_number();
				totalText = "total DDI " + std::to_string(ddi) + " on element " + std::to_string(element.totalElement) + " " + subscribe(*total, element.totalElement, element.pollTotal, &element.totalOnChange);
			}
		}
		return element.totalDdi != 0; // found, else on to the parent
	});

	// working width (DDI 67, usually on the boom) and area (DDI 116), each on the element or the nearest parent that
	// has it (see PROTOCOL.md "Width and area"); without them the TC uses the sections' widths and counts the area itself
	auto findUp = [&](std::uint16_t ddi, bool &found, std::uint16_t &foundElement, bool &poll, const char *name) -> std::string {
		std::string text = std::string("no ") + name + " (TC works it out)";
		element_hierarchy::any_in_chain(state.get_element_parents(), element.elementNumber, [&](std::uint16_t number) {
			auto search = element_by_number(pool, number);
			if (!search)
			{
				return true;
			}
			auto processData = child_process_data(pool, *search, ddi);
			if (processData)
			{
				found = true;
				foundElement = search->get_element_number();
				text = std::string(name) + " DDI " + std::to_string(ddi) + " on element " + std::to_string(foundElement) + " " + subscribe(*processData, foundElement, poll);
			}
			return found; // found, else on to the parent
		});
		return text;
	};
	const std::string widthText = findUp(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkingWidth), element.hasWidth, element.widthElement, element.pollWidth, "width");
	const std::string areaText = findUp(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::TotalArea), element.hasArea, element.areaElement, element.pollArea, "area");

	log("Rate") << "Element " << element.elementNumber << " \"" << element.designator << "\": " << actualText << ", " << totalText << std::endl;
	log("Rate") << "Element " << element.elementNumber << " \"" << element.designator << "\": " << widthText << ", " << areaText << std::endl;
}

void MyTCServer::set_ground_speed_mm_s(std::int32_t speedMmPerSecond)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	groundSpeedMmPerSecond = speedMmPerSecond;
}

void MyTCServer::load_tasks(const std::filesystem::path &directory)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	taskTotals.load(directory);
}

void MyTCServer::set_open_field(const std::string &name)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	taskTotals.set_open_field(name);
}

void MyTCServer::set_totals_active_without_task(bool on)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	taskTotals.set_active_without_task(on);
}

void MyTCServer::update_task_totals()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	if (statusSentBeforeTotalsChange)
	{
		return;
	}
	if (totalsBitStatusSent_ms)
	{
		if (!isobus::SystemTiming::time_expired_ms(*totalsBitStatusSent_ms, TaskTotals::STATUS_SENT_MS))
		{
			return;
		}
		totalsBitStatusSent_ms.reset();
	}
	for (const auto &message : taskTotals.update(isobus::SystemTiming::get_timestamp_ms()))
	{
		for (const auto &client : clients)
		{
			if (client.first->get_NAME().get_full_name() != message.client)
			{
				continue;
			}
			if (message.setValue)
			{
				if (!send_set_value(client.first, message.ddi, message.element, *message.setValue))
				{
					taskTotals.set_not_sent(message.client, message.element, message.ddi);
				}
			}
			else
			{
				send_request_value(client.first, message.ddi, message.element);
			}
			break;
		}
	}
	set_task_totals_active(taskTotals.is_active());
}

std::vector<std::uint64_t> MyTCServer::take_refused_restores()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return taskTotals.take_refused_restores();
}

bool MyTCServer::take_client_connected()
{
	return std::exchange(clientConnected, false);
}

TaskStore MyTCServer::get_task_store() const
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return taskTotals.get_store();
}

std::optional<ShownTask> MyTCServer::shown_task() const
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return taskTotals.shown_task();
}

std::optional<std::string> MyTCServer::interrupted_field() const
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return taskTotals.interrupted_field();
}

bool MyTCServer::set_task_finished(std::size_t index, bool finished)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return taskTotals.set_task_finished(index, finished);
}

void MyTCServer::set_office_folder(const std::string &folder)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	taskTotals.set_office_folder(folder);
}

std::optional<Visit> MyTCServer::current_visit() const
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return taskTotals.current_visit();
}

bool MyTCServer::move_visit(const Visit &visit, const std::optional<OfficeLink> &to)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return taskTotals.move_visit(visit, to);
}

std::map<std::size_t, std::string> MyTCServer::read_times() const
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return taskTotals.read_times();
}

std::vector<RateChannelActuals> MyTCServer::get_rate_channel_actuals()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	const std::uint32_t now = isobus::SystemTiming::get_timestamp_ms();
	std::vector<RateChannelActuals> result;

	// each implement's own area count (used for elements without DDI 116): its width (DDI 67 if it reports it,
	// else the DDOP widths of the sections on) x the tractor's speed x time
	for (auto &client : clients)
	{
		std::int32_t widthMm = client.second.get_active_section_width_mm();
		for (const auto &element : client.second.get_rate_elements())
		{
			if (element.hasWidth && element.widthMs != 0)
			{
				widthMm = element.widthValue;
				break;
			}
		}
		client.second.add_fallback_area(widthMm, groundSpeedMmPerSecond, now);
	}

	for (std::uint8_t channel = 1; channel <= MAX_RATE_CHANNELS; channel++)
	{
		RateChannelActuals actuals;
		actuals.channel = channel;
		// width: each width element (or an implement's sections) once, so two bins on one boom count one boom and
		// implements side by side add up; area: per implement the largest of its elements' areas (its bins cover the
		// same ground), added up over implements
		std::vector<std::pair<isobus::ControlFunction *, std::uint32_t>> widthsCounted;
		std::int64_t widthSum = 0;
		bool widthSeen = false;
		std::map<isobus::ControlFunction *, std::int32_t> areaByClient;
		std::int64_t rateSum = 0;
		std::uint8_t rateCount = 0;
		// rate: weighted by each element's width (elements on one channel are side by side, each at the full rate), so
		// a 6 m boom at 100 and a 12 m boom at 130 give 120; the plain mean when any width is 0 or unknown
		double rateWeighted = 0;
		double rateWeight = 0;
		bool rateWidthMissing = false;
		std::int64_t totalSum = 0;
		bool totalSeen = false;
		std::vector<std::pair<isobus::ControlFunction *, std::uint32_t>> totalsCounted; // a parent's total once
		bool any158 = false;
		bool all158On = true;
		std::int32_t lowestOther = 3;
		bool noReply = false;
		bool modeSeen = false;

		for (auto &client : clients)
		{
			const std::uint64_t name = client.first->get_NAME().get_full_name();
			for (auto &element : client.second.get_rate_elements_mutable())
			{
				if (element.channel != channel)
				{
					continue;
				}
				actuals.elements++;

				// 158 = 1 only if every element with 158 reports 1, else the lowest other value; 288 from the first
				if (element.has158)
				{
					any158 = true;
					const RxGroup &group = client.second.get_rx_groups()[element.rxElement]; // the 158 the element is under
					const std::int32_t reported = (group.reported < 0) ? 0 : group.reported;
					if (reported != 1)
					{
						all158On = false;
						lowestOther = std::min(lowestOther, reported);
					}
					noReply = noReply || group.noReply;
					if (group.confirming)
					{
						actuals.states |= RateChannelState::Confirming; // ON or OFF, until answered or "no reply"
					}
				}
				if (element.rxState == RxState::Blocked)
				{
					actuals.states |= RateChannelState::Blocked;
				}
				if (element.rxState == RxState::NotReleased)
				{
					actuals.states |= RateChannelState::NotReleased;
				}
				if (element.heldRate)
				{
					actuals.states |= RateChannelState::HeldRate;
				}
				if (element.no158Last)
				{
					actuals.states |= RateChannelState::No158LastRate;
				}
				if (element.has288 && !modeSeen)
				{
					modeSeen = true;
					actuals.mode = static_cast<std::uint8_t>(std::max<std::int32_t>(0, std::min<std::int32_t>(element.modeReported, 255)));
				}
				// the default rate (on our board the operator's VT base rate), from the first element that has one: what
				// the implement applies when the channel hands back, so RateController can show it with VR off
				if (element.hasDefault && actuals.defaultRate < 0)
				{
					actuals.defaultRate = std::max<std::int32_t>(0, element.defaultRate);
				}
				// the rate's unit as the implement presents it (DVP), from the first element that declares one
				if (actuals.dvpText.empty() && !element.dvpText.empty())
				{
					actuals.dvpScale = element.dvpScale;
					actuals.dvpText = element.dvpText;
				}

				// values the implement only sends on request (none while quiet: implements are reconnecting; a total only
				// when the task totals aren't collecting it, as an answer carries no request and ours could take this one's)
				if (element.pollActual && !quiet && client.second.rateSubscribed)
				{
					send_request_value(client.first, element.actualDdi, element.elementNumber);
				}
				if (element.pollTotal && !quiet && client.second.rateSubscribed && taskTotals.allow_request_elsewhere(name, element.totalElement, element.totalDdi, now))
				{
					send_request_value(client.first, element.totalDdi, element.totalElement);
				}
				if (element.hasWidth && element.pollWidth && !quiet && client.second.rateSubscribed)
				{
					send_request_value(client.first, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkingWidth), element.widthElement);
				}
				if (element.hasArea && element.pollArea && !quiet && client.second.rateSubscribed && taskTotals.allow_request_elsewhere(name, element.areaElement, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::TotalArea), now))
				{
					send_request_value(client.first, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::TotalArea), element.areaElement);
				}

				// width and area are states, not rates: valid from the first value while the implement is connected
				const bool widthReported = element.hasWidth && element.widthMs != 0;
				const std::pair<isobus::ControlFunction *, std::uint32_t> widthKey(client.first.get(), widthReported ? element.widthElement : 0x10000u);
				if (std::find(widthsCounted.begin(), widthsCounted.end(), widthKey) == widthsCounted.end())
				{
					widthsCounted.push_back(widthKey);
					widthSum += widthReported ? element.widthValue : client.second.get_active_section_width_mm();
					widthSeen = true;
				}
				// an element with its own area (DDI 116) counts only once that has come: the fallback before it (width x
				// speed since the connection, from 0) made RateController take ~0 as its base and count the implement's
				// whole stored total again after every reconnect
				const bool areaPending = element.hasArea && element.areaMs == 0;
				if (!areaPending)
				{
					const std::int32_t area = element.hasArea ? element.areaValue : client.second.get_fallback_area_m2();
					auto areaEntry = areaByClient.find(client.first.get());
					if (areaEntry == areaByClient.end())
					{
						areaByClient[client.first.get()] = area;
					}
					else
					{
						areaEntry->second = std::max(areaEntry->second, area);
					}
				}

				if (element.actualDdi != 0 && element.actualMs != 0 && (element.actualOnChange || !isobus::SystemTiming::time_expired_ms(element.actualMs, RATE_ACTUAL_FRESH_MS)))
				{
					actuals.actualDdi = element.actualDdi;
					rateSum += element.actualValue;
					rateCount++;
					const std::int32_t rateWidthMm = widthReported ? element.widthValue : client.second.get_active_section_width_mm();
					if (rateWidthMm > 0)
					{
						rateWeighted += static_cast<double>(element.actualValue) * rateWidthMm;
						rateWeight += rateWidthMm;
					}
					else
					{
						rateWidthMissing = true;
					}
				}

				const std::pair<isobus::ControlFunction *, std::uint32_t> totalKey(client.first.get(), (static_cast<std::uint32_t>(element.totalElement) << 16) | element.totalDdi);
				if (element.totalDdi != 0 && element.totalMs != 0 && (element.totalOnChange || !isobus::SystemTiming::time_expired_ms(element.totalMs, RATE_ACTUAL_FRESH_MS)) &&
				    std::find(totalsCounted.begin(), totalsCounted.end(), totalKey) == totalsCounted.end())
				{
					totalsCounted.push_back(totalKey);
					// in mL, g or count: DDI 80 (L) and 81 (kg) x 1000
					std::int64_t value = element.totalValue;
					std::uint16_t fineDdi = element.totalDdi;
					if (element.totalDdi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalVolume_L))
					{
						value *= 1000;
						fineDdi = static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalVolume_ml);
					}
					else if (element.totalDdi == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalMass_kg))
					{
						value *= 1000;
						fineDdi = static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ApplicationTotalMassGram_g);
					}
					actuals.totalDdi = fineDdi;
					totalSum += value;
					totalSeen = true;
				}
			}
		}

		if (rateCount > 0)
		{
			if (!rateWidthMissing && (rateWeight > 0))
			{
				actuals.rate = static_cast<std::int32_t>(std::llround(rateWeighted / rateWeight));
			}
			else
			{
				actuals.rate = static_cast<std::int32_t>(rateSum / rateCount);
			}
			actuals.flags |= 0x01;
		}
		if (totalSeen)
		{
			actuals.total = static_cast<std::int32_t>(std::min<std::int64_t>(totalSum, INT32_MAX));
			actuals.flags |= 0x02;
		}
		if (any158)
		{
			const std::int32_t state = all158On ? 1 : lowestOther;
			actuals.flags |= static_cast<std::uint8_t>((state & 0x03) << 2);
			actuals.flags |= 0x10;
		}
		if (noReply)
		{
			actuals.flags |= 0x20;
		}
		if (widthSeen)
		{
			actuals.widthMm = static_cast<std::int32_t>(std::max<std::int64_t>(0, std::min<std::int64_t>(widthSum, INT32_MAX)));
			actuals.flags |= 0x40;
		}
		if (!areaByClient.empty())
		{
			std::int64_t areaSum = 0;
			for (const auto &entry : areaByClient)
			{
				areaSum += std::max<std::int32_t>(0, entry.second);
			}
			actuals.areaM2 = static_cast<std::int32_t>(std::min<std::int64_t>(areaSum, INT32_MAX));
			actuals.flags |= 0x80;
		}

		// log width / area: when they become valid or are lost, on a width change over 1 %, and at most every 30 s
		// while the area changes
		const std::uint8_t widthAreaFlags = actuals.flags & 0xC0;
		const std::int32_t loggedWidth = widthLoggedMm[channel - 1];
		const bool widthChanged = std::abs(static_cast<std::int64_t>(actuals.widthMm) - loggedWidth) * 100 > std::max<std::int64_t>(loggedWidth, 100);
		const bool areaDue = (actuals.areaM2 != areaLoggedM2[channel - 1]) && isobus::SystemTiming::time_expired_ms(widthAreaLoggedMs[channel - 1], 30000);
		if (widthAreaFlags != widthAreaLoggedFlags[channel - 1] || (widthAreaFlags != 0 && (widthChanged || areaDue)))
		{
			if (widthAreaFlags == 0)
			{
				log("Rate") << "Channel " << int(channel) << ": no width / area" << std::endl;
			}
			else
			{
				log("Rate") << "Channel " << int(channel) << ": width " << actuals.widthMm << " mm, area " << std::fixed << std::setprecision(2)
				            << (actuals.areaM2 / 10000.0) << " ha" << std::defaultfloat << std::endl;
			}
			widthAreaLoggedFlags[channel - 1] = widthAreaFlags;
			widthLoggedMm[channel - 1] = actuals.widthMm;
			areaLoggedM2[channel - 1] = actuals.areaM2;
			widthAreaLoggedMs[channel - 1] = now;
		}

		// every channel RC announced (0xF4 DDI != 0), with elements = 0 when none are matched, so RC can tell
		// "TC there, nothing matched" from "no TC"; and once more after a channel loses its elements
		const bool hasElements = actuals.elements > 0;
		const bool announced = rateChannels[channel - 1].infoReceived && rateChannels[channel - 1].infoDdi != 0;
		if (hasElements || announced || actualsReported[channel - 1])
		{
			result.push_back(actuals);
		}
		if (hasElements != actualsReported[channel - 1])
		{
			log("Rate") << "Channel " << int(channel) << ": " << (hasElements ? "reporting actuals to RateController" : "no elements, actuals stopped") << std::endl;
		}
		actualsReported[channel - 1] = hasElements;
	}
	return result;
}

// A source as the operator sees it: the number only, as RC can name a product after the elements on it ("Bin 1: no rate
// from Bin 1")
static std::string rate_source_text(std::uint8_t source)
{
	return "Source " + std::to_string(source);
}

void MyTCServer::match_rate_elements()
{
	for (auto &client : clients)
	{
		match_rate_elements(client.first, client.second, false);
	}
}

void MyTCServer::match_rate_elements(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, bool reportAll)
{
	const std::vector<RateElement> elements = state.get_rate_elements(); // a copy: channels are set below
	for (std::size_t i = 0; i < elements.size(); i++)
	{
		const RateElement &element = elements[i];

		// the operator's choice (a rate source page, RateController's 0xF7), else the channel of the element's type:
		// exactly one is a match, two or more need a choice
		std::uint8_t count = 0;
		std::string sameType;
		AutoBlock block = AutoBlock::None;
		std::string blocker;
		const std::uint8_t channel = resolve_rate_source(state, element, count, sameType, block, blocker);
		const bool changed = (channel != element.channel);
		const bool held = (channel != 0) && (block != AutoBlock::None); // kept only while its implement is applying
		if (held && !element.autoHeld)
		{
			log("Rate") << rate_element_text(element) << ": keeps channel " << int(channel) << " while applying, then assignment needed" << std::endl;
		}
		state.get_rate_elements_mutable()[i].autoHeld = held;

		if (changed)
		{
			RateElement &live = state.get_rate_elements_mutable()[i];
			if (element.channel != 0 && live.rxWanted == 1)
			{
				// leaves its channel: back to its own rate (never a 0 setpoint); it stays in its 158 group, so the hand-back is
				// confirmed, and it is BLOCKED while another element holds the shared 158 on
				hand_back_rate_element(client, live, RxState::Off);
			}
			live.channel = channel;

			const RateChannel &rate = rateChannels[channel == 0 ? 0 : channel - 1];
			// off the map first: the channel keeps its last setpoint (lastReceivedMs, the value) after RC goes off the map
			// or restarts, so an element joining then was started on the last zone's rate instead of its default
			if (channel != 0 && rate.vrOn && rate.offMap && !rate.lost)
			{
				// joins a channel that is off the map: RC's OffMap acts only on the elements already there (only the
				// first acts), and RC sends its 0xF2 before its 0xF4, so an element matched at start-up off the map
				// stayed handed back (158 = 0) instead of going to its default rate
				const std::string how = rate_element_to_default(client, live, RxState::Default);
				log("Rate") << rate_element_text(live) << ": joins channel " << int(channel) << " off the map, " << how << std::endl;
			}
			else if (channel != 0 && rate.vrOn && rate.lastReceivedMs != 0 && !rate.lost && rate.ddi == element.ddi)
			{
				start_rate_element(client, live, rate); // the channel's rate at once, as a fresh request
			}
		}

		if (changed || reportAll)
		{
			const std::string elementText = "Element " + std::to_string(element.elementNumber) + " \"" + element.designator + "\" (DDI " + std::to_string(element.ddi) + ")";
			std::string logText;
			std::string messageText;
			if (channel != 0)
			{
				logText = elementText + " -> channel " + std::to_string(channel) + " \"" + rateChannels[channel - 1].name + "\"" + (element.assignMode == RateAssignMode::Source ? " (chosen)" : "");
				messageText = element.designator + " -> " + rate_source_text(channel);
			}
			else if (element.assignMode == RateAssignMode::None)
			{
				logText = elementText + ": no rate source (set to None)";
				messageText = element.designator + ": no rate source";
			}
			else if (element.assignMode == RateAssignMode::Source)
			{
				logText = elementText + ": chosen source " + std::to_string(element.assignSource) + " is not in use or not this type";
				messageText = element.designator + ": " + rate_source_text(element.assignSource) + " not available";
			}
			else if (block == AutoBlock::SeveralSources)
			{
				logText = elementText + ": channels " + sameType + " are the same type, assignment needed";
				messageText = element.designator + ": assignment needed";
			}
			else if (block == AutoBlock::SameTypeAuto)
			{
				logText = elementText + ": same type as \"" + blocker + "\", also on Auto, assignment needed";
				messageText = element.designator + ": assignment needed";
			}
			else if (block == AutoBlock::SourceTaken)
			{
				logText = elementText + ": channel " + sameType + " already feeds \"" + blocker + "\", assignment needed";
				messageText = element.designator + ": assignment needed";
			}
			else if (block == AutoBlock::Settling)
			{
				logText = elementText + ": on Auto, waits for RateController's channels";
			}
			else
			{
				logText = elementText + ": no RateController product of this type";
				messageText = element.designator + ": no RC product of this type";
			}
			log("Rate") << logText << std::endl;
			// without a channel, shown on AOG only once RC's channels are known: an AOG user without RateController sees nothing
			if (!messageText.empty() && (channel != 0 || (rcHeard && isobus::SystemTiming::time_expired_ms(rcHeardMs, RC_INFO_SETTLE_MS))))
			{
				pendingRateMessages.push_back(messageText);
			}
		}
	}
}

std::uint8_t MyTCServer::resolve_rate_source(const ClientState &owner, const RateElement &element, std::uint8_t &autoCandidates, std::string &sameType, AutoBlock &block, std::string &blocker) const
{
	std::uint8_t match = 0;
	autoCandidates = 0;
	sameType.clear();
	block = AutoBlock::None;
	blocker.clear();
	for (std::uint8_t channel = 1; channel <= MAX_RATE_CHANNELS; channel++)
	{
		if (rate_channel_ddi(channel) == element.ddi)
		{
			match = channel;
			autoCandidates++;
			sameType += (sameType.empty() ? "" : ", ") + std::to_string(channel) + " \"" + rateChannels[channel - 1].name + "\"";
		}
	}

	std::uint8_t result = 0;
	switch (element.assignMode)
	{
		case RateAssignMode::Source:
			if ((element.assignSource >= 1) && (element.assignSource <= MAX_RATE_CHANNELS) && (rate_channel_ddi(element.assignSource) == element.ddi))
			{
				result = element.assignSource;
			}
			break;

		case RateAssignMode::None:
			break;

		default:
			if (autoCandidates > 1)
			{
				block = AutoBlock::SeveralSources;
			}
			else if (autoCandidates == 1)
			{
				// Auto never puts two elements of one type on one source, on any connected implement: another element of
				// this type on Auto too, or with this source chosen, leaves this one for the operator (or RateController)
				// to choose. Judged by modes and chosen sources only, never by the channels set so far, so the result
				// doesn't depend on the order the implements are matched in.
				for (const auto &client : clients)
				{
					for (const auto &other : client.second.get_rate_elements())
					{
						const bool self = (&client.second == &owner) && (other.elementNumber == element.elementNumber) && (other.ddi == element.ddi);
						if (self || (other.ddi != element.ddi))
						{
							continue;
						}
						if ((other.assignMode == RateAssignMode::Source) && (other.assignSource == match))
						{
							block = AutoBlock::SourceTaken; // wins over SameTypeAuto: the source has an owner
							blocker = rate_element_label(client.second, other);
						}
						else if ((other.assignMode == RateAssignMode::Auto) && (block == AutoBlock::None))
						{
							block = AutoBlock::SameTypeAuto;
							blocker = rate_element_label(client.second, other);
						}
					}
				}
				result = (block == AutoBlock::None) ? match : 0;
			}

			// Applying: the rate doesn't change in the middle of a pass because another implement connected or a second source
			// of the type appeared, as an operator's change is refused then. The element keeps the channel it is on until its
			// implement stops (update_rate_setpoints matches again), unless another element has chosen that channel: both
			// would get its rate.
			if ((block != AutoBlock::None) && (element.channel != 0) && (rate_channel_ddi(element.channel) == element.ddi) && owner.is_applying())
			{
				bool chosenByAnother = false;
				for (const auto &client : clients)
				{
					for (const auto &other : client.second.get_rate_elements())
					{
						chosenByAnother |= (other.ddi == element.ddi) && (other.assignMode == RateAssignMode::Source) && (other.assignSource == element.channel);
					}
				}
				result = chosenByAnother ? 0 : element.channel;
			}

			// RC has just started or come back: its channels may still be the old ones or incomplete, so no new source yet
			if (rcSettling && (result != 0) && (result != element.channel))
			{
				result = 0;
				block = AutoBlock::Settling;
			}
			break;
	}
	return result;
}

std::string MyTCServer::rate_element_label(const ClientState &owner, const RateElement &element) const
{
	std::string result = element.designator;
	if (clients.size() > 1)
	{
		// by NAME, as get_rate_assignments numbers them
		std::uint64_t ownName = 0;
		for (const auto &client : clients)
		{
			if (&client.second == &owner)
			{
				ownName = client.first->get_NAME().get_full_name();
			}
		}
		std::uint8_t index = 1;
		for (const auto &client : clients)
		{
			if (client.first->get_NAME().get_full_name() < ownName)
			{
				index++;
			}
		}
		result += " (" + std::to_string(index) + ")";
	}
	return result;
}

void MyTCServer::match_rate_elements_after_client_change()
{
	log("Rate") << "Implements changed: rate sources matched again" << std::endl;
	match_rate_elements();
}

void MyTCServer::load_rate_assignments(std::uint64_t clientName, ClientState &state)
{
	const std::string fileName = std::to_string(clientName) + "/rate_assignments.json";
	state.storedAbsentAssignments.clear();
	try
	{
		std::ifstream file(Settings::get_filename_path(fileName));
		if (file.is_open())
		{
			const auto data = nlohmann::json::parse(file);
			for (const auto &entry : data.value("elements", nlohmann::json::array()))
			{
				const std::uint16_t elementNumber = entry.value("element", static_cast<std::uint16_t>(0xFFFF));
				const std::uint16_t ddi = entry.value("ddi", static_cast<std::uint16_t>(0));
				const std::string mode = entry.value("mode", std::string("auto"));
				const std::uint8_t source = entry.value("source", static_cast<std::uint8_t>(0));

				bool found = false;
				bool sameElementOtherDdi = false;
				for (auto &element : state.get_rate_elements_mutable())
				{
					if (element.elementNumber != elementNumber)
					{
						continue;
					}
					if (element.ddi != ddi)
					{
						sameElementOtherDdi = true;
						continue;
					}
					found = true;
					if (mode == "none")
					{
						element.assignMode = RateAssignMode::None;
						element.assignSource = 0;
					}
					else if ((mode == "source") && (source >= 1) && (source <= MAX_RATE_CHANNELS))
					{
						element.assignMode = RateAssignMode::Source;
						element.assignSource = source;
					}
					log("Rate") << rate_element_text(element) << " (DDI " << element.ddi << "): stored rate source "
					            << (element.assignMode == RateAssignMode::None ? std::string("None") : (element.assignMode == RateAssignMode::Source ? std::to_string(element.assignSource) : std::string("Auto"))) << std::endl;
				}
				if (!found)
				{
					// kept in the file: when the element is back (with this DDI) it gets its choice again, not Auto
					state.storedAbsentAssignments.push_back(entry.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace));
					log("Rate") << "Stored rate source for element " << elementNumber << " (DDI " << ddi << ") kept for later: "
					            << (sameElementOtherDdi ? "the element's rate DDI is another now" : "the element is not in the pool") << std::endl;
				}
			}
		}
	}
	catch (const std::exception &e)
	{
		log("Rate") << "Could not read " << fileName << ": " << e.what() << "; all elements on Auto" << std::endl;
		for (auto &element : state.get_rate_elements_mutable())
		{
			element.assignMode = RateAssignMode::Auto;
			element.assignSource = 0;
		}
		state.storedAbsentAssignments.clear();
	}
}

void MyTCServer::save_rate_assignments(std::uint64_t clientName, const ClientState &state)
{
	const std::string fileName = std::to_string(clientName) + "/rate_assignments.json";
	nlohmann::json elements = nlohmann::json::array();
	for (const auto &element : state.get_rate_elements())
	{
		if (element.assignMode == RateAssignMode::Auto)
		{
			continue;
		}
		nlohmann::json entry;
		entry["element"] = element.elementNumber;
		entry["ddi"] = element.ddi;
		entry["designator"] = element.designator;
		entry["mode"] = (element.assignMode == RateAssignMode::None) ? "none" : "source";
		if (element.assignMode == RateAssignMode::Source)
		{
			entry["source"] = element.assignSource;
			entry["sourceName"] = rateChannels[element.assignSource - 1].name; // for the reader and the log only: the number is what counts
		}
		elements.push_back(entry);
	}
	for (const auto &absent : state.storedAbsentAssignments)
	{
		elements.push_back(nlohmann::json::parse(absent, nullptr, false)); // read from the file, so it parses
	}

	// to a temporary file, then renamed over the old one (as settings.json): a failed write never leaves it empty. A
	// designator that isn't valid UTF-8 (a Latin-1 "Dünger") is written with U+FFFD: only the element number and DDI count
	const std::filesystem::path path(Settings::get_filename_path(fileName));
	std::filesystem::path temporaryPath = path;
	temporaryPath += ".tmp";
	std::error_code error;
	try
	{
		const std::string text = nlohmann::json{ { "elements", elements } }.dump(4, ' ', false, nlohmann::json::error_handler_t::replace);
		std::ofstream file(temporaryPath, std::ios::out | std::ios::trunc);
		bool written = file.is_open();
		if (written)
		{
			file << text << std::endl;
			file.close();
			written = !file.fail();
		}
		if (written)
		{
			std::filesystem::rename(temporaryPath, path, error); // replaces the old file, also on Windows
			written = !error;
		}
		if (!written)
		{
			log("Rate") << "Could not write " << fileName << (error ? ": " + error.message() : std::string()) << "; the stored file is unchanged" << std::endl;
			std::filesystem::remove(temporaryPath, error);
		}
	}
	catch (const std::exception &e)
	{
		log("Rate") << "Could not write " << fileName << ": " << e.what() << "; the stored file is unchanged" << std::endl;
		std::filesystem::remove(temporaryPath, error);
	}
}

std::string MyTCServer::format_rate(std::uint16_t ddi, std::int32_t value, std::uint8_t vtUnits)
{
	constexpr double HA_PER_AC = 0.40468564224;
	const bool acres = (vtUnits != 0xFF) && (((vtUnits >> 4) & 3) == 1);
	double shown = 0.0;
	std::string unit;
	switch (ddi)
	{
		case 1: // 0.01 mm3/m2 per bit = 0.0001 L/ha
		{
			const std::uint8_t volume = (vtUnits == 0xFF) ? 0 : ((vtUnits >> 2) & 3);
			const double litresPerHa = value * 0.0001;
			const double litresPerArea = acres ? litresPerHa * HA_PER_AC : litresPerHa;
			if (volume == 1)
			{
				shown = litresPerArea / 4.54609;
				unit = "imp gal";
			}
			else if (volume == 2)
			{
				shown = litresPerArea / 3.785411784;
				unit = "gal";
			}
			else
			{
				shown = litresPerArea;
				unit = "L";
			}
		}
		break;

		case 6: // mg/m2 = 0.01 kg/ha
		{
			const std::uint8_t mass = (vtUnits == 0xFF) ? 0 : (vtUnits & 3);
			const double kgPerArea = acres ? value * 0.01 * HA_PER_AC : value * 0.01;
			if ((mass == 1) || (mass == 2))
			{
				shown = kgPerArea / 0.45359237;
				unit = "lb";
			}
			else
			{
				shown = kgPerArea;
				unit = "kg";
			}
		}
		break;

		case 11: // 0.001 /m2 per bit = 10 /ha
			shown = acres ? value * 10.0 * HA_PER_AC : value * 10.0;
			break;

		default:
			return std::to_string(value);
	}

	std::ostringstream text;
	const double magnitude = std::fabs(shown);
	text << std::fixed << std::setprecision(magnitude >= 100.0 ? 0 : (magnitude >= 10.0 ? 1 : 2)) << shown << (unit.empty() ? "" : " ") << unit << (acres ? "/ac" : "/ha");
	return text.str();
}

bool MyTCServer::can_ask_again(ClientState &state, const RateElement &element) const
{
	if ((element.channel == 0) || quiet)
	{
		return false;
	}
	const bool noReply = element.has158 && state.get_rx_groups()[element.rxElement].noReply;
	if ((element.rxState != RxState::Refused) && !noReply)
	{
		return false;
	}
	if (element.has158 && (state.get_rx_groups()[element.rxElement].reported == 3))
	{
		return false; // not installed (turned off on the implement): asking again gets 3 again
	}
	const RateChannel &rate = rateChannels[element.channel - 1];
	return rate.vrOn && !rate.lost && (rate.offMap || ((rate.lastReceivedMs != 0) && (rate.ddi == element.ddi)));
}

bool MyTCServer::ask_again_element(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, RateElement &element)
{
	if (!can_ask_again(state, element))
	{
		return false;
	}
	const RateChannel &rate = rateChannels[element.channel - 1];
	log("Rate") << rate_element_text(element) << ": asked again for prescription control (operator)" << std::endl;
	if (rate.offMap)
	{
		rate_element_to_default(client, element, RxState::Default); // off the map: not the last zone rate
	}
	else
	{
		start_rate_element(client, element, rate);
	}
	return true;
}

bool MyTCServer::ask_again(std::uint64_t clientName, std::uint16_t elementNumber, std::uint16_t ddi)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	for (auto &client : clients)
	{
		if (client.first->get_NAME().get_full_name() != clientName)
		{
			continue;
		}
		for (auto &element : client.second.get_rate_elements_mutable())
		{
			if ((element.elementNumber == elementNumber) && (element.ddi == ddi))
			{
				return ask_again_element(client.first, client.second, element);
			}
		}
	}
	return false;
}

std::size_t MyTCServer::ask_again_all()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	std::size_t asked = 0;
	for (auto &client : clients)
	{
		for (auto &element : client.second.get_rate_elements_mutable())
		{
			if (ask_again_element(client.first, client.second, element))
			{
				asked++;
			}
		}
	}
	return asked;
}

void MyTCServer::rate_row_texts(ClientState &state, const RateElement &element, RateAssignmentRow &row, std::uint8_t vtUnits)
{
	const RateChannel *rate = (element.channel != 0) ? &rateChannels[element.channel - 1] : nullptr;
	const bool hasSetpoint = rate && (rate->lastReceivedMs != 0) && (rate->ddi == element.ddi);
	const std::string defaultText = element.hasDefault ? "Default " + format_rate(element.ddi, element.defaultRate, vtUnits) : std::string("Default rate");
	const std::string lastText = hasSetpoint ? "Last " + format_rate(element.ddi, rate->value, vtUnits) : std::string("Last rate");
	const std::string sourceName = rate_source_text(element.channel);
	const std::string who = row.label + ": ";

	// the member of the same 158 that holds it on (for BLOCKED)
	std::string holder = "another element";
	if (element.has158)
	{
		for (const auto &member : state.get_rate_elements())
		{
			if (member.has158 && (member.rxElement == element.rxElement) && (member.rxWanted == 1) && (member.rxState != RxState::Refused) && (&member != &element))
			{
				holder = member.designator;
				break;
			}
		}
	}

	row.now = "--";
	row.hint.clear();
	if (row.notInstalled)
	{
		// the implement reports 158 = 3 (e.g. the element turned off on its own screen): not a refusal "Ask again" can undo
		row.now = "Disabled";
		row.hint = who + "turned off on the implement. Turn it on there.";
		return;
	}
	if ((element.channel == 0) && (element.rxState != RxState::Blocked) && (element.rxState != RxState::NotReleased))
	{
		// no source: None, a chosen source not available, or Auto finding none (the warning line says which). Blocked and
		// NotReleased are shown without a source too: the implement isn't on its own rate then
		return;
	}

	switch (element.rxState)
	{
		case RxState::Starting:
		case RxState::Active:
			row.now = hasSetpoint ? "Map " + format_rate(element.ddi, rate->value, vtUnits) : std::string("Map");
			break;

		case RxState::Default:
			row.now = defaultText;
			break;

		case RxState::Fallback:
			if (element.hasDefault)
			{
				row.now = defaultText;
				row.hint = who + "no rate from " + sourceName + ", so it's on its default rate. Check the rate source.";
			}
			else if (element.no158Last)
			{
				row.now = lastText;
				row.hint = who + "no rate from " + sourceName + ", so it keeps the last rate. Check the rate source.";
			}
			else
			{
				row.now = "Own rate";
				row.hint = who + "no rate from " + sourceName + ", so it uses its own rate. Check the rate source.";
			}
			break;

		case RxState::Refused:
			if (row.noReply)
			{
				row.now = "No reply";
				row.hint = who + "the implement doesn't answer. Check its connection, then press Ask again.";
			}
			else if (row.rxError)
			{
				row.now = "Error";
				row.hint = who + "the implement reports a rate control error. Check its screen.";
			}
			else
			{
				row.now = "Refused";
				row.hint = who + "the implement turned rate control off and uses its own rate. Turn it on at the implement, then press Ask again.";
			}
			break;

		case RxState::Blocked:
			row.now = element.hasDefault ? defaultText : lastText;
			row.hint = who + "shares rate control with " + holder + ", so it " + (element.hasDefault ? "stays on its default rate" : "keeps the last rate") +
			  ". To use the implement's own rate, set " + holder + " to None too.";
			break;

		case RxState::NotReleased:
			row.now = element.hasDefault ? defaultText : lastText;
			row.hint = who + "the implement kept rate control" + (element.hasDefault ? std::string() : std::string(" and keeps the last rate")) + ". Turn it off on its screen.";
			break;

		default: // OFF
			if (element.no158Last)
			{
				row.now = lastText;
				row.hint = who + "the implement can't turn rate control off, so it keeps the last rate. Set its rate on its screen.";
			}
			else
			{
				row.now = "Own rate";
			}
			break;
	}
}

RateAssignmentSnapshot MyTCServer::get_rate_assignments(std::uint8_t vtUnits)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	RateAssignmentSnapshot snapshot;
	for (std::uint8_t channel = 1; channel <= MAX_RATE_CHANNELS; channel++)
	{
		const RateChannel &rate = rateChannels[channel - 1];
		RateSourceInfo source;
		source.id = channel;
		source.name = rate.name;
		source.ddi = rate_channel_ddi(channel);
		source.hasSetpoint = rate.vrOn && (rate.lastReceivedMs != 0) && !rate.lost;
		source.setpoint = rate.value;
		snapshot.sources.push_back(source);
	}

	// by NAME, not the map's pointer order, so the (1) / (2) labels stay the same after a restart
	std::vector<decltype(clients)::value_type *> ordered;
	for (auto &client : clients)
	{
		ordered.push_back(&client);
	}
	std::sort(ordered.begin(), ordered.end(), [](const auto *a, const auto *b) { return a->first->get_NAME().get_full_name() < b->first->get_NAME().get_full_name(); });

	std::uint8_t clientIndex = 0;
	const bool several = clients.size() > 1;
	for (auto *entry : ordered)
	{
		auto &client = *entry;
		clientIndex++;
		const bool applying = client.second.is_applying();
		for (const auto &element : client.second.get_rate_elements())
		{
			RateAssignmentRow row;
			row.clientName = client.first->get_NAME().get_full_name();
			row.clientIndex = clientIndex;
			row.elementNumber = element.elementNumber;
			row.ddi = element.ddi;
			row.designator = element.designator;
			row.label = several ? element.designator + " (" + std::to_string(clientIndex) + ")" : element.designator;
			row.mode = element.assignMode;
			row.source = element.assignSource;
			row.resolved = element.channel;
			std::string sameType;
			resolve_rate_source(client.second, element, row.autoCandidates, sameType, row.autoBlock, row.takenBy);
			row.rxState = element.rxState;
			if (element.has158)
			{
				const RxGroup &group = client.second.get_rx_groups()[element.rxElement];
				row.noReply = (element.rxState == RxState::Refused) && group.noReply;
				row.rxError = (element.rxState == RxState::Refused) && (group.reported == 2);
				row.notInstalled = (group.reported == 3);
			}
			row.heldRate = element.heldRate;
			row.applying = applying;
			row.canAskAgain = can_ask_again(client.second, element);
			rate_row_texts(client.second, element, row, vtUnits);
			snapshot.rows.push_back(row);
		}
	}

	auto unavailableProblem = [](const RateAssignmentRow &row) {
		const bool unavailable = (row.mode == RateAssignMode::Source) && (row.resolved == 0);
		return unavailable ? row.label + ": " + rate_source_text(row.source) + " not available" : std::string();
	};
	// an Auto row with no source although sources of its type are in use: several sources, another element of its type
	// on Auto too (any implement), or the only source chosen by another element
	auto autoProblem = [&snapshot](const RateAssignmentRow &row) {
		std::string text;
		if ((row.mode == RateAssignMode::Auto) && ((row.autoBlock == AutoBlock::SeveralSources) || (row.autoBlock == AutoBlock::SameTypeAuto)))
		{
			text = row.label + ": choose a source";
			if (row.resolved != 0)
			{
				text += ". It keeps " + rate_source_text(row.resolved) + " until it stops applying";
			}
		}
		else if ((row.mode == RateAssignMode::Auto) && (row.autoBlock == AutoBlock::SourceTaken))
		{
			std::uint8_t taken = 0;
			for (const auto &source : snapshot.sources)
			{
				if ((taken == 0) && (source.ddi == row.ddi))
				{
					taken = source.id;
				}
			}
			text = row.label + ": " + rate_source_text(taken) + " already feeds " + row.takenBy;
		}
		return text;
	};
	auto setupProblem = [&](const RateAssignmentRow &row) {
		const std::string text = unavailableProblem(row);
		return text.empty() ? autoProblem(row) : text;
	};

	// blocked by another element of its 158 for want of a source: choosing one is what helps, not the other set to None
	for (auto &row : snapshot.rows)
	{
		if ((row.resolved == 0) && (row.rxState == RxState::Blocked) && !setupProblem(row).empty())
		{
			row.hint.clear();
		}
	}

	// the warning line: a row's hint, then the setup problems
	for (const auto &row : snapshot.rows)
	{
		if (snapshot.warning.empty())
		{
			snapshot.warning = row.hint;
		}
	}
	for (const auto &row : snapshot.rows)
	{
		if (snapshot.warning.empty())
		{
			snapshot.warning = unavailableProblem(row);
		}
	}
	for (const auto &row : snapshot.rows)
	{
		if (snapshot.warning.empty())
		{
			snapshot.warning = autoProblem(row);
		}
	}
	if (snapshot.rows.empty())
	{
		snapshot.warning = "No implement rate elements";
	}

	// the setup problems are each row's own hint too (a chosen source not available, an Auto row with no source), so a
	// page that shows the hint of a pressed row can show them; filled after the warning line, which keeps its order (a
	// row's problem before a setup problem)
	for (auto &row : snapshot.rows)
	{
		if (row.hint.empty())
		{
			row.hint = setupProblem(row);
		}
	}

	// the generation moves only when something a page shows changed
	std::ostringstream signature;
	for (const auto &source : snapshot.sources)
	{
		signature << int(source.id) << '|' << source.name << '|' << source.ddi << '|' << source.hasSetpoint << '|' << source.setpoint << ';';
	}
	for (const auto &row : snapshot.rows)
	{
		signature << row.clientName << '|' << row.label << '|' << row.elementNumber << '|' << row.ddi << '|' << int(row.mode) << '|' << int(row.source) << '|'
		          << int(row.resolved) << '|' << int(row.autoCandidates) << '|' << int(row.autoBlock) << '|' << row.takenBy << '|' << int(row.rxState) << '|' << row.noReply << row.rxError << row.heldRate
		          << row.notInstalled << row.applying << row.canAskAgain << '|' << row.now << '|' << row.hint << ';';
	}
	signature << snapshot.warning;
	std::string &lastSignature = assignmentSignatures[vtUnits]; // texts differ by units: compare with the same units' last call
	if (signature.str() != lastSignature)
	{
		lastSignature = signature.str();
		assignmentGeneration++;
	}
	snapshot.generation = assignmentGeneration;
	return snapshot;
}

std::string MyTCServer::rate_assign_result_text(RateAssignResult result)
{
	switch (result)
	{
		case RateAssignResult::Applying:
			return "Stop applying to change the source";
		case RateAssignResult::NotFound:
			return "The implement or element is gone";
		default:
			return std::string();
	}
}

RateAssignResult MyTCServer::set_rate_assignment(std::uint64_t clientName, std::uint16_t elementNumber, std::uint16_t ddi, RateAssignMode mode, std::uint8_t source)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	const bool validChoice = (mode == RateAssignMode::Auto) || (mode == RateAssignMode::None) ||
	  ((mode == RateAssignMode::Source) && (source >= 1) && (source <= MAX_RATE_CHANNELS));
	if (!validChoice)
	{
		return RateAssignResult::NotFound;
	}
	for (auto &client : clients)
	{
		if (client.first->get_NAME().get_full_name() != clientName)
		{
			continue;
		}
		for (auto &element : client.second.get_rate_elements_mutable())
		{
			if ((element.elementNumber != elementNumber) || (element.ddi != ddi))
			{
				continue;
			}

			const std::uint8_t newSource = (mode == RateAssignMode::Source) ? source : 0;
			const std::string elementText = rate_element_text(element) + " (DDI " + std::to_string(element.ddi) + ")";
			std::string choiceText = (mode == RateAssignMode::None) ? "None" : "Auto";
			if (mode == RateAssignMode::Source)
			{
				choiceText = std::to_string(newSource) + " \"" + rateChannels[newSource - 1].name + "\"";
			}
			const bool sourceChanged = (element.assignMode != mode) || (element.assignSource != newSource);
			if (!sourceChanged)
			{
				return RateAssignResult::Unchanged;
			}
			if (client.second.is_applying())
			{
				log("Rate") << elementText << ": rate source " << choiceText << " refused, the implement is applying (turn sections off)" << std::endl;
				return RateAssignResult::Applying;
			}
			element.assignMode = mode;
			element.assignSource = newSource;
			log("Rate") << elementText << ": rate source set to " << choiceText << std::endl;
			save_rate_assignments(clientName, client.second);
			match_rate_elements(); // every implement: the Auto rule looks at all of them
			return RateAssignResult::Done;
		}
	}
	return RateAssignResult::NotFound;
}

void MyTCServer::send_gnss_quality(std::uint8_t quality)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	constexpr auto DDI = isobus::DataDescriptionIndex::GNSSQuality;
	if (quiet)
	{
		return;
	}
	for (auto &client : clients)
	{
		if (client.second.has_element_number_for_ddi(DDI))
		{
			send_set_value(client.first, static_cast<std::uint16_t>(DDI), client.second.get_element_number_for_ddi(DDI), static_cast<std::int32_t>(quality));
		}
	}
}

void MyTCServer::send_guidance_track_data(const GuidanceTrackContext &ctx, std::optional<std::int32_t> lineDeviationMm)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	if (!ctx.valid || quiet)
	{
		return;
	}

	for (auto &client : clients)
	{
		auto &state = client.second;

		auto trySend = [&](isobus::DataDescriptionIndex ddi, std::int32_t value) {
			if (state.has_element_number_for_ddi(ddi))
			{
				send_set_value(client.first, static_cast<std::uint16_t>(ddi), state.get_element_number_for_ddi(ddi), value);
			}
		};

		const std::uint32_t sequenceNumber = state.update_guidance_track_sequence(ctx.actualTrackNumber, ctx.guidanceReferenceLineId);

		// Coherent ordering per the TRACK guideline:
		// 507 (sequence) -> 508 (ref line ID) -> 509 (actual track) -> 510 (right) -> 511 (left)
		trySend(isobus::DataDescriptionIndex::GuidanceTrackSequenceNumber, static_cast<std::int32_t>(sequenceNumber));
		trySend(isobus::DataDescriptionIndex::UniqueGuidanceReferenceLineID, static_cast<std::int32_t>(ctx.guidanceReferenceLineId));
		trySend(isobus::DataDescriptionIndex::ActualGuidanceTrackNumber, ctx.actualTrackNumber);
		trySend(isobus::DataDescriptionIndex::GuidanceTrackNumberToTheRight, ctx.trackNumberRight);
		trySend(isobus::DataDescriptionIndex::GuidanceTrackNumberToTheLeft, ctx.trackNumberLeft);
		if (ctx.swathWidthMm != 0)
		{
			trySend(isobus::DataDescriptionIndex::GuidanceLineSwathWidth, static_cast<std::int32_t>(ctx.swathWidthMm));
		}
		if (lineDeviationMm.has_value())
		{
			trySend(isobus::DataDescriptionIndex::GuidanceLineDeviation, *lineDeviationMm);
		}
	}
}

void MyTCServer::apply_track_control_state(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, bool enabled)
{
	constexpr auto DDI = isobus::DataDescriptionIndex::TrackControlState;
	// Only clients that agreed on a track control level get commanded.
	if (quiet || !state.is_track_negotiation_complete() || !state.has_element_number_for_ddi(DDI))
	{
		return;
	}
	// DDI 515 values: 0 = manual/off, 1 = automatic/on
	send_set_value(client, static_cast<std::uint16_t>(DDI), state.get_element_number_for_ddi(DDI), enabled ? 1 : 0);
	log("TC") << "Track control state=" << (enabled ? "On" : "Off") << std::endl;
}

void MyTCServer::send_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client, std::uint8_t ddiOffset, bool forceWorkState)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	std::uint8_t sectionOffset = ddiOffset * NUMBER_SECTIONS_PER_CONDENSED_MESSAGE;
	std::uint32_t value = 0;
	for (std::uint8_t i = 0; i < NUMBER_SECTIONS_PER_CONDENSED_MESSAGE; i++)
	{
		value |= (clients[client].get_section_setpoint_state(sectionOffset + i) << (2 * i));
	}

	// Modern ECU? (DDI 290  SetpointCondensedWorkState1_16 exists)
	std::uint16_t ddiTarget = static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointCondensedWorkState1_16) + ddiOffset;
	// Legacy ECU? (DDI 161  ActualCondensedWorkState1_16 exists and Settable)
	std::uint16_t ddiTargetLegacy = static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState1_16) + ddiOffset;
	if (clients[client].has_element_number_for_ddi(static_cast<isobus::DataDescriptionIndex>(ddiTarget)))
	{
		std::uint16_t elementNumber = clients[client].get_element_number_for_ddi(static_cast<isobus::DataDescriptionIndex>(ddiTarget));
		send_set_value(client, ddiTarget, elementNumber, value);

		bool setpointWorkState = clients[client].is_any_section_setpoint_on();
		if ((forceWorkState || (clients[client].get_setpoint_work_state() != setpointWorkState)) && clients[client].has_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointWorkState))
		{
			send_set_value(client, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointWorkState), clients[client].get_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointWorkState), setpointWorkState ? 1 : 0);
			clients[client].set_setpoint_work_state(setpointWorkState);
		}
		else if (!forceWorkState && !clients[client].has_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointWorkState))
		{
			log("TC Server") << "DDI 289 (SetpointWorkState) not available!" << std::endl;
		}
		return; // Modern condensed path complete
	}
	else if (clients[client].has_element_number_for_ddi(static_cast<isobus::DataDescriptionIndex>(ddiTargetLegacy)))
	{
		if (is_ddi_settable(client, ddiTargetLegacy))
		{
			send_set_value(client, ddiTargetLegacy, clients[client].get_element_number_for_ddi(static_cast<isobus::DataDescriptionIndex>(ddiTargetLegacy)), value);
		}
		else
		{
			log("TC Server") << "Legacy DDI " << ddiTargetLegacy << " (ActualCondensedWorkState) is not settable!" << std::endl;
		}
		return; // Legacy condensed path complete
	}
	else if (clients[client].uses_per_element_control())
	{
		// Per-element control: send setpoints to each section element individually (DDI 141 settable)
		std::uint16_t setpointDDI = clients[client].get_per_element_setpoint_ddi();
		for (std::uint8_t i = 0; i < NUMBER_SECTIONS_PER_CONDENSED_MESSAGE; i++)
		{
			std::uint8_t sectionIndex = sectionOffset + i;
			if (sectionIndex >= clients[client].get_number_of_sections())
			{
				break;
			}
			std::uint16_t elementNumber = clients[client].get_element_number_for_section(sectionIndex);
			if (elementNumber != 0)
			{
				std::uint8_t state = clients[client].get_section_setpoint_state(sectionIndex);
				send_set_value(client, setpointDDI, elementNumber, (state == SectionState::ON) ? 1 : 0);
			}
		}

		// Also send global work state on the boom/device element if DDI 289 is available
		bool setpointWorkState = clients[client].is_any_section_setpoint_on();
		if (forceWorkState || (clients[client].get_setpoint_work_state() != setpointWorkState))
		{
			if (clients[client].has_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointWorkState))
			{
				send_set_value(client,
				               static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointWorkState),
				               clients[client].get_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointWorkState),
				               setpointWorkState ? 1 : 0);
				clients[client].set_setpoint_work_state(setpointWorkState);
			}
		}
		return; // Per-element path complete
	}
	else
	{
		log("TC Server") << "No supported method to send section setpoint states! "
		                 << "Device has no DDI 290, 161 (settable), or 141 (settable)." << std::endl;
	}
}

void MyTCServer::set_group_overlapping_sections(bool enabled)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	groupOverlappingSections = enabled;
	update_aog_section_maps();
}

// The connector's Y offset (DDI 135): a fixed value in the DDOP, else the answer to a request, else 0
static std::int32_t connector_y_offset(ClientState &state)
{
	using namespace isobus::task_controller_object;
	auto &pool = state.get_pool();
	for (std::uint16_t i = 0; i < pool.size(); i++)
	{
		const auto element = std::dynamic_pointer_cast<DeviceElementObject>(pool.get_object_by_index(i));
		if (!element || (DeviceElementObject::Type::Connector != element->get_type()))
		{
			continue;
		}
		for (std::uint16_t child = 0; child < element->get_number_child_objects(); child++)
		{
			const auto property = std::dynamic_pointer_cast<DevicePropertyObject>(pool.get_object_by_id(element->get_child_object_id(child)));
			if (property && (property->get_ddi() == static_cast<std::uint16_t>(isobus::DataDescriptionIndex::DeviceElementOffsetY)))
			{
				return property->get_value();
			}
		}
		return state.get_geometry_value(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::DeviceElementOffsetY), element->get_element_number()).value_or(0);
	}
	return 0;
}

// e.g. "1->1, 2->(1-4), 3->(2,5)"
static std::string describe_aog_section_map(const section_layout::AogSectionMap &map)
{
	std::ostringstream text;
	for (std::size_t i = 0; i < map.aogSectionsForSection.size(); i++)
	{
		const auto &set = map.aogSectionsForSection[i];
		text << (i ? ", " : "") << (i + 1) << "->";
		const bool run = (set.size() > 1) && (static_cast<std::size_t>(set.back() - set.front()) + 1 == set.size());
		if (1 == set.size())
		{
			text << (set.front() + 1);
		}
		else if (run)
		{
			text << "(" << (set.front() + 1) << "-" << (set.back() + 1) << ")";
		}
		else
		{
			text << "(";
			for (std::size_t j = 0; j < set.size(); j++)
			{
				text << (j ? "," : "") << (set[j] + 1);
			}
			text << ")";
		}
	}
	return text.str();
}

void MyTCServer::update_aog_section_maps()
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	// Every implement with sections, cut together into strips at all their section edges (#136)
	std::vector<std::pair<std::shared_ptr<isobus::ControlFunction>, ClientState *>> implements;
	std::vector<section_layout::StripInput> inputs;
	for (auto &client : clients)
	{
		if (client.second.get_number_of_sections() > 0)
		{
			implements.emplace_back(client.first, &client.second);
			inputs.push_back({ client.second.get_section_geometry(), -connector_y_offset(client.second) });
		}
	}
	const auto layout = section_layout::fold_into_strips(inputs);

	std::ostringstream stripText;
	if (layout.ok)
	{
		stripText << layout.strips.size() << " AOG section(s) over " << implements.size() << " implement(s), from the left:";
		for (std::size_t s = 0; s < layout.strips.size(); s++)
		{
			stripText << (s ? "," : "") << " " << std::fixed << std::setprecision(2) << ((layout.strips[s].second - layout.strips[s].first) / 1000.0);
		}
		stripText << " m";
	}
	else
	{
		stripText << "no shared AOG sections: " << layout.reason;
	}
	if (stripText.str() != lastStripLayoutText)
	{
		lastStripLayoutText = stripText.str();
		log("TC Server") << "Geometry gives " << lastStripLayoutText
		                 << (layout.ok ? (groupOverlappingSections ? ", applied" : ", not applied: groupOverlappingSections is off") : "") << std::endl;
	}
	sharedAogSections = (groupOverlappingSections && layout.ok && !implements.empty()) ? std::optional<std::uint8_t>(static_cast<std::uint8_t>(layout.strips.size())) : std::nullopt;

	for (std::size_t k = 0; k < implements.size(); k++)
	{
		auto &client = implements[k].first;
		auto &state = *implements[k].second;
		const auto proposed = layout.ok ? layout.maps[k] : section_layout::group_overlapping_sections(state.get_section_geometry());
		if (proposed.aogSectionsForSection != state.get_proposed_aog_section_map().aogSectionsForSection)
		{
			// What the geometry says, logged whether or not it is applied
			state.set_proposed_aog_section_map(proposed);
			log("TC Server") << "Client " << client->get_NAME().get_full_name() << ": geometry gives " << static_cast<int>(proposed.numberOfAogSections)
			                 << " AOG section(s) for " << static_cast<int>(state.get_number_of_sections()) << " implement section(s) (" << describe_aog_section_map(proposed) << ")"
			                 << (proposed.grouped ? (groupOverlappingSections ? ", applied" : ", not applied: groupOverlappingSections is off") : "") << std::endl;
		}

		const auto map = groupOverlappingSections ? proposed : section_layout::identity_map(state.get_number_of_sections());
		if ((map.aogSectionsForSection == state.get_aog_section_map().aogSectionsForSection) && (map.reportsToAog == state.get_aog_section_map().reportsToAog))
		{
			continue;
		}
		state.set_aog_section_map(map);
		log("TC Server") << "Client " << client->get_NAME().get_full_name() << ": reporting " << static_cast<int>(map.numberOfAogSections)
		                 << " section(s) to AOG (" << describe_aog_section_map(map) << ")" << std::endl;
	}
}

std::optional<std::uint8_t> MyTCServer::get_shared_aog_sections() const
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return sharedAogSections;
}

void MyTCServer::send_owner_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client, bool forceWorkState)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	auto &state = clients[client];
	const std::uint16_t baseDdi = state.get_condensed_setpoint_base_ddi();
	for (const auto &owner : state.get_condensed_owners())
	{
		for (std::uint8_t block = 0; block * NUMBER_SECTIONS_PER_CONDENSED_MESSAGE < owner.count; block++)
		{
			std::uint32_t value = 0;
			for (std::uint8_t i = 0; i < NUMBER_SECTIONS_PER_CONDENSED_MESSAGE; i++)
			{
				const std::uint8_t local = block * NUMBER_SECTIONS_PER_CONDENSED_MESSAGE + i;
				const std::uint8_t sectionState = (local < owner.count) ? state.get_section_setpoint_state(owner.firstSection + local) : SectionState::NOT_INSTALLED;
				value |= (static_cast<std::uint32_t>(sectionState) << (2 * i));
			}
			send_set_value(client, static_cast<std::uint16_t>(baseDdi + block), owner.elementNumber, value);
		}
	}

	const bool setpointWorkState = state.is_any_section_setpoint_on();
	// Each boom with its own DDI 289 gets its own work state: on while any of its sections is. Sending DDI 289
	// to one element only would leave the other booms' work state (DDI 141) off, and their sections with it.
	bool ownWorkStates = false;
	for (const auto &owner : state.get_condensed_owners())
	{
		if (!owner.hasSetpointWorkState)
		{
			continue;
		}
		ownWorkStates = true;
		bool ownerOn = false;
		for (std::uint8_t i = 0; i < owner.count; i++)
		{
			ownerOn = ownerOn || (state.get_section_setpoint_state(owner.firstSection + i) == SectionState::ON);
		}
		if (state.update_owner_setpoint_work_state(owner.elementNumber, ownerOn) || forceWorkState)
		{
			send_set_value(client, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointWorkState), owner.elementNumber, ownerOn ? 1 : 0);
		}
	}
	if (ownWorkStates)
	{
		state.set_setpoint_work_state(setpointWorkState);
	}
	else if ((forceWorkState || (state.get_setpoint_work_state() != setpointWorkState)) && state.has_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointWorkState))
	{
		send_set_value(client, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointWorkState), state.get_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointWorkState), setpointWorkState ? 1 : 0);
		state.set_setpoint_work_state(setpointWorkState);
	}
}

void MyTCServer::send_section_control_state(std::shared_ptr<isobus::ControlFunction> client, bool enabled)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	if (clients[client].has_multiple_condensed_owners())
	{
		// Every boom has its own auto/manual switch
		for (std::uint16_t element : clients[client].get_section_control_state_elements())
		{
			send_set_value(client, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SectionControlState), element, enabled ? 1 : 0);
		}
		return;
	}
	send_set_value(client, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SectionControlState), clients[client].get_element_number_for_ddi(isobus::DataDescriptionIndex::SectionControlState), enabled ? 1 : 0);
}

bool MyTCServer::is_ddi_settable(std::shared_ptr<isobus::ControlFunction> client, std::uint16_t ddi)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	for (std::uint32_t i = 0; i < clients[client].get_pool().size(); i++)
	{
		auto object = clients[client].get_pool().get_object_by_index(i);
		if (object && object->get_object_type() == isobus::task_controller_object::ObjectTypes::DeviceProcessData)
		{
			auto processDataObject = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(object);
			if (processDataObject->get_ddi() == ddi)
			{
				return processDataObject->has_property(isobus::task_controller_object::DeviceProcessDataObject::PropertiesBit::Settable);
			}
		}
	}
	return false;
}
