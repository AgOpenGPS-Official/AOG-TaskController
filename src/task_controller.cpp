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

#include <algorithm>
#include <bitset>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>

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

bool ClientState::is_track_control_level_sent() const
{
	return trackControlLevelSent;
}

void ClientState::set_track_control_level_sent(bool sent)
{
	trackControlLevelSent = sent;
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

MyTCServer::MyTCServer(std::shared_ptr<isobus::InternalControlFunction> internalControlFunction,
                       isobus::TaskControllerServer::TaskControllerVersion version) :
  TaskControllerServer(internalControlFunction,
                       1, // AOG limits to 1 boom
                       64, // AOG limits to 16 sections of unique width but can be 64 by using zones
                       64, // 64 channels for position based control
                       isobus::TaskControllerOptions()
                         .with_implement_section_control(), // We support section control
                       version)
{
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
		}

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
		if (hasCondensedSetpoint)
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
	}
	else
	{
		log() << "Failed to deserialize device descriptor object pool." << std::endl;
		activationError = ObjectPoolActivationError::ThereAreErrorsInTheDDOP;
		objectPoolError = ObjectPoolErrorCodes::AnyOtherError;
		return false;
	}

	clients[partnerCF] = state;
	log("TC Server") << "Client " << partnerCF->get_NAME().get_full_name() << " registered successfully with "
	                 << static_cast<int>(state.get_number_of_sections()) << " sections." << std::endl;
	return true;
}

bool MyTCServer::change_designator(std::shared_ptr<isobus::ControlFunction>, std::uint16_t, const std::vector<std::uint8_t> &)
{
	return true;
}

bool MyTCServer::deactivate_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	clients.erase(partnerCF);
	uploadedPools.erase(partnerCF);
	return true;
}

bool MyTCServer::delete_device_descriptor_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF, ObjectPoolDeletionErrors &)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	clients.erase(partnerCF);
	uploadedPools.erase(partnerCF);
	return true;
}

bool MyTCServer::get_is_stored_device_descriptor_object_pool_by_structure_label(std::shared_ptr<isobus::ControlFunction>, const std::vector<std::uint8_t> &, const std::vector<std::uint8_t> &)
{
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
	clients.erase(partner);
	uploadedPools.erase(partner);
}

void MyTCServer::on_client_version_received(std::shared_ptr<isobus::ControlFunction> clientControlFunction, std::uint8_t version)
{
	log("TC Server") << "Client " << clientControlFunction->get_NAME().get_full_name()
	                 << " reported TC version " << static_cast<int>(version) << std::endl;
}

void MyTCServer::on_process_data_acknowledge(std::shared_ptr<isobus::ControlFunction> partner,
                                             std::uint16_t dataDescriptionIndex,
                                             std::uint16_t elementNumber,
                                             std::uint8_t errorCodesFromClient,
                                             ProcessDataCommands processDataCommand)
{
	// This callback lets you know when a client sends a process data acknowledge (PDACK) message to you
	log() << "Received process data acknowledge from client " << int(partner->get_address()) << " for DDI " << dataDescriptionIndex << " element " << elementNumber << " with error codes " << std::bitset<8>(errorCodesFromClient) << " and command " << static_cast<int>(processDataCommand) << std::endl;
}

bool MyTCServer::on_value_command(std::shared_ptr<isobus::ControlFunction> partner,
                                  std::uint16_t dataDescriptionIndex,
                                  std::uint16_t elementNumber,
                                  std::int32_t processDataValue,
                                  std::uint8_t &errorCodes)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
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

			for (std::uint_fast8_t i = 0; i < NUMBER_SECTIONS_PER_CONDENSED_MESSAGE; i++)
			{
				std::uint8_t sectionState = ((processDataValue >> (2 * i)) & 0x03);
				clients[partner].set_section_actual_state(i + sectionIndexOffset, sectionState);
				clients[partner].set_element_number_for_section(i + sectionIndexOffset, elementNumber);
			}
		}
		break;

		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SectionControlState):
		{
			clients[partner].set_section_control_enabled(processDataValue == 1);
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
			// also advertises Level 2 or 3.
			if (!state.is_track_control_level_sent() &&
			    state.has_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointTrackControlLevel))
			{
				const std::int32_t requestedLevel = (processDataValue & static_cast<int>(TrackControlLevel::Level1)) ? 1 : 0;
				send_set_value(partner,
				               static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointTrackControlLevel),
				               state.get_element_number_for_ddi(isobus::DataDescriptionIndex::SetpointTrackControlLevel),
				               requestedLevel);
				state.set_track_control_level_sent(true);
				log("TC") << "Wrote track control level " << requestedLevel << std::endl;
			}
		}
		break;

		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointTrackControlLevel):
		{
			// The implement's echo of the level we wrote completes the negotiation.
			const bool agreed = (processDataValue == 1);
			log("TC") << "Implement confirmed track control level " << processDataValue
			          << (agreed ? " — negotiation complete" : " — no common level") << std::endl;
			clients[partner].set_track_negotiation_complete(agreed);
		}
		break;

		case static_cast<std::uint16_t>(isobus::DataDescriptionIndex::TrackControlState):
		{
			log("TC") << "Implement reports track control state=" << processDataValue << std::endl;
		}
		break;
	}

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
			send_change_threshold_measurement_command(client, ddi, elementNumber, 1);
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
											send_change_threshold_measurement_command(client.first, processDataObject->get_ddi(), elementObject->get_element_number(), 1);
											log() << "Subscribed (OnChange) to DDI " << processDataObject->get_ddi() << " (" << entryB.to_string() << ") for element "
											      << elementObject->get_element_number() << std::endl;
										}
										if (processDataObject->has_trigger_method(isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::TimeInterval))
										{
											send_time_interval_measurement_command(client.first, processDataObject->get_ddi(), elementObject->get_element_number(), 1000);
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

										if (processDataObject->has_trigger_method(isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods::OnChange))
										{
											send_change_threshold_measurement_command(client.first, processDataObject->get_ddi(), elementObject->get_element_number(), 1);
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

			log() << "Measurement commands sent." << std::endl;
			client.second.mark_measurement_commands_sent();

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

void MyTCServer::toggle_section_forced_off(std::uint8_t section)
{
	if (section >= 64)
	{
		return;
	}
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	forcedOffSections ^= (std::uint64_t{ 1 } << section);
	send_changed_setpoints(is_section_demand_current() ? aogSectionDemand : std::vector<bool>());
}

std::uint64_t MyTCServer::get_forced_off_sections() const
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	return forcedOffSections;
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
			const bool on = demandCurrent && (i < aogSectionDemand.size()) && aogSectionDemand[i] && !is_section_forced_off(i);
			state.set_section_setpoint_state(i, on ? SectionState::ON : SectionState::OFF);
		}
		send_all_section_setpoint_states(client);
	}
}

bool MyTCServer::is_section_forced_off(std::uint8_t section) const
{
	return (section < 64) && ((forcedOffSections >> section) & 1);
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

		bool requiresUpdate = false;
		for (std::uint8_t i = 0; i < state.get_number_of_sections(); i++)
		{
			if ((i % NUMBER_SECTIONS_PER_CONDENSED_MESSAGE == 0) && requiresUpdate)
			{
				std::uint8_t ddiOffset = (i / NUMBER_SECTIONS_PER_CONDENSED_MESSAGE) - 1;
				send_section_setpoint_states(client.first, ddiOffset);
				requiresUpdate = false;
			}

			const bool on = (i < demand.size()) && demand[i] && !is_section_forced_off(i);
			if (on != (state.get_section_setpoint_state(i) == SectionState::ON))
			{
				state.set_section_setpoint_state(i, on ? SectionState::ON : SectionState::OFF);
				requiresUpdate = true;
			}
		}
		if (requiresUpdate)
		{
			std::uint8_t ddiOffset = (state.get_number_of_sections() - 1) / NUMBER_SECTIONS_PER_CONDENSED_MESSAGE;
			send_section_setpoint_states(client.first, ddiOffset);
		}
	}
}

void MyTCServer::send_all_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	const std::uint8_t numberOfSections = clients[client].get_number_of_sections();
	for (std::uint8_t block = 0; block * NUMBER_SECTIONS_PER_CONDENSED_MESSAGE < numberOfSections; block++)
	{
		send_section_setpoint_states(client, block, true);
	}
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

void MyTCServer::update_track_control_enabled(bool enabled)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
	constexpr auto DDI = isobus::DataDescriptionIndex::TrackControlState;
	if (quiet)
	{
		return;
	}
	for (auto &client : clients)
	{
		// Only clients that agreed on a track control level get commanded.
		if (client.second.is_track_negotiation_complete() && client.second.has_element_number_for_ddi(DDI))
		{
			// DDI 515 values: 0 = manual/off, 1 = automatic/on
			send_set_value(client.first, static_cast<std::uint16_t>(DDI), client.second.get_element_number_for_ddi(DDI), enabled ? 1 : 0);
			log("TC") << "Track control state=" << (enabled ? "On" : "Off") << std::endl;
		}
	}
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

void MyTCServer::send_section_control_state(std::shared_ptr<isobus::ControlFunction> client, bool enabled)
{
	std::lock_guard<std::recursive_mutex> lock(clientsMutex);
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
