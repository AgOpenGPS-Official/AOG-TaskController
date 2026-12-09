/**
 * @author Daan Steenbergen
 * @brief The main application class
 * @version 0.1
 * @date 2025-1-20
 *
 * @copyright 2025 Daan Steenbergen
 */
#include "app.hpp"

#include "AOG_TC_iop_data.hpp"
#include "isobus/hardware_integration/available_can_drivers.hpp"
#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/isobus/can_internal_control_function.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_parameter_group_number_request_protocol.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool_helpers.hpp"
#include "isobus/isobus/isobus_preferred_addresses.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/isobus/isobus_task_controller_server.hpp"
#include "isobus/utility/iop_file_interface.hpp"
#include "isobus/utility/system_timing.hpp"

#include "task_controller.hpp"
#include "tractor_facilities.hpp"

#include "AOG_TC.iop.h"

#include "logging_utils.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <sstream>
#include <thread>

using boost::asio::ip::udp;

static constexpr std::uint8_t PREFERRED_TC_ADDRESS = isobus::preferred_addresses::IndustryGroup2::TaskController_MappingComputer;

static std::string format_hex_address(std::uint8_t address)
{
	std::ostringstream value;
	value << "0x" << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << static_cast<int>(address);
	return value.str();
}

// Requests to Send with a global destination are invalid and ignored by the stack. Its per-message warning
// has no source address, so count them per source here (CAN thread) and report once per minute from update().
static std::array<std::atomic<std::uint32_t>, 256> globalRtsCountBySource{};

static void count_global_rts(const isobus::CANMessageFrame &frame)
{
	constexpr std::uint8_t TP_CONNECTION_MANAGEMENT_PF = 0xEC;
	constexpr std::uint8_t TP_REQUEST_TO_SEND = 16;
	if (frame.isExtendedFrame && (frame.dataLength > 0) &&
	    (((frame.identifier >> 16) & 0xFF) == TP_CONNECTION_MANAGEMENT_PF) &&
	    (((frame.identifier >> 8) & 0xFF) == 0xFF) &&
	    (frame.data[0] == TP_REQUEST_TO_SEND))
	{
		globalRtsCountBySource[frame.identifier & 0xFF]++;
	}
}

static void report_global_rts_counts()
{
	std::ostringstream sources;
	std::uint32_t total = 0;
	for (std::size_t source = 0; source < globalRtsCountBySource.size(); source++)
	{
		const std::uint32_t count = globalRtsCountBySource[source].exchange(0);
		if (count > 0)
		{
			sources << (total > 0 ? ", " : "") << format_hex_address(static_cast<std::uint8_t>(source)) << " (" << count << ")";
			total += count;
		}
	}
	if (total > 0)
	{
		log("TP") << "Ignored " << total << " Request to Send message(s) with a global destination in the last minute, from source address(es) " << sources.str() << std::endl;
	}
}

// Repetition-rate diagnostics are logged once per (source address, PGN,
// addressed/broadcast) combination, so a node that keeps sending PGN 0xCC00
// cannot flood the log or slow down the CAN callback thread.
static bool should_log_repetition_rate_request(std::uint8_t srcAddr, std::uint32_t requestedPGN, bool broadcast)
{
	static std::mutex loggedMutex;
	static std::set<std::uint64_t> logged;
	const std::uint64_t key = (static_cast<std::uint64_t>(broadcast) << 32) |
	  (static_cast<std::uint64_t>(srcAddr) << 24) |
	  (requestedPGN & 0x00FFFFFFu);
	std::lock_guard<std::mutex> lock(loggedMutex);
	return logged.insert(key).second;
}

// Diagnostic callback: log any Request for Repetition Rate (PGN 0xCC00)
// that is properly addressed to one of our control functions.  We never
// comply (return false) – this is purely for bus analysis.
static bool log_repetition_rate_request(
  std::uint32_t requestedPGN,
  std::shared_ptr<isobus::ControlFunction> requestingCF,
  std::shared_ptr<isobus::ControlFunction> /*targetCF*/,
  std::uint32_t repetitionRate,
  void * /*parentPointer*/)
{
	std::uint8_t srcAddr = requestingCF ? requestingCF->get_address() : 0xFF;
	if (should_log_repetition_rate_request(srcAddr, requestedPGN, false))
	{
		log("Diag") << "Repetition-rate request from SA "
		            << static_cast<int>(srcAddr)
		            << ": PGN " << requestedPGN
		            << " (0x" << std::hex << requestedPGN << std::dec
		            << "), rate=" << repetitionRate << " ms (further requests from this SA for this PGN are not logged)" << std::endl;
	}
	return false; // We don't comply; just logging.
}

// Diagnostic callback: log broadcast PGN 0xCC00 messages that AgIsoStack
// warns about ("malformed or broadcast request for repetition rate").
// These bypass the per-ICF callback, so we catch them with a global
// PGN listener.
static void log_broadcast_repetition_rate(
  const isobus::CANMessage &message,
  void * /*parentPointer*/)
{
	const auto &data = message.get_data();
	if (data.size() < 8)
	{
		return;
	}

	auto sourceCF = message.get_source_control_function();
	std::uint8_t srcAddr = sourceCF ? sourceCF->get_address() : 0xFF;

	// PGN is a 3-byte little-endian value at bytes 0-2.
	std::uint32_t requestedPGN =
	  static_cast<std::uint32_t>(data[0]) |
	  (static_cast<std::uint32_t>(data[1]) << 8) |
	  (static_cast<std::uint32_t>(data[2]) << 16);
	std::uint16_t requestedRate =
	  static_cast<std::uint16_t>(data[3]) |
	  (static_cast<std::uint16_t>(data[4]) << 8);

	if (should_log_repetition_rate_request(srcAddr, requestedPGN, true))
	{
		log("Diag") << "Broadcast repetition-rate request from SA "
		            << static_cast<int>(srcAddr)
		            << ": PGN " << requestedPGN
		            << " (0x" << std::hex << requestedPGN << std::dec
		            << "), rate=" << requestedRate << " ms"
		            << " (broadcast – AgIsoStack will warn and ignore; further requests from this SA for this PGN are not logged)" << std::endl;
	}
}

// Enumerate and log all Control Functions on the bus
static void enumerate_bus_control_functions(const std::string &context)
{
	async_log::stream() << "\n";
	log("Bus CFs") << context << std::endl;
	log("Bus CFs") << "==================================================" << std::endl;
	log("Bus CFs") << "Control Functions on ISOBUS:" << std::endl;
	log("Bus CFs") << "--------------------------------------------------" << std::endl;

	// Get all control functions; offline CFs are filtered out below.
	auto allCFs = isobus::CANNetworkManager::CANNetwork.get_control_functions(false);

	std::uint32_t cfCount = 0;

	for (const auto &cf : allCFs)
	{
		if (!cf)
			continue;

		// Only show control functions with valid addresses (online)
		if (!cf->get_address_valid())
			continue;

		cfCount++;
		isobus::NAME name = cf->get_NAME();
		bool isInternal = (cf->get_type() == isobus::ControlFunction::Type::Internal);

		log("Bus CFs") << "  Address: " << std::setw(3) << std::right << static_cast<int>(cf->get_address())
		               << " | Mfg: " << std::left << std::setw(5) << name.get_manufacturer_code()
		               << " | Func: " << std::left << std::setw(3) << static_cast<int>(name.get_function_code())
		               << " | IG: " << static_cast<int>(name.get_industry_group())
		               << " | Identity: " << std::setw(6) << std::right << name.get_identity_number()
		               << " | ECU Inst: " << static_cast<int>(name.get_ecu_instance())
		               << " | Func Inst: " << static_cast<int>(name.get_function_instance())
		               << (isInternal ? " [INTERNAL]" : "")
		               << std::endl;
	}

	if (cfCount == 0)
	{
		log("Bus CFs") << "  (No control functions detected on bus)" << std::endl;
	}

	log("Bus CFs") << "==================================================" << std::endl;
	log("Bus CFs") << "Total CFs found: " << cfCount << std::endl;
	async_log::stream() << "\n";
}

// Check for TC address conflicts and log warning if we couldn't claim preferred address
static bool check_tc_address_conflict(const std::shared_ptr<isobus::InternalControlFunction> &ourTC)
{
	static std::uint32_t lastWarnTime = 0;
	static bool conflictDetected = false;
	bool conflictActive = false;
	const bool havePreferredAddress = ourTC && ourTC->get_address_valid() && (ourTC->get_address() == PREFERRED_TC_ADDRESS);

	if (ourTC && !havePreferredAddress)
	{
		// We don't have the preferred address - check if another TC has it.
		auto allCFs = isobus::CANNetworkManager::CANNetwork.get_control_functions(false);
		for (const auto &cf : allCFs)
		{
			if (cf && cf->get_address_valid() && (cf->get_address() == PREFERRED_TC_ADDRESS) && (cf != ourTC))
			{
				const isobus::NAME otherName = cf->get_NAME();
				const std::uint8_t funcCode = otherName.get_function_code();
				if (funcCode == static_cast<std::uint8_t>(isobus::NAME::Function::TaskController))
				{
					conflictActive = true;

					// Periodic warning every 30 seconds. Conflict detection itself is not throttled.
					if (isobus::SystemTiming::time_expired_ms(lastWarnTime, 30000))
					{
						async_log::stream() << "\n";
						log("WARN") << "==================================================" << std::endl;
						log("WARN") << "TC ADDRESS CONFLICT - Another TC at preferred address " << static_cast<int>(PREFERRED_TC_ADDRESS) << std::endl;
						log("WARN") << "Conflicting TC: Mfg=" << otherName.get_manufacturer_code()
						            << ", Func=" << static_cast<int>(funcCode)
						            << ", Identity=" << otherName.get_identity_number()
						            << ", ECU Inst=" << static_cast<int>(otherName.get_ecu_instance())
						            << ", Func Inst=" << static_cast<int>(otherName.get_function_instance()) << std::endl;
						log("WARN") << "Our TC using address: " << static_cast<int>(ourTC->get_address()) << std::endl;
						log("WARN") << "==================================================" << std::endl;
						async_log::stream() << "\n";
						lastWarnTime = isobus::SystemTiming::get_timestamp_ms();
					}
					break;
				}
			}
		}
	}

	if (conflictDetected && !conflictActive)
	{
		if (havePreferredAddress)
		{
			log("TC Address") << "Successfully claimed preferred address " << static_cast<int>(PREFERRED_TC_ADDRESS) << std::endl;
		}
		else
		{
			log("TC Address") << "TC address conflict resolved" << std::endl;
		}
	}
	conflictDetected = conflictActive;

	return conflictActive;
}

// TC function instances claimed on the bus during discovery, one per TC number. Static because the
// stack can still run a frame listener once after it has been removed.
static std::array<std::atomic_bool, 32> tcInstancesSeen{};

// Reads the claims straight from the frames. The stack's table isn't enough: its roll-call after our
// request can mark a CF offline that has just answered, depending on thread timing.
static void record_tc_claim(const isobus::CANMessageFrame &frame)
{
	if ((8 != frame.dataLength) || (static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::AddressClaim) != isobus::CANIdentifier(frame.identifier).get_parameter_group_number()))
	{
		return;
	}

	std::uint64_t rawName = 0;
	for (std::size_t i = 0; i < 8; i++)
	{
		rawName |= static_cast<std::uint64_t>(frame.data[i]) << (8 * i);
	}

	const isobus::NAME name(rawName);
	if ((static_cast<std::uint8_t>(isobus::NAME::Function::TaskController) == name.get_function_code()) && (name.get_function_instance() < tcInstancesSeen.size()))
	{
		tcInstancesSeen[name.get_function_instance()] = true;
	}
}

// Lowest function instance not claimed by a TC during discovery, if there is one.
static std::optional<std::uint8_t> find_free_tc_function_instance()
{
	std::optional<std::uint8_t> freeInstance;
	for (std::uint8_t instance = 0; instance < tcInstancesSeen.size(); instance++)
	{
		if (tcInstancesSeen[instance])
		{
			log("TC Discovery") << "Existing Task Controller with function instance " << static_cast<int>(instance) << std::endl;
		}
		else if (!freeInstance)
		{
			freeInstance = instance;
		}
	}
	return freeInstance;
}

Application::Application(std::shared_ptr<isobus::CANHardwarePlugin> canDriver) :
  canDriver(canDriver)
{
}

bool Application::initialize()
{
	bool initialized = false;
	settings->load();

	if (setup_can_hardware() && setup_control_functions())
	{
		setup_task_controller_server();
		setup_tecu_interfaces();

		log() << "Task controller server started." << std::endl;

		if (settings->is_vt_enabled())
		{
			setup_vt_client();
		}
		else
		{
			log("Info") << "VT UI disabled in settings, skipping VT client." << std::endl;
		}

		setup_udp_connections();
		initialized = true;
	}

	return initialized;
}

bool Application::setup_can_hardware()
{
	if (nullptr == canDriver)
	{
		log() << "Unable to find a CAN driver. Please make sure the selected driver is installed." << std::endl;
		return false;
	}
	isobus::CANHardwareInterface::set_number_of_can_channels(1);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, canDriver);
	isobus::CANHardwareInterface::get_can_frame_received_event_dispatcher().add_listener(count_global_rts);

	if ((!isobus::CANHardwareInterface::start()) || (!canDriver->get_is_valid()))
	{
		const std::string reason = canDriver->get_last_error();
		log() << "Failed to start CAN hardware interface." << (reason.empty() ? "" : " " + reason) << std::endl;
		return false;
	}

	isobus::CANNetworkManager::CANNetwork.get_configuration().set_number_of_packets_per_cts_message(255);

	// A TC that claimed its address before we started says nothing about its NAME unless asked
	const bool discoverTcNumbers = settings->is_tc_number_automatic();
	isobus::EventCallbackHandle tcClaimListener = 0;
	if (discoverTcNumbers)
	{
		tcClaimListener = isobus::CANHardwareInterface::get_can_frame_received_event_dispatcher().add_listener(record_tc_claim);
	}
	if (discoverTcNumbers && !isobus::CANNetworkManager::CANNetwork.send_request_for_address_claim(0))
	{
		log("TC Discovery") << "Could not request address claims, TCs already on the bus may be missed" << std::endl;
	}

	// start() runs CANNetwork.update() on the stack's own thread; calling it from here as well would run it on two
	// threads at once. Waiting is enough for that thread to see the control functions already on the bus, and,
	// with automatic TC numbers, the address claims answering the request above.
	std::this_thread::sleep_for(std::chrono::milliseconds(discoverTcNumbers ? 1500 : 100));

	if (discoverTcNumbers)
	{
		isobus::CANHardwareInterface::get_can_frame_received_event_dispatcher().remove_listener(tcClaimListener);
	}

	return true;
}

bool Application::setup_control_functions()
{
	// Enumerate CFs on the bus BEFORE creating our own functions
	enumerate_bus_control_functions("Before creating internal control functions");

	isobus::NAME ourNAME(0);

	//! Make sure you change these for your device!!!!
	ourNAME.set_arbitrary_address_capable(true);
	ourNAME.set_industry_group(2);
	ourNAME.set_device_class(0);
	ourNAME.set_identity_number(20);
	ourNAME.set_ecu_instance(0);
	ourNAME.set_function_instance(0);
	ourNAME.set_device_class_instance(0);
	ourNAME.set_manufacturer_code(1407);

	isobus::NAME tcNAME = ourNAME;
	tcNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	// ISO 11783-10: the TC number is the TC's NAME function instance + 1 (TC #1 = instance 0)
	std::uint8_t tcNumber = settings->get_tc_number();
	if (settings->is_tc_number_automatic())
	{
		const auto freeInstance = find_free_tc_function_instance();
		if (!freeInstance)
		{
			log("TC Config") << "No free TC number available" << std::endl;
			return false;
		}
		tcNumber = static_cast<std::uint8_t>(*freeInstance + 1);
		log("TC Config") << "Automatically selected TC number " << static_cast<int>(tcNumber) << std::endl;
	}
	tcNAME.set_function_instance(static_cast<std::uint8_t>(tcNumber - 1));

	tecuNameTemplate = ourNAME;
	tecuNameTemplate.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::TractorECU));
	tecuNameTemplate.set_ecu_instance(0);

	log("Init") << "Creating Task Controller control function (TC number " << static_cast<int>(tcNumber) << ")..." << std::endl;
	tcCF = isobus::CANNetworkManager::CANNetwork.create_internal_control_function(tcNAME, 0, isobus::preferred_addresses::IndustryGroup2::TaskController_MappingComputer); // The preferred address for a TC is defined in ISO 11783

	// Wait for TC address claim with bounded wait loop (no async to avoid blocking on destruction)
	// Also implements minimum 250ms delay per J1939-81 section 4.4.4.1
	// CAs with addresses in range 128-247 must wait 250ms after claiming before sending other messages
	static constexpr std::uint32_t MINIMUM_ADDRESS_CLAIM_DELAY_MS = 250;
	static constexpr std::uint32_t MAX_ADDRESS_CLAIM_WAIT_MS = 5000;
	auto tcClaimWaitStart = isobus::SystemTiming::get_timestamp_ms();
	bool tcAddressClaimed = false;

	while (isobus::SystemTiming::get_time_elapsed_ms(tcClaimWaitStart) < MAX_ADDRESS_CLAIM_WAIT_MS)
	{
		if (tcCF->get_address_valid())
		{
			tcAddressClaimed = true;
			break;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}

	if (!tcAddressClaimed)
	{
		log() << "Failed to claim address for TC server. The control function might be invalid." << std::endl;
		return false;
	}

	// Record when the address was actually claimed for the 250ms delay calculation
	auto tcAddressClaimedTime = isobus::SystemTiming::get_timestamp_ms();
	log("Init") << "TC claimed address " << static_cast<int>(tcCF->get_address()) << std::endl;

	// Ensure minimum 250ms delay after address claim per J1939-81
	auto tcClaimElapsedMs = isobus::SystemTiming::get_time_elapsed_ms(tcAddressClaimedTime);
	if (tcClaimElapsedMs < MINIMUM_ADDRESS_CLAIM_DELAY_MS)
	{
		auto remainingDelay = MINIMUM_ADDRESS_CLAIM_DELAY_MS - tcClaimElapsedMs;
		log("Init") << "Waiting " << remainingDelay << "ms after address claim (J1939-81 250ms rule)..." << std::endl;
		std::this_thread::sleep_for(std::chrono::milliseconds(remainingDelay));
	}

	// Create TECU control function. By now the TC's own address claim made every CF on the bus
	// announce itself, so a tractor's Tractor ECU is already known (ISO 11783-9 4.4.2.1).
	// tecuEnabled on: AOG is the tractor's TECU (primary at 0xF0), stepping down if one turns up anyway.
	// tecuEnabled off ("the tractor has its own TECU"): a secondary that fills the gaps, never at 0xF0;
	// with no other Tractor ECU on the bus, every message is a gap.
	if (tcCF)
	{ // Only create TECU if TC was created
		otherTecus.initialize();
		isobus::CANHardwareInterface::get_can_frame_received_event_dispatcher().add_listener([this](const isobus::CANMessageFrame &frame) {
			otherTecus.on_frame(frame); // CAN thread: notes what the other TECUs send
		});

		const auto others = otherTecus.refresh(ALL_FUNCTION_INSTANCES);
		for (const auto &other : others)
		{
			knownOtherTecuAddresses.insert(other.address);
			log("Init") << "Tractor ECU already on the bus at " << format_hex_address(other.address) << " (function instance "
			            << static_cast<int>(other.functionInstance) << ", manufacturer " << other.manufacturerCode << ")" << std::endl;
		}
		if (settings->is_tecu_enabled() && others.empty())
		{
			start_tecu_claim(TecuRole::Primary, 0);
		}
		else
		{
			if (!settings->is_tecu_enabled())
			{
				log("Init") << "tecuEnabled is off: the TECU only fills in what the tractor's Tractor ECU does not provide" << std::endl;
			}
			const int instance = others.empty() ? 1 : std::min<int>(others.back().functionInstance + 1, ALL_FUNCTION_INSTANCES);
			start_tecu_claim(TecuRole::Secondary, static_cast<std::uint8_t>(instance));
		}

		// Wait for the claim here at startup, as before, so the TECU interfaces exist once setup is done.
		// At runtime update_tecu() finishes claims without blocking.
		while (!tecuCF->get_address_valid() && !isobus::SystemTiming::time_expired_ms(tecuClaimStartedMs, TECU_CLAIM_TIMEOUT_MS))
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}

		if (tecuCF->get_address_valid())
		{
			// Record when the address was actually claimed for the 250ms delay calculation
			tecuClaimedMs = isobus::SystemTiming::get_timestamp_ms();
			tecuClaimedMs = (0 == tecuClaimedMs) ? 1 : tecuClaimedMs;
			log("Init") << "TECU claimed address " << static_cast<int>(tecuCF->get_address()) << std::endl;

			// Ensure minimum 250ms delay after address claim per J1939-81
			log("Init") << "Waiting " << MINIMUM_ADDRESS_CLAIM_DELAY_MS << "ms after TECU address claim (J1939-81 250ms rule)..." << std::endl;
			auto delayStart = isobus::SystemTiming::get_timestamp_ms();
			while (isobus::SystemTiming::get_time_elapsed_ms(delayStart) < MINIMUM_ADDRESS_CLAIM_DELAY_MS)
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
			}
			// A primary that did not get 0xF0 lost it to another device: update_tecu() steps it down
		}
		else
		{
			tecuAddressClaimFailed = true;
			log("Warning") << "TECU failed to claim an address. TECU functionality will be disabled." << std::endl;
			teardown_tecu();
			tecuRole = TecuRole::None;
		}
	}

	// Enumerate CFs on the bus AFTER creating our internal functions
	enumerate_bus_control_functions("After creating internal control functions");

	return true;
}

void Application::setup_task_controller_server()
{
	// Map settings version to TaskControllerVersion enum
	isobus::TaskControllerServer::TaskControllerVersion tcVersionEnum;
	switch (settings->get_tc_version())
	{
		case 0:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::DraftInternationalStandard;
			break;
		case 1:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::FinalDraftInternationalStandardFirstEdition;
			break;
		case 2:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::FirstPublishedEdition;
			break;
		case 3:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::SecondEditionDraft;
			break;
		case 4:
		default:
			tcVersionEnum = isobus::TaskControllerServer::TaskControllerVersion::SecondPublishedEdition;
			break;
	}

	tcServer = std::make_shared<MyTCServer>(tcCF, tcVersionEnum);
	auto &languageInterface = tcServer->get_language_command_interface();
	languageInterface.set_language_code(settings->get_language_code());
	languageInterface.set_country_code(settings->get_country_code());
	tcServer->initialize();
	tcServer->set_section_control_on_connect(settings->is_section_control_on_connect());
	tcServer->start_stale_client_detection();
	// An implement still connected to a previous run of the TC (a restart takes only a few seconds) would keep
	// talking to us without reconnecting, and get NACKed, unless it sees our TC Status stop for longer than 6 s.
	start_tc_quiet_period("startup");
	tcServer->set_task_totals_active(true); // stays on for an AOG that never sends PGN 0xF3
	tcFunctionalities = std::make_unique<isobus::ControlFunctionFunctionalities>(tcCF);
	tcFunctionalities->set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerBasicServer,
	  1,
	  true);
	tcFunctionalities->set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerGeoServer,
	  1,
	  false);
	tcFunctionalities->set_task_controller_geo_server_option_state(
	  isobus::ControlFunctionFunctionalities::TaskControllerGeoServerOptions::PolygonBasedPrescriptionMapsAreSupported,
	  false);
	tcFunctionalities->set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlServer,
	  1,
	  true);
	tcFunctionalities->set_task_controller_section_control_server_option_state(1, 64);

	// Announce the Task Controller TRACK Server (functionality 27), telling implements this TC
	// negotiates a track control level. AgIsoStack has no enumerator for it yet, so cast the value.
	constexpr auto TASK_CONTROLLER_TRACK_SERVER = static_cast<isobus::ControlFunctionFunctionalities::Functionalities>(27);
	tcFunctionalities->set_functionality_is_supported(TASK_CONTROLLER_TRACK_SERVER, 1, true);

	log("Init") << "TC announced TC-BAS, TC-SC (1 boom / 64 sections) and TC-TRACK via PGN 64654" << std::endl;
}

void Application::setup_tecu_interfaces()
{
	// Initialize speed and distance messages. A primary that did not get 0xF0 waits for update_tecu()
	// to step it down instead of sending from another address.
	if (tecuCF && tecuCF->get_address_valid() &&
	    ((TecuRole::Primary != tecuRole) || (isobus::preferred_addresses::IndustryGroup2::TractorECU == tecuCF->get_address())))
	{
		log("Init") << "Creating TECU Control Function Functionalities..." << std::endl;
		tecuFunctionalities = std::make_unique<isobus::ControlFunctionFunctionalities>(tecuCF);
		// Announce as Basic Tractor ECU Server Class 1 (ISO 11783-9 compliance)
		tecuFunctionalities->set_functionality_is_supported(
		  isobus::ControlFunctionFunctionalities::Functionalities::BasicTractorECUServer,
		  2, // Generation 2 (Version 2)
		  true);
		tecuFunctionalities->set_basic_tractor_ECU_server_option_state(
		  isobus::ControlFunctionFunctionalities::BasicTractorECUOptions::Class1NoOptions,
		  true);
		log("Init") << "TECU announced as Class 1 Tractor ECU (PGN 64654)" << std::endl;

		// The primary sends everything. A secondary sends nothing until it knows what the other
		// Tractor ECUs provide (update_tecu()), so it never doubles one of their messages.
		const TecuMessagePlan plan = (TecuRole::Primary == tecuRole) ? plan_tecu_messages(true, Facilities{}, {}) : TecuMessagePlan{};

		log("Init") << "Creating Speed Messages Interface on TECU..." << std::endl;
		create_speed_messages_interface(plan);
		log("Init") << "Speed Messages Interface created and initialized." << std::endl;

		log("Init") << "Creating NMEA2000 Message Interface on TECU..." << std::endl;
		nmea2000MessageInterface = std::make_unique<isobus::NMEA2000MessageInterface>(
		  tecuCF, settings->is_nmea_send_enabled() && plan.sends(TecuMessage::CogSogRapidUpdate), false, false, false, false, false, false);
		nmea2000MessageInterface->initialize();
		log("Init") << "NMEA2000 Message Interface created and initialized." << std::endl;

		// Initialize Tractor Facilities (PGN 65033 / 65032)
		tractorFacilities = std::make_unique<TractorFacilities>(tecuCF, settings);
		tractorFacilities->set_speed_messages_interface(speedMessagesInterface.get());
		tractorFacilities->set_nmea2000_message_interface(nmea2000MessageInterface.get());
		tractorFacilities->set_provided_facilities(facilities_for_plan(plan));
		tractorFacilities->set_time_date_active(plan.sends(TecuMessage::TimeDate));
		if (!tractorFacilities->initialize())
		{
			// The power-up broadcast still goes out from update(), but PGN 65033
			// requests will be NACKed by the stack because no callback is registered.
			log("Warning") << "Tractor Facilities PGN 65033 request handler not registered; requests for PGN 65033 will not be answered." << std::endl;
		}
		tecuPlan = plan;
		tecuInterfacesReady = true;
		tecuInterfacesReadyMs = isobus::SystemTiming::get_timestamp_ms();

		// Register repetition-rate diagnostic on the TECU's PGN request protocol
		auto tecuPgnReq = tecuCF->get_pgn_request_protocol().lock();
		if (tecuPgnReq)
		{
			tecuPgnReq->register_request_for_repetition_rate_callback(
			  static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::Any), &log_repetition_rate_request, nullptr);
		}

		// Also catch broadcast PGN 0xCC00 messages that AgIsoStack warns about.
		// Once only: this runs again whenever the TECU is rebuilt (update_tecu()).
		static bool broadcastRepetitionRateListenerAdded = false;
		if (!broadcastRepetitionRateListenerAdded)
		{
			isobus::CANNetworkManager::CANNetwork.add_global_parameter_group_number_callback(
			  0xCC00 /* RequestForRepetitionRate */, &log_broadcast_repetition_rate, nullptr);
			broadcastRepetitionRateListenerAdded = true;
		}
	}
	else
	{
		log("Warning") << "TECU Control Function not available, Speed/NMEA interfaces not created" << std::endl;
	}
}

void Application::start_tecu_claim(TecuRole role, std::uint8_t functionInstance)
{
	// Arbitrary-address-capable as either role. That bit is the most significant one of the NAME, so a
	// primary always loses an address claim contest for 0xF0 against a tractor's fixed-address Tractor
	// ECU, instead of taking the address from it, and then moves elsewhere until update_tecu() steps it down.
	isobus::NAME name = tecuNameTemplate;
	name.set_arbitrary_address_capable(true);
	name.set_function_instance(functionInstance);
	const std::uint8_t preferredAddress = (TecuRole::Primary == role) ? isobus::preferred_addresses::IndustryGroup2::TractorECU : SECONDARY_TECU_PREFERRED_ADDRESS;

	log("TECU") << "Claiming an address as the " << ((TecuRole::Primary == role) ? "primary" : "secondary")
	            << " Tractor ECU (function instance " << static_cast<int>(functionInstance) << ", preferred address "
	            << format_hex_address(preferredAddress) << ")" << std::endl;
	tecuCF = isobus::CANNetworkManager::CANNetwork.create_internal_control_function(name, 0, preferredAddress);
	tecuRole = role;
	tecuFunctionInstance = functionInstance;
	tecuClaimStartedMs = isobus::SystemTiming::get_timestamp_ms();
	tecuClaimedMs = 0;
	tecuInterfacesReady = false;
	tecuPlanSettled = (TecuRole::Primary == role); // The primary sends everything; nothing to settle
	tecuPlan = TecuMessagePlan{};
}

void Application::teardown_tecu()
{
	// Interfaces first: their destructors unregister from the control function's PGN request protocol,
	// which deactivate_control_function() releases
	// The stack may call TractorFacilities' PGN 65032 callback once after it is removed, so the
	// object outlives shutdown() until the next teardown (docs/CONCURRENCY.md)
	if (tractorFacilities)
	{
		tractorFacilities->shutdown();
		retiredTractorFacilities = std::move(tractorFacilities);
	}
	speedMessagesInterface.reset();
	nmea2000MessageInterface.reset();
	tecuFunctionalities.reset();
	if (tecuCF)
	{
		isobus::CANNetworkManager::CANNetwork.deactivate_control_function(tecuCF);
		tecuCF.reset();
	}
	tecuInterfacesReady = false;
	tecuPlanSettled = false;
	tecuPlan = TecuMessagePlan{};
	tractorFacilitiesSentOnPowerUp = false;
}

void Application::create_speed_messages_interface(const TecuMessagePlan &plan)
{
	// The stack fixes which speed messages are sent when the interface is constructed, so a changed plan
	// needs a new one. Carry the current values over so implements never see a zero speed in between.
	auto previous = std::move(speedMessagesInterface);
	speedMessagesInterface = std::make_unique<isobus::SpeedMessagesInterface>(tecuCF,
	                                                                          plan.sends(TecuMessage::GroundBasedSpeed),
	                                                                          plan.sends(TecuMessage::WheelBasedSpeed),
	                                                                          plan.sends(TecuMessage::MachineSelectedSpeed),
	                                                                          false);
	speedMessagesInterface->initialize();
	speedMessagesInterface->wheelBasedSpeedTransmitData.set_implement_start_stop_operations_state(isobus::WheelBasedMachineSpeedData::ImplementStartStopOperations::NotAvailable);
	speedMessagesInterface->wheelBasedSpeedTransmitData.set_key_switch_state(isobus::WheelBasedMachineSpeedData::KeySwitchState::NotAvailable);
	speedMessagesInterface->wheelBasedSpeedTransmitData.set_operator_direction_reversed_state(isobus::WheelBasedMachineSpeedData::OperatorDirectionReversed::NotAvailable);
	speedMessagesInterface->machineSelectedSpeedTransmitData.set_speed_source(isobus::MachineSelectedSpeedData::SpeedSource::NavigationBasedSpeed);

	if (previous)
	{
		auto &next = *speedMessagesInterface;
		next.groundBasedSpeedTransmitData.set_machine_speed(previous->groundBasedSpeedTransmitData.get_machine_speed());
		next.groundBasedSpeedTransmitData.set_machine_distance(previous->groundBasedSpeedTransmitData.get_machine_distance());
		next.groundBasedSpeedTransmitData.set_machine_direction_of_travel(previous->groundBasedSpeedTransmitData.get_machine_direction_of_travel());
		next.wheelBasedSpeedTransmitData.set_machine_speed(previous->wheelBasedSpeedTransmitData.get_machine_speed());
		next.wheelBasedSpeedTransmitData.set_machine_distance(previous->wheelBasedSpeedTransmitData.get_machine_distance());
		next.wheelBasedSpeedTransmitData.set_machine_direction_of_travel(previous->wheelBasedSpeedTransmitData.get_machine_direction_of_travel());
		next.machineSelectedSpeedTransmitData.set_machine_speed(previous->machineSelectedSpeedTransmitData.get_machine_speed());
		next.machineSelectedSpeedTransmitData.set_machine_distance(previous->machineSelectedSpeedTransmitData.get_machine_distance());
		next.machineSelectedSpeedTransmitData.set_machine_direction_of_travel(previous->machineSelectedSpeedTransmitData.get_machine_direction_of_travel());
	}
	if (tractorFacilities)
	{
		tractorFacilities->set_speed_messages_interface(speedMessagesInterface.get());
	}
}

void Application::apply_tecu_plan(const TecuMessagePlan &plan)
{
	for (std::size_t i = 0; i < TECU_MESSAGE_COUNT; i++)
	{
		if (plan.send[i] != tecuPlan.send[i])
		{
			const auto message = static_cast<TecuMessage>(i);
			log("TECU") << (plan.send[i] ? "Sending " : "Not sending ") << tecu_message_name(message)
			            << (plan.send[i] ? ": no other Tractor ECU provides it" : ": another Tractor ECU provides it") << std::endl;
		}
	}

	const bool speedMessagesChanged = (plan.sends(TecuMessage::GroundBasedSpeed) != tecuPlan.sends(TecuMessage::GroundBasedSpeed)) ||
	  (plan.sends(TecuMessage::WheelBasedSpeed) != tecuPlan.sends(TecuMessage::WheelBasedSpeed)) ||
	  (plan.sends(TecuMessage::MachineSelectedSpeed) != tecuPlan.sends(TecuMessage::MachineSelectedSpeed));
	if (speedMessagesChanged)
	{
		create_speed_messages_interface(plan);
	}
	if (nmea2000MessageInterface)
	{
		nmea2000MessageInterface->set_enable_sending_cog_sog_cyclically(settings->is_nmea_send_enabled() && plan.sends(TecuMessage::CogSogRapidUpdate));
	}
	tecuPlan = plan;

	if (tractorFacilities)
	{
		tractorFacilities->set_provided_facilities(facilities_for_plan(plan));
		tractorFacilities->set_time_date_active(plan.sends(TecuMessage::TimeDate));
		if (tractorFacilitiesSentOnPowerUp)
		{
			// Implements that cached our earlier response learn what changed
			tractorFacilities->send_facilities_response();
		}
	}
}

void Application::on_aog_field_opened(const std::string &how)
{
	if (!settings->is_section_control_on_field_open())
	{
		return;
	}
	if ((0 != lastFieldOpenAppliedMs) && !isobus::SystemTiming::time_expired_ms(lastFieldOpenAppliedMs, FIELD_OPEN_DEDUPLICATE_MS))
	{
		return;
	}
	lastFieldOpenAppliedMs = isobus::SystemTiming::get_timestamp_ms();
	if (0 == lastFieldOpenAppliedMs)
	{
		lastFieldOpenAppliedMs = 1; // 0 means "never"
	}

	// Saves pressing AOG's SC button after every field change; same effect as PGN 241 "enabled"
	log("TC") << "AOG " << how << ": switching section control on, as if AOG's SC button was pressed" << std::endl;
	tcServer->update_section_control_enabled(true);
}

void Application::update_tecu()
{
	if (TecuRole::None == tecuRole)
	{
		return;
	}

	auto step_down = [this](const std::string &reason) {
		// ISO 11783-9 4.4.2.1: the tractor's own Tractor ECU is the primary; we become a secondary,
		// with a function instance above every Tractor ECU on the bus
		log("TECU") << reason << ": stepping down to a secondary Tractor ECU that only adds what it lacks" << std::endl;
		send_hardware_message("Tractor ECU found: AOG adds only missing data", 10, HW_MSG_INFO);
		const auto all = otherTecus.refresh(ALL_FUNCTION_INSTANCES);
		const int instance = all.empty() ? 1 : std::min<int>(all.back().functionInstance + 1, ALL_FUNCTION_INSTANCES);
		teardown_tecu();
		start_tecu_claim(TecuRole::Secondary, static_cast<std::uint8_t>(instance));
	};

	// A primary claim that did not end on 0xF0 lost it to another device: do not start sending from there
	if ((TecuRole::Primary == tecuRole) && tecuCF && tecuCF->get_address_valid() &&
	    (isobus::preferred_addresses::IndustryGroup2::TractorECU != tecuCF->get_address()))
	{
		step_down("Address 0xF0 is taken");
		return;
	}

	// A claim started at runtime: finish it without blocking the main loop
	if (!tecuInterfacesReady)
	{
		if (tecuCF && tecuCF->get_address_valid())
		{
			if (0 == tecuClaimedMs)
			{
				tecuClaimedMs = isobus::SystemTiming::get_timestamp_ms();
				tecuClaimedMs = (0 == tecuClaimedMs) ? 1 : tecuClaimedMs;
				log("TECU") << "Claimed address " << format_hex_address(tecuCF->get_address()) << std::endl;
			}
			if (isobus::SystemTiming::time_expired_ms(tecuClaimedMs, 250)) // J1939-81 250 ms rule
			{
				setup_tecu_interfaces();
			}
		}
		else if (isobus::SystemTiming::time_expired_ms(tecuClaimStartedMs, TECU_CLAIM_TIMEOUT_MS))
		{
			log("Warning") << "TECU failed to claim an address. TECU functionality will be disabled." << std::endl;
			tecuAddressClaimFailed = true;
			teardown_tecu();
			tecuRole = TecuRole::None;
		}
		return;
	}

	if (!isobus::SystemTiming::time_expired_ms(lastTecuCheckMs, TECU_CHECK_INTERVAL_MS))
	{
		return;
	}
	lastTecuCheckMs = isobus::SystemTiming::get_timestamp_ms();

	// Only Tractor ECUs with a lower function instance count (ISO 11783-9 4.4.2.1 c). For the primary
	// (instance 0) that is another instance 0: the tractor's own; a secondary appearing is no reason to step down.
	const std::uint8_t deferTo = (TecuRole::Primary == tecuRole) ? 0 : static_cast<std::uint8_t>(tecuFunctionInstance - 1);
	const auto others = otherTecus.refresh(deferTo);
	std::set<std::uint8_t> addresses;
	for (const auto &other : others)
	{
		addresses.insert(other.address);
		if (0 == knownOtherTecuAddresses.count(other.address))
		{
			log("TECU") << "Another Tractor ECU appeared at " << format_hex_address(other.address) << " (function instance "
			            << static_cast<int>(other.functionInstance) << ", manufacturer " << other.manufacturerCode << ")" << std::endl;
		}
	}
	for (const auto address : knownOtherTecuAddresses)
	{
		if (0 == addresses.count(address))
		{
			log("TECU") << "The Tractor ECU at " << format_hex_address(address) << " left the bus" << std::endl;
		}
	}
	knownOtherTecuAddresses = addresses;

	if (TecuRole::Primary == tecuRole)
	{
		if (!others.empty())
		{
			step_down("A Tractor ECU is on the bus");
		}
		else if (!tecuCF->get_address_valid())
		{
			step_down("Lost address 0xF0");
		}
		return;
	}

	// Secondary: ask each other TECU what it provides (ISO 11783-9 4.4.2.1 d)
	for (const auto &other : others)
	{
		if (!otherTecus.facilities_requested(other.address) &&
		    isobus::ParameterGroupNumberRequestProtocol::request_parameter_group_number(TractorFacilities::PGN_TRACTOR_FACILITIES, tecuCF, other.controlFunction))
		{
			otherTecus.mark_facilities_requested(other.address);
			log("TECU") << "Requested tractor facilities (PGN 65033) from " << format_hex_address(other.address) << std::endl;
		}
	}

	if (!tecuPlanSettled)
	{
		const std::uint32_t elapsed = isobus::SystemTiming::get_time_elapsed_ms(tecuInterfacesReadyMs);
		const bool answered = otherTecus.all_facilities_received() && (elapsed >= TECU_PLAN_MIN_SETTLE_MS);
		if (!answered && (elapsed < TECU_PLAN_SETTLE_MS))
		{
			return;
		}
		tecuPlanSettled = true;
		log("TECU") << (answered ? "The other Tractor ECUs reported their facilities" : "Not every Tractor ECU answered PGN 65033; going by what they send")
		            << std::endl;
	}

	const TecuMessagePlan plan = plan_tecu_messages(false, otherTecus.advertised_facilities(), otherTecus.sent_by_others());
	if (plan != tecuPlan)
	{
		apply_tecu_plan(plan);
	}
}

void Application::setup_udp_connections()
{
	static std::uint8_t xteSid = 0;
	static std::uint32_t lastXteTransmit = 0;

	auto packetHandler = [this](std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data) {
		// PGN 0xD6 (214) — GPS/IMU data from AOG (src=0x7C, frame [0x80,0x81,0x7C,0xD6,...]).
		// Only the fix-quality byte is consumed today; the rest of the frame (position,
		// heading, speed, etc.) is not yet parsed by this TC.
		static constexpr std::size_t GNSS_FIX_QUALITY_OFFSET = 38; // frame byte 43
		static constexpr std::size_t MIN_0xD6_PAYLOAD_SIZE = GNSS_FIX_QUALITY_OFFSET + 1;
		static constexpr std::uint8_t GNSS_QUALITY_MAX = 8; // SimulateMode
		if (src == 0x7C && pgn == 0xD6)
		{
			static std::uint8_t lastLoggedQuality = 0xFF;
			if (data.size() < MIN_0xD6_PAYLOAD_SIZE)
			{
				log("AOG") << "PGN 0xD6 received but too short for fix quality (len="
				           << data.size() << ")" << std::endl;
				return;
			}

			std::uint8_t quality = data[GNSS_FIX_QUALITY_OFFSET];
			// AOG fix values follow the NMEA 2000 GNSS Method enumeration that DDI 514 uses: 0=invalid, 1=GPS,
			// 2=DGPS, 3=PPS, 4=RTK Fix, 5=Float, 6=Estimated, 7=Manual, 8=Simulated. Forward 0-8 unchanged so
			// the implement sees the real source; anything above 8 is not a defined value, so map it to the
			// weakest real fix (1=GNSS) rather than 0=No GPS, which would falsely claim there is no position.
			gnssFixQuality = (quality <= GNSS_QUALITY_MAX) ? quality : 1;
			lastGnssQualityMs = isobus::SystemTiming::get_timestamp_ms();

			if (quality != lastLoggedQuality)
			{
				log("GNSS") << "fix quality byte=" << static_cast<int>(quality)
				            << " -> DDI514=" << static_cast<int>(gnssFixQuality) << std::endl;
				lastLoggedQuality = quality;
			}
			return;
		}

		if (src != 0x7F)
		{
			return;
		}

		if (pgn == 0xE5 && data.size() >= 8) // 229 - 64 sections PGN
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			std::vector<bool> sectionStates;
			for (std::uint8_t j = 0; j < 8; j++)
			{
				for (std::uint8_t i = 0; i < 8; i++)
				{
					sectionStates.push_back(data[j] & (1 << i));
				}
			}
			// Older AOG versions do not send the field name, but PGN 229 only flows while a field is open
			const bool resumed = (0 == lastSectionDemandMs) || isobus::SystemTiming::time_expired_ms(lastSectionDemandMs, SECTION_DEMAND_TIMEOUT_MS);
			lastSectionDemandMs = lastAogPacketMs;
			if (sectionStates != sectionDemand)
			{
				sectionDemand = sectionStates;
				sectionDemandChangesSinceLog++;
			}
			tcServer->update_section_states(sectionStates);
			if (resumed && !aogSendsFieldName)
			{
				on_aog_field_opened("started sending section states (PGN 229)");
			}
		}
		else if (pgn == 0xF1 && !data.empty()) // 241 - Section Control
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			std::uint8_t sectionControlState = data[0];
			log() << "Received request from AOG to change section control state to " << (sectionControlState == 1 ? "enabled" : "disabled") << std::endl;
			tcServer->update_section_control_enabled(sectionControlState == 1);
			// Track control is separate from section control, even though the same AOG Auto command drives both.
			tcServer->update_track_control_enabled(sectionControlState == 1);
		}
		else if (pgn == 0xEF) // 239 - Machine Data
		{
			// Not parsed; only counts as AOG liveness.
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
		}
		else if (pgn == 0xF3) // 243 - Field Name
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			aogSendsFieldName = true;

			// The whole payload IS the UTF-8 field name — no length prefix, no offset.
			// Confirmed against a live packet: a documented "length byte at offset 4,
			// name at offset 5+" layout does not match what AOG actually sends — the
			// payload was exactly N raw UTF-8 name bytes, nothing else. An empty
			// payload means the field is closed.
			// The stack sends the latest value, at most every 200 ms, so a close and reopen inside that window reaches clients as one unbroken 1
			tcServer->set_task_totals_active(!data.empty());
			if (data.empty())
			{
				if (hasActiveField)
				{
					log("Field") << "Field closed: " << currentFieldName << std::endl;
				}
				currentFieldName.clear();
				hasActiveField = false;
				// Invalidate any in-flight track context immediately — broadcasting
				// DDI 508 without a field to scope it to would defeat the point of the
				// field index folded into it below.
				currentTrackContext.valid = false;
			}
			else
			{
				constexpr std::size_t MAX_FIELD_NAME_BYTES = 248;
				std::size_t nameLength = data.size();
				if (nameLength > MAX_FIELD_NAME_BYTES)
				{
					log("Field") << "PGN 0xF3 name of " << nameLength << " bytes exceeds the documented "
					             << MAX_FIELD_NAME_BYTES << "-byte max; truncating." << std::endl;
					nameLength = MAX_FIELD_NAME_BYTES;
				}

				std::string fieldName(reinterpret_cast<const char *>(data.data()), nameLength);
				if (fieldName != currentFieldName || !hasActiveField)
				{
					currentFieldName = fieldName;
					currentFieldIndex = fieldRegistry.get_or_assign_index(fieldName);
					hasActiveField = true;
					log("Field") << "Field opened: " << currentFieldName << " (index " << currentFieldIndex << ")" << std::endl;
					on_aog_field_opened("opened field '" + fieldName + "'");
				}
			}
		}
		else if (pgn == 0xF4) // 244 - Guidance Track Context
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();

			// Always update currentTrackContext: when AOG sends valid=false
			// (guidance off / no active track), the context must be invalidated
			// so the TC stops broadcasting stale track data.
			// Note: parse() handles short-payload validation internally.
			currentTrackContext = trackProvider.parse(data);

			// AOG's own guidance reference ID (see GuidanceTrackProvider) is only unique
			// within whichever field AOG currently has open — fold in the field's own
			// persistent index (upper 16 bits) so DDI 508 is unique across fields too.
			// Without an active field, there's nothing to scope the ID to — don't send it.
			if (currentTrackContext.valid)
			{
				if (hasActiveField)
				{
					currentTrackContext.guidanceReferenceLineId =
					  (static_cast<std::uint32_t>(currentFieldIndex) << 16) |
					  (currentTrackContext.guidanceReferenceLineId & 0xFFFFu);
				}
				else
				{
					currentTrackContext.valid = false;
				}
			}
		}
		else if (pgn == 0xF2 && data.size() >= 6) // Process Data
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			auto identifier = static_cast<isobus::DataDescriptionIndex>(data[0] | (data[1] << 8));

			const std::uint32_t rawValue =
			  static_cast<std::uint32_t>(data[2]) |
			  (static_cast<std::uint32_t>(data[3]) << 8) |
			  (static_cast<std::uint32_t>(data[4]) << 16) |
			  (static_cast<std::uint32_t>(data[5]) << 24);
			const std::int32_t value = static_cast<std::int32_t>(rawValue);
			if (identifier == isobus::DataDescriptionIndex::ActualSpeed)
			{
				lastSpeedValue = value; // Store the full precision value
				std::uint16_t speed = std::abs(value);
				auto direction = value < 0 ? isobus::MachineDirection::Reverse : isobus::MachineDirection::Forward;
				if (speedMessagesInterface)
				{
					speedMessagesInterface->groundBasedSpeedTransmitData.set_machine_direction_of_travel(direction);
					speedMessagesInterface->wheelBasedSpeedTransmitData.set_machine_direction_of_travel(direction);
					speedMessagesInterface->machineSelectedSpeedTransmitData.set_machine_direction_of_travel(direction);

					speedMessagesInterface->groundBasedSpeedTransmitData.set_machine_speed(speed);
					speedMessagesInterface->wheelBasedSpeedTransmitData.set_machine_speed(speed);
					speedMessagesInterface->machineSelectedSpeedTransmitData.set_machine_speed(speed);
				}
				if (nmea2000MessageInterface)
				{
					auto &cog_sog_message = nmea2000MessageInterface->get_cog_sog_transmit_message();
					cog_sog_message.set_sequence_id(nmea2000SequenceIdentifier++);
					cog_sog_message.set_speed_over_ground(speed / 10);
					cog_sog_message.set_course_over_ground(0); // TODO: Implement course
					cog_sog_message.set_course_over_ground_reference(isobus::NMEA2000Messages::CourseOverGroundSpeedOverGroundRapidUpdate::CourseOverGroundReference::NotApplicableOrNull);
				}
			}
			else if (identifier == isobus::DataDescriptionIndex::GuidanceLineDeviation)
			{
				lastXteValue = value;
				std::int32_t xte = value / 1000; // Convert from mm to m
				static const std::uint8_t xteMode = 0b00000001;
				xteSid = xteSid % 253 + 1;

				std::uint8_t status = 0; // TODO: navigation terminated status

				std::array<std::uint8_t, 8> xteData = {
					xteSid, // Sequence ID
					static_cast<std::uint8_t>(xteMode | 0b00110000 | (status == 1 ? 0b00000000 : 0b01000000)), // XTE mode (4 bits) + Reserved (2 bits set to 1) + Navigation Terminated (2 bits)
					static_cast<std::uint8_t>(xte & 0xFF), // XTE LSB
					static_cast<std::uint8_t>((xte >> 8) & 0xFF), // XTE
					static_cast<std::uint8_t>((xte >> 16) & 0xFF), // XTE
					static_cast<std::uint8_t>((xte >> 24) & 0xFF), // XTE MSB
					0xFF, // Reserved byte 1 (all bits set to 1)
					0xFF // Reserved byte 2 (all bits set to 1)
				};
				if (isobus::SystemTiming::time_expired_ms(lastXteTransmit, 1000)) // Transmit every second
				{
					if (isobus::CANNetworkManager::CANNetwork.send_can_message(0x1F903, xteData.data(), xteData.size(), tcCF))
					{
						lastXteTransmit = isobus::SystemTiming::get_timestamp_ms();
					}
				}
			}
			else if (static_cast<std::uint16_t>(identifier) == 597 /*isobus::DataDescriptionIndex::TotalDistance*/)
			{
				const std::uint32_t distanceMm = distanceCounter.update(value);
				if (speedMessagesInterface)
				{
					speedMessagesInterface->groundBasedSpeedTransmitData.set_machine_distance(distanceMm);
					speedMessagesInterface->wheelBasedSpeedTransmitData.set_machine_distance(distanceMm);
					speedMessagesInterface->machineSelectedSpeedTransmitData.set_machine_distance(distanceMm);
				}
			}
		}
	};
	udpConnections->set_packet_handler(packetHandler);
	udpConnections->open();

	log() << "UDP connections opened." << std::endl;
}

namespace
{
	// The main loop calls Application::update() as fast as it can (see main.cpp), and every
	// periodic transmit in this function — TECU speed, TC status, FEE6, ... — depends on that
	// happening often enough. There's no dedicated timer for any of them; they're all paced by
	// however quickly this one function keeps getting called. If something upstream in this same
	// call chain (or the logging it does) ever blocks, everything downstream of it here falls
	// behind together, silently, with nothing in the CAN traces to explain why. This just makes
	// that visible: warn once an iteration gap exceeds a threshold, rather than only ever finding
	// out from a field report months later.
	void warn_if_late(const char *label, std::uint32_t &lastCallMs, std::uint32_t thresholdMs)
	{
		std::uint32_t now = isobus::SystemTiming::get_timestamp_ms();
		if ((0 != lastCallMs) && isobus::SystemTiming::time_expired_ms(lastCallMs, thresholdMs))
		{
			log("Timing") << label << " was late by " << (now - lastCallMs - thresholdMs)
			              << " ms (gap " << (now - lastCallMs) << " ms, threshold " << thresholdMs << " ms)" << std::endl;
		}
		lastCallMs = now;
	}
}

bool Application::update()
{
	static std::uint32_t lastHeartbeatTransmit = 0;
	static std::uint32_t lastUpdateCallMs = 0;
	static std::uint32_t lastSpeedUpdateCallMs = 0;
	static std::uint32_t lastTcServerUpdateCallMs = 0;

	// A gap here means Application::update() itself wasn't called often enough — the
	// whole chain below (TC server, TECU, speed messages, NMEA2000) shares this one call.
	warn_if_late("Application::update()", lastUpdateCallMs, 200);

	udpConnections->handle_incoming_packets();
	update_tecu();

	if (is_tc_quiet())
	{
		// Not calling update() also holds the stack's own TC Status; messages wait in its queue
		lastTcServerUpdateCallMs = 0;
		tcServer->clear_stale_clients();
	}
	else
	{
		tcServer->request_measurement_commands();
		warn_if_late("tcServer->update()", lastTcServerUpdateCallMs, 200);
		tcServer->update();
		recover_stale_clients();
	}
	if (tcFunctionalities)
		tcFunctionalities->update();
	if (tecuFunctionalities)
		tecuFunctionalities->update();
	if (speedMessagesInterface)
	{
		warn_if_late("speedMessagesInterface->update()", lastSpeedUpdateCallMs, 200);
		speedMessagesInterface->update();
	}
	if (nmea2000MessageInterface)
		nmea2000MessageInterface->update();

	// Transmit PGN 65033 once on power-up (ISO 11783-7 B.24.3 repetition
	// rate: "on power-up, and then on request").
	// The send fails until the TECU has claimed an address (or if the transmit queue rejects it),
	// so only stop once it went out and retry once a second until then.
	static std::uint32_t lastFacilitiesAttemptMs = 0;
	// A secondary TECU waits until it knows what the other Tractor ECUs provide.
	if (!tractorFacilitiesSentOnPowerUp && tractorFacilities && tecuPlanSettled &&
	    isobus::SystemTiming::time_expired_ms(lastFacilitiesAttemptMs, 1000))
	{
		lastFacilitiesAttemptMs = isobus::SystemTiming::get_timestamp_ms();
		tractorFacilitiesSentOnPowerUp = tractorFacilities->send_facilities_response();
	}

	if (vtClient)
		update_vt_client();

	log_section_demand();
	static std::uint32_t lastSectionDemandCheckMs = 0;
	if (isobus::SystemTiming::time_expired_ms(lastSectionDemandCheckMs, 1000))
	{
		check_section_demand();
		lastSectionDemandCheckMs = isobus::SystemTiming::get_timestamp_ms();
	}

	// Check for TC address conflicts every 15 seconds
	static std::uint32_t lastConflictCheck = 0;
	if (isobus::SystemTiming::time_expired_ms(lastConflictCheck, 15000))
	{
		const bool conflictActive = check_tc_address_conflict(tcCF);
		if (conflictActive)
		{
			send_hardware_message("TC address conflict: preferred address in use", 20, HW_MSG_ALERT);
		}
		else if (tcAddressConflictActive)
		{
			send_hardware_message("TC address conflict resolved", 5, HW_MSG_INFO);
		}
		tcAddressConflictActive = conflictActive;
		lastConflictCheck = isobus::SystemTiming::get_timestamp_ms();
	}

	static std::uint32_t lastGlobalRtsReportMs = 0;
	if (isobus::SystemTiming::time_expired_ms(lastGlobalRtsReportMs, 60000))
	{
		report_global_rts_counts();
		lastGlobalRtsReportMs = isobus::SystemTiming::get_timestamp_ms();
	}

	// Diff active implement clients once per second so disconnect messages retain prior metadata.
	static std::uint32_t lastImplementScanMs = 0;
	if (isobus::SystemTiming::time_expired_ms(lastImplementScanMs, 1000))
	{
		std::map<std::uint64_t, ImplementSnapshot> currentImplementSnapshots;
		for (auto &client : tcServer->get_clients())
		{
			auto &state = client.second;
			if (state.get_number_of_sections() > 0)
			{
				const ImplementDetails details = derive_implement_details(state);
				currentImplementSnapshots[client.first->get_NAME().get_full_name()] = { details.displayName, details.sections, details.widthText };
			}
		}

		for (const auto &[name, implement] : currentImplementSnapshots)
		{
			if (implementSnapshots.find(name) == implementSnapshots.end())
			{
				if (implement.sections > 64)
				{
					// Leads with the limit: the 60-byte banner cap cuts the end, and the name can be long.
					send_hardware_message("Only 64 of " + std::to_string(implement.sections) + " sections switch: " + implement.displayName, 20, HW_MSG_ALERT);
					continue;
				}
				std::ostringstream message;
				message << "Implement: " << implement.displayName << " (" << static_cast<int>(implement.sections) << " sections";
				if (!implement.widthText.empty())
				{
					message << ", " << implement.widthText << " m";
				}
				message << ")";
				send_hardware_message(message.str(), 5, HW_MSG_INFO);
			}
		}

		for (const auto &[name, implement] : implementSnapshots)
		{
			if (currentImplementSnapshots.find(name) == currentImplementSnapshots.end())
			{
				send_hardware_message("Implement lost: " + implement.displayName, 10, HW_MSG_ALERT);
			}
		}

		implementSnapshots = std::move(currentImplementSnapshots);
		lastImplementScanMs = isobus::SystemTiming::get_timestamp_ms();
	}

	// This is deferred from setup_control_functions() until UDP is ready.
	if (tecuAddressClaimFailed)
	{
		send_hardware_message("TECU failed to claim an address", 10, HW_MSG_ALERT);
		tecuAddressClaimFailed = false;
	}

	// Send section control heartbeat to AOG every 100ms (PGN 0xF0, source 0x80)
	// When no clients with sections, send 0 sections as heartbeat so AOG knows TC is alive
	if (isobus::SystemTiming::time_expired_ms(lastHeartbeatTransmit, 100))
	{
		bool anyClientWithSections = false;
		for (auto &client : tcServer->get_clients())
		{
			auto &state = client.second;

			// Skip clients with no sections (e.g., tractors or non-implement devices)
			if (state.get_number_of_sections() == 0)
			{
				continue;
			}

			anyClientWithSections = true;
			std::vector<uint8_t> data = { state.is_section_control_enabled(), state.get_number_of_sections() };

			std::uint8_t sectionIndex = 0;
			while (sectionIndex < state.get_number_of_sections())
			{
				std::uint8_t byte = 0;
				for (std::uint8_t i = 0; i < 8; i++)
				{
					if (sectionIndex < state.get_number_of_sections())
					{
						byte |= (state.get_section_actual_state(sectionIndex) == SectionState::ON) << i;
						sectionIndex++;
					}
				}
				data.push_back(byte);
			}
			udpConnections->send(0x80, 0xF0, data);
		}

		// If no clients with sections, send heartbeat with 0 sections
		if (settings->is_aog_heartbeat_enabled() && !anyClientWithSections)
		{
			std::vector<uint8_t> heartbeatData = { 0, 0 }; // section control disabled, 0 sections
			udpConnections->send(0x80, 0xF0, heartbeatData);
		}

		lastHeartbeatTransmit = isobus::SystemTiming::get_timestamp_ms();
	}

	// Send J1939 PGN 65256 every 100ms (0.1 seconds)
	if (isobus::SystemTiming::time_expired_ms(lastJ1939SpeedTransmit, 100) && tecuCF && tecuCF->get_address_valid() &&
	    tecuPlan.sends(TecuMessage::VehicleDirectionSpeed))
	{
		std::uint16_t speed_j1939 = (static_cast<std::uint32_t>(std::abs(lastSpeedValue)) * 576u + 312u) / 625u; // mm/s -> (km/h)*256
		std::array<std::uint8_t, 8> j1939_speed_data = {
			0xFF,
			0xFF, // Compass Bearing (SPN 165)
			static_cast<std::uint8_t>(speed_j1939 & 0xFF),
			static_cast<std::uint8_t>((speed_j1939 >> 8) & 0xFF), // Machine Speed MSB (SPN 517)
			0xFF,
			0xFF, // Pitch (SPN 583)
			0xFF,
			0xFF // Altitude (SPN 580)
		};
		if (isobus::CANNetworkManager::CANNetwork.send_can_message(0xFEE8, j1939_speed_data.data(), j1939_speed_data.size(), tecuCF))
		{
			lastJ1939SpeedTransmit = isobus::SystemTiming::get_timestamp_ms();
		}
	}

	// Send Task Controller Status message every 2 seconds (ISO 11783-10 B.8.1)
	{
		static std::uint32_t lastLateWarningMs = 0;
		if ((0 != lastTCStatusTransmit) && tcCF && tcCF->get_address_valid() &&
		    isobus::SystemTiming::time_expired_ms(lastTCStatusTransmit, 2500) &&
		    isobus::SystemTiming::time_expired_ms(lastLateWarningMs, 2500))
		{
			// The 2000ms trigger below already fired late — Application::update() (or something
			// ahead of it in that call chain) wasn't reached often enough to catch it on time.
			// Re-warn at most every 2.5s while this persists, rather than once per ~1ms tick.
			log("Timing") << "TC Status transmit is late by "
			              << (isobus::SystemTiming::get_timestamp_ms() - lastTCStatusTransmit - 2000) << " ms" << std::endl;
			lastLateWarningMs = isobus::SystemTiming::get_timestamp_ms();
		}
	}
	if (is_tc_quiet())
	{
		lastTCStatusTransmit = 0; // Send right away when the quiet period ends, without a "late" warning
	}
	else if (isobus::SystemTiming::time_expired_ms(lastTCStatusTransmit, 2000) && tcCF && tcCF->get_address_valid())
	{
		static bool firstStatusSent = false;
		send_task_controller_status_message();
		if (!firstStatusSent)
		{
			log("TC Status") << "First TC Status message sent (PGN 0xCB00)" << std::endl;
			firstStatusSent = true;
		}
	}

	// Send GNSS quality (DDI 514) to implements every 250 ms
	static std::uint32_t lastGnssSendMs = 0;
	if (tcServer && isobus::SystemTiming::time_expired_ms(lastGnssSendMs, 250))
	{
		// PGN 0xD6 is an independently-timed stream, so the two ways of not having a fresh value mean different things.
		// Never received: AgIO isn't forwarding it to 8888, or AOG runs in Simulator mode, which doesn't produce it.
		// Fall back to 1 (weakest real GNSS fix), not 0 (No GNSS): some implements gate TRACK/section control on GNSS
		// quality being non-zero. Received and then stale: the NMEA stream itself stopped (e.g. the receiver cable came
		// loose), so send 0 rather than claim a fix the tractor no longer has. This also applies when switching from a
		// real receiver to Simulator mid-session, until the TC is restarted.
		std::uint8_t quality = 1;
		if (lastGnssQualityMs != 0)
		{
			const bool gnssQualityFresh = !isobus::SystemTiming::time_expired_ms(lastGnssQualityMs, GNSS_QUALITY_TIMEOUT_MS);
			quality = gnssQualityFresh ? gnssFixQuality : 0;
		}
		tcServer->send_gnss_quality(quality);
		lastGnssSendMs = isobus::SystemTiming::get_timestamp_ms();
	}

	// Send guidance track data (DDI 507-511, 513) to implements every 250 ms
	static std::uint32_t lastTrackSendMs = 0;
	if (tcServer && isobus::SystemTiming::time_expired_ms(lastTrackSendMs, 250))
	{
		// AOG only sends PGN 0xF4 when the guidance track actually changes (no heartbeat) —
		// long gaps between packets are the normal state while driving straight, not staleness.
		// Only clear the context on a real AOG disconnect (edge-triggered, not every tick).
		const bool aogConnectedNow = is_aog_connected();
		if (!aogConnectedNow && aogWasConnectedForTrack)
		{
			currentTrackContext.valid = false;
			trackProvider.reset(); // Treat next packet as fresh start after the gap
		}
		aogWasConnectedForTrack = aogConnectedNow;

		tcServer->send_guidance_track_data(currentTrackContext, lastXteValue);
		lastTrackSendMs = isobus::SystemTiming::get_timestamp_ms();
	}

	return true;
}

bool Application::is_aog_connected() const
{
	return (lastAogPacketMs != 0) && !isobus::SystemTiming::time_expired_ms(lastAogPacketMs, AOG_CONNECTION_TIMEOUT_MS);
}

void Application::send_hardware_message(const std::string &text, std::uint8_t duration, std::uint8_t color)
{
	if (!text.empty())
	{
		static constexpr std::size_t MAX_TEXT_BYTES = 60;
		std::size_t textLength = text.size();
		if (textLength > MAX_TEXT_BYTES)
		{
			textLength = MAX_TEXT_BYTES;
			while ((textLength > 0) && ((static_cast<unsigned char>(text[textLength]) & 0xC0) == 0x80))
			{
				textLength--;
			}
		}

		const std::string message = text.substr(0, textLength);
		if (!message.empty())
		{
			std::vector<std::uint8_t> data = { duration, color };
			data.reserve(2 + message.size());
			data.insert(data.end(), message.begin(), message.end());
			const bool sent = udpConnections->send(0x80, 0xDD, data);

			log("Hardware Message") << (sent ? "" : "(send failed) ") << message << std::endl;
		}
	}
}

Application::ImplementDetails Application::derive_implement_details(ClientState &state) const
{
	ImplementDetails details;
	details.sections = state.get_number_of_sections();
	auto &pool = state.get_pool();
	if (auto deviceObject = pool.get_object_by_index(0))
	{
		const std::string designator = deviceObject->get_designator();
		if (!designator.empty())
		{
			details.displayName = designator;
		}
	}

	std::int32_t totalWidthMillimetres = 0;
	const auto geometry = isobus::DeviceDescriptorObjectPoolHelper::get_implement_geometry(pool);
	if (!geometry.booms.empty())
	{
		const auto &boom = geometry.booms.front();
		if (boom.xOffset_mm || boom.yOffset_mm)
		{
			std::ostringstream offsetText;
			offsetText << std::fixed << std::setprecision(2);
			if (boom.xOffset_mm)
			{
				offsetText << "X:" << std::showpos
				           << (static_cast<double>(boom.xOffset_mm.get()) / 1000.0)
				           << std::noshowpos;
			}
			else
			{
				offsetText << "X:n/a";
			}
			offsetText << " ";
			if (boom.yOffset_mm)
			{
				offsetText << "Y:" << std::showpos
				           << (static_cast<double>(boom.yOffset_mm.get()) / 1000.0)
				           << std::noshowpos;
			}
			else
			{
				offsetText << "Y:n/a";
			}
			details.boomOffsetText = offsetText.str();
		}
	}

	for (const auto &boom : geometry.booms)
	{
		for (const auto &section : boom.sections)
		{
			if (section.width_mm)
			{
				totalWidthMillimetres += section.width_mm.get();
			}
		}
		for (const auto &subBoom : boom.subBooms)
		{
			if (subBoom.sections.empty() && subBoom.width_mm)
			{
				totalWidthMillimetres += subBoom.width_mm.get();
			}
			for (const auto &section : subBoom.sections)
			{
				if (section.width_mm)
				{
					totalWidthMillimetres += section.width_mm.get();
				}
			}
		}
	}
	if (totalWidthMillimetres > 0)
	{
		std::ostringstream widthText;
		widthText << std::fixed << std::setprecision(2) << (static_cast<double>(totalWidthMillimetres) / 1000.0);
		details.widthText = widthText.str();
	}

	return details;
}

void Application::start_tc_quiet_period(const std::string &reason)
{
	tcQuietUntilMs = isobus::SystemTiming::get_timestamp_ms() + TC_QUIET_PERIOD_MS;
	if (0 == tcQuietUntilMs)
	{
		tcQuietUntilMs = 1; // 0 means "not quiet"
	}
	log("TC") << "Holding TC Status for " << TC_QUIET_PERIOD_MS << " ms (" << reason
	          << ") so connected implements drop their connection and reconnect" << std::endl;
}

bool Application::is_tc_quiet()
{
	if (0 == tcQuietUntilMs)
	{
		return false;
	}
	// Signed difference so the comparison survives timestamp wrap-around
	if (static_cast<std::int32_t>(isobus::SystemTiming::get_timestamp_ms() - tcQuietUntilMs) < 0)
	{
		return true;
	}
	tcQuietUntilMs = 0;
	log("TC") << "Quiet period over, sending TC Status again" << std::endl;
	return false;
}

void Application::recover_stale_clients()
{
	for (const auto &client : tcServer->take_stale_clients())
	{
		const std::uint64_t name = client->get_NAME().get_full_name();
		std::ostringstream clientText;
		clientText << "0x" << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << static_cast<int>(client->get_address())
		           << " (NAME " << std::dec << name << ")";

		if ((0 != lastStaleClientRecoveryMs) &&
		    !isobus::SystemTiming::time_expired_ms(lastStaleClientRecoveryMs, STALE_CLIENT_RECOVERY_COOLDOWN_MS))
		{
			continue; // Give the clients of the last quiet period time to reconnect
		}

		auto &recoveries = staleClientRecoveries[name];
		if (recoveries >= MAX_STALE_CLIENT_RECOVERIES)
		{
			if (MAX_STALE_CLIENT_RECOVERIES == recoveries)
			{
				log("TC") << "Client " << clientText.str() << " is still talking to us without being connected after "
				          << static_cast<int>(MAX_STALE_CLIENT_RECOVERIES)
				          << " quiet periods; giving up. Power-cycle the implement to reconnect it." << std::endl;
				send_hardware_message("Implement not reconnecting: power-cycle it", 20, HW_MSG_ALERT);
				recoveries++; // Log once
			}
			continue;
		}

		recoveries++;
		lastStaleClientRecoveryMs = isobus::SystemTiming::get_timestamp_ms();
		log("TC") << "Client " << clientText.str() << " is talking to us as if connected, but it is not one of our clients "
		          << "(it missed a TC restart or timeout). Reconnecting it, attempt " << static_cast<int>(recoveries)
		          << " of " << static_cast<int>(MAX_STALE_CLIENT_RECOVERIES) << "." << std::endl;
		send_hardware_message("Reconnecting implement", 5, HW_MSG_INFO);
		start_tc_quiet_period("stale client " + clientText.str());
		break; // One quiet period reconnects every client
	}
}

std::string Application::describe_section_demand(const std::vector<bool> &demand, std::uint8_t numberOfSections)
{
	// Sections that are on, as ranges: "4 on: 3-6"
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

void Application::log_section_demand()
{
	if ((0 == sectionDemandChangesSinceLog) ||
	    !isobus::SystemTiming::time_expired_ms(lastSectionDemandLogMs, SECTION_DEMAND_LOG_INTERVAL_MS))
	{
		return;
	}

	if (sectionDemand != loggedSectionDemand)
	{
		std::uint8_t numberOfSections = 0;
		for (auto &client : tcServer->get_clients())
		{
			numberOfSections = std::max(numberOfSections, client.second.get_number_of_sections());
		}

		std::ostream &line = log("AOG");
		line << "Section demand (PGN 229): " << describe_section_demand(sectionDemand, numberOfSections);
		if (sectionDemandChangesSinceLog > 1)
		{
			line << " (" << (sectionDemandChangesSinceLog - 1) << " intermediate changes not logged)";
		}
		line << std::endl;
		loggedSectionDemand = sectionDemand;
	}
	sectionDemandChangesSinceLog = 0;
	lastSectionDemandLogMs = isobus::SystemTiming::get_timestamp_ms();
}

void Application::check_section_demand()
{
	const bool arriving = (0 != lastSectionDemandMs) && !isobus::SystemTiming::time_expired_ms(lastSectionDemandMs, SECTION_DEMAND_TIMEOUT_MS);
	if (arriving != sectionDemandArriving)
	{
		sectionDemandArriving = arriving;
		log("AOG") << (arriving ? "Section demand (PGN 229) started arriving"
		                        : "Section demand (PGN 229) stopped arriving (AOG sends it only while a field is open)")
		           << std::endl;
	}

	const std::uint32_t nowMs = isobus::SystemTiming::get_timestamp_ms();
	for (auto &client : tcServer->get_clients())
	{
		auto &state = client.second;
		const std::uint64_t name = client.first->get_NAME().get_full_name();
		std::vector<bool> actual;
		bool demanded = false;
		for (std::uint8_t i = 0; i < state.get_number_of_sections(); i++)
		{
			actual.push_back(SectionState::ON == state.get_section_actual_state(i));
			demanded = demanded || (arriving && (i < sectionDemand.size()) && sectionDemand[i]);
		}
		const bool working = (actual.end() != std::find(actual.begin(), actual.end(), true));

		const std::string clientText = format_hex_address(client.first->get_address());

		if (!state.is_section_control_enabled() || !working || demanded)
		{
			auto tracked = workingWithoutDemand.find(name);
			if (workingWithoutDemand.end() != tracked)
			{
				if (tracked->second.warned)
				{
					log("AOG") << "Client " << clientText << " sections follow AOG's section control again" << std::endl;
				}
				workingWithoutDemand.erase(tracked);
			}
			continue;
		}

		auto &tracked = workingWithoutDemand.try_emplace(name, WorkingWithoutDemand{ nowMs, false }).first->second;
		if (!tracked.warned && ((nowMs - tracked.sinceMs) >= WORKING_WITHOUT_DEMAND_WARNING_MS))
		{
			tracked.warned = true;
			log("AOG") << "WARNING: client " << clientText << " has been in automatic and working for "
			           << (WORKING_WITHOUT_DEMAND_WARNING_MS / 1000) << " s (actual: "
			           << describe_section_demand(actual, state.get_number_of_sections()) << ") but AOG "
			           << (arriving ? "asks for no sections. Is AOG's section Auto button on?"
			                        : "sends no section states. Is a field open in AOG?")
			           << std::endl;
			send_hardware_message(arriving ? "Implement working, AOG sections off: turn on section Auto"
			                               : "Implement working but no field is open in AOG",
			                      20,
			                      HW_MSG_ALERT);
		}
	}
}

void Application::send_task_controller_status_message()
{
	// ISO 11783-10 B.8.1 Task Controller Status message
	// PGN: 0xCB00 (Process Data), Command: 0x0E (Task Controller Status)
	// Transmission rate: 2 seconds, Global destination
	//
	// Byte 1: Bits 4-1 = 0x0E (Command), Bits 8-5 = 0x0F (Element nibble NA)
	// Byte 2: 0xFF (Element number MSB - not available)
	// Bytes 3-4: 0xFFFF (DDI - not available)
	// Byte 5: Status bits
	//   Bit 1 = Task totals active (1 = active, 0 = not active)
	//   Bit 2 = TC busy saving data
	//   Bit 3 = TC busy reading data
	//   Bit 4 = TC busy executing B.6 command
	//   Bit 8 = TC out of memory
	// Byte 6: Source address of client for B.6 command (0 if not applicable)
	// Byte 7: B.6 command being executed (0 if not applicable)
	// Byte 8: Reserved

	std::uint8_t statusByte = 0x00;
	if (tcServer && tcServer->get_task_totals_active())
	{
		statusByte |= 0x01; // Bit 1: Task totals active
	}
	// Bits 2-4 and 8 are always 0 for now (not busy, not out of memory)

	std::array<std::uint8_t, 8> tcStatusData = {
		0xFE, // Byte 1: Command 0x0E + Element nibble 0xF
		0xFF, // Byte 2: Element number MSB (not available)
		0xFF, // Byte 3: DDI LSB (not available)
		0xFF, // Byte 4: DDI MSB (not available)
		statusByte, // Byte 5: TC Status
		0x00, // Byte 6: Client SA for B.6 command (not applicable)
		0x00, // Byte 7: B.6 command being executed (not applicable)
		0xFF // Byte 8: Reserved
	};

	// Send to global destination (0xFF) - broadcast to all nodes
	// Using 4-arg version: PGN, data, length, source CF (destination is implicit in PGN for broadcast)
	const auto transmitAttemptTimestamp = isobus::SystemTiming::get_timestamp_ms();
	if (!isobus::CANNetworkManager::CANNetwork.send_can_message(0xCB00, tcStatusData.data(), tcStatusData.size(), tcCF))
	{
		log("TC Status") << "Failed to send TC Status message!" << std::endl;
	}

	// Update the transmit timestamp for every send attempt so failed sends
	// still respect the minimum 2-second transmit period.
	lastTCStatusTransmit = transmitAttemptTimestamp;
}

void Application::setup_vt_client()
{
	vtObjectPool.assign(std::begin(AOG_TC_IOP_DATA), std::end(AOG_TC_IOP_DATA));
	log("VT") << "Loaded embedded object pool (" << vtObjectPool.size() << " bytes)" << std::endl;

	// Partner filter for any Virtual Terminal server on the bus.
	const isobus::NAMEFilter filterVirtualTerminal(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	auto partnerVT = isobus::CANNetworkManager::CANNetwork.create_partnered_control_function(0, { filterVirtualTerminal });

	vtClient = std::make_shared<isobus::VirtualTerminalClient>(partnerVT, tcCF);

	// Include the scaling contract in the VT cache key so terminals do not
	// reuse an unscaled pool stored by an older build with the same IOP bytes.
	auto poolVersionData = vtObjectPool;
	const std::string scalingCacheSalt =
	  "scaled:" + std::to_string(ISO_MASK_SIZE) + ":" + std::to_string(ISO_DESIGNATOR_HEIGHT) + ":v2";
	poolVersionData.insert(poolVersionData.end(), scalingCacheSalt.begin(), scalingCacheSalt.end());
	const std::string poolHash = isobus::IOPFileInterface::hash_object_pool_to_version(poolVersionData);
	vtClient->set_object_pool(0, vtObjectPool.data(), static_cast<std::uint32_t>(vtObjectPool.size()), poolHash);
	vtClient->set_object_pool_scaling(0, ISO_MASK_SIZE, ISO_DESIGNATOR_HEIGHT);

	vtClient->get_vt_soft_key_event_dispatcher().add_listener([this](const isobus::VirtualTerminalClient::VTKeyEvent &event) {
		if (event.keyEvent == isobus::VirtualTerminalClient::KeyActivationCode::ButtonPressedOrLatched)
		{
			const std::lock_guard<std::mutex> lock(vtEventsMutex);
			pendingVtSoftKey = event.objectID;
		}
	});
	vtClient->get_vt_button_event_dispatcher().add_listener([](const isobus::VirtualTerminalClient::VTKeyEvent &event) {
		log("VT") << "Button event, key=" << static_cast<int>(event.keyNumber) << std::endl;
	});
	vtUpdateHelper = std::make_unique<isobus::VirtualTerminalClientUpdateHelper>(vtClient);
	vtUpdateHelper->add_tracked_numeric_value(VTSpeedValue, 0);
	vtUpdateHelper->add_tracked_numeric_value(VTXteValue, 0);
	vtUpdateHelper->add_tracked_numeric_value(ConfigNmeaSend, settings->is_nmea_send_enabled());
	vtUpdateHelper->add_tracked_numeric_value(ConfigTecuEnabled, settings->is_tecu_enabled());

	vtClient->get_vt_change_numeric_value_event_dispatcher().add_listener([this](const isobus::VirtualTerminalClient::VTChangeNumericValueEvent &event) {
		if (event.objectID == ConfigNmeaSend || event.objectID == ConfigTecuEnabled)
		{
			const std::lock_guard<std::mutex> lock(vtEventsMutex);
			pendingVtValues[event.objectID] = event.value;
		}
	});
	vtUpdateHelper->initialize();

	log("VT") << "VT client created; waiting for a VT server on the bus." << std::endl;
}

void Application::send_vt_string_if_changed(std::uint16_t objectID, const std::string &value)
{
	auto cached = lastVtStrings.find(objectID);
	if (cached != lastVtStrings.end() && cached->second == value)
	{
		return;
	}
	vtClient->send_change_string_value(objectID, value);
	lastVtStrings[objectID] = value;
}

void Application::try_start_vt_client()
{
	auto vtPartner = vtClient->get_partner_control_function();
	if (vtPartner && vtPartner->get_address_valid())
	{
		vtClient->initialize(false);
		vtClientStarted = true;
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
		log("VT") << "VT server detected at address " << static_cast<int>(vtPartner->get_address()) << ", VT client initialized (manual update mode)." << std::endl;
	}
}

void Application::handle_vt_disconnected()
{
	if (vtWasConnected)
	{
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
		vtConnectionWarningLogged = false;
		vtCapabilitiesLogged = false;
	}
	else if (vtDisconnectedSinceMs == 0)
	{
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
	}
	vtWasConnected = false;

	if ((!vtConnectionWarningLogged) &&
	    isobus::SystemTiming::time_expired_ms(vtDisconnectedSinceMs, 30000))
	{
		log("VT") << "WARNING: VT address was detected, but the client did not connect within 30 seconds. "
		          << "Reported VT capabilities: screen=" << vtClient->get_number_x_pixels() << "x" << vtClient->get_number_y_pixels()
		          << ", softkey=" << static_cast<int>(vtClient->get_softkey_x_axis_pixels()) << "x" << static_cast<int>(vtClient->get_softkey_y_axis_pixels())
		          << ", virtual softkeys=" << static_cast<int>(vtClient->get_number_virtual_softkeys())
		          << ", physical softkeys=" << static_cast<int>(vtClient->get_number_physical_softkeys())
		          << ". The pool requires five navigation softkeys. Check VT paging support and clear the terminal's cached/stored object pool before retrying."
		          << std::endl;
		vtConnectionWarningLogged = true;
	}

	lastVtStrings.clear();
	vtConfigSynced = false;
}

void Application::log_vt_capabilities_once()
{
	if (!vtCapabilitiesLogged)
	{
		const auto virtualSoftkeys = vtClient->get_number_virtual_softkeys();
		const auto physicalSoftkeys = vtClient->get_number_physical_softkeys();
		log("VT") << "Connected to VT version "
		          << static_cast<int>(vtClient->get_connected_vt_version())
		          << ": screen=" << vtClient->get_number_x_pixels() << "x" << vtClient->get_number_y_pixels()
		          << ", softkey=" << static_cast<int>(vtClient->get_softkey_x_axis_pixels()) << "x" << static_cast<int>(vtClient->get_softkey_y_axis_pixels())
		          << ", virtual softkeys=" << static_cast<int>(virtualSoftkeys)
		          << ", physical softkeys=" << static_cast<int>(physicalSoftkeys)
		          << std::endl;
		if (virtualSoftkeys < 5)
		{
			log("VT") << "WARNING: This object pool requires five virtual softkeys, but the VT reports "
			          << static_cast<int>(virtualSoftkeys) << "." << std::endl;
		}
		else if (physicalSoftkeys < 5)
		{
			log("VT") << "NOTICE: This object pool uses five navigation softkeys; this VT must provide softkey paging because it reports only "
			          << static_cast<int>(physicalSoftkeys) << " physical softkeys." << std::endl;
		}
		vtCapabilitiesLogged = true;
	}
}

void Application::sync_vt_config_once()
{
	if (!vtConfigSynced)
	{
		vtClient->send_enable_disable_object(
		  ConfigHydliftAuxN,
		  isobus::VirtualTerminalClient::EnableDisableObjectCommand::DisableObject);
		vtClient->send_enable_disable_object(
		  ConfigNmeaRead,
		  isobus::VirtualTerminalClient::EnableDisableObjectCommand::DisableObject);
		vtClient->send_enable_disable_object(
		  ConfigNmeaSend,
		  nmea2000MessageInterface ? isobus::VirtualTerminalClient::EnableDisableObjectCommand::EnableObject : isobus::VirtualTerminalClient::EnableDisableObjectCommand::DisableObject);
		vtClient->send_change_numeric_value(ConfigNmeaSend, settings->is_nmea_send_enabled());
		vtClient->send_change_numeric_value(ConfigTecuEnabled, settings->is_tecu_enabled());
		vtConfigSynced = true;
	}
}

void Application::update_vt_section_map()
{
	if (isobus::SystemTiming::time_expired_ms(lastVtSectionUpdateMs, 100))
	{
		std::string sectionMap = "No sections connected";
		auto clients = tcServer->get_clients(); // snapshot copy — see get_clients()'s declaration
		if (!clients.empty())
		{
			auto &state = clients.begin()->second;
			const auto sectionCount = std::min<std::uint8_t>(state.get_number_of_sections(), 64);
			if (sectionCount > 0)
			{
				sectionMap.clear();
				for (std::uint8_t section = 0; section < sectionCount; ++section)
				{
					if (section != 0)
					{
						sectionMap.push_back((section % 16) == 0 ? '\n' : ' ');
					}
					sectionMap.push_back(state.get_section_actual_state(section) == SectionState::ON ? '1' : '0');
				}
			}
		}
		send_vt_string_if_changed(ImplementSectionMap, sectionMap);
		lastVtSectionUpdateMs = isobus::SystemTiming::get_timestamp_ms();
	}
}

void Application::update_vt_client()
{
	if (!vtClientStarted)
	{
		try_start_vt_client();
		return;
	}

	vtClient->update();
	process_vt_events();

	if (!vtClient->get_is_connected())
	{
		handle_vt_disconnected();
		return;
	}

	if (!vtWasConnected)
	{
		vtWasConnected = true;
		vtDisconnectedSinceMs = 0;
		vtConnectionWarningLogged = false;
	}

	log_vt_capabilities_once();

	if (!vtUpdateHelper)
	{
		return;
	}

	sync_vt_config_once();

	const bool aogConnected = is_aog_connected();
	vtUpdateHelper->set_numeric_value(VTSpeedValue, aogConnected ? static_cast<std::uint32_t>(std::abs(lastSpeedValue)) : 0U);

	vtUpdateHelper->set_numeric_value(VTXteValue, aogConnected ? (static_cast<std::uint32_t>(lastXteValue) ^ 0x80000000U) : 0x80000000U);
	vtUpdateHelper->set_numeric_value(ConfigNmeaSend, settings->is_nmea_send_enabled());
	vtUpdateHelper->set_numeric_value(ConfigTecuEnabled, settings->is_tecu_enabled());

	update_vt_section_map();

	if (!isobus::SystemTiming::time_expired_ms(lastVtStatusUpdateMs, 1000))
	{
		return;
	}
	update_vt_status_strings(aogConnected);
}

void Application::process_vt_events()
{
	std::optional<std::uint16_t> softKey;
	std::map<std::uint16_t, std::uint32_t> values;
	{
		const std::lock_guard<std::mutex> lock(vtEventsMutex);
		softKey.swap(pendingVtSoftKey);
		values.swap(pendingVtValues);
	}
	for (const auto &[objectID, value] : values)
	{
		handle_vt_numeric_value(objectID, value);
	}
	// Queued VT commands survive a reconnect, so a press from before a VT timeout would change the mask in the next session
	if (softKey && vtClient->get_is_connected())
	{
		handle_vt_soft_key(*softKey);
	}
}

void Application::handle_vt_soft_key(std::uint16_t objectID)
{
	std::uint16_t targetMask = 0xFFFF;
	switch (objectID)
	{
		case NavStatus:
			targetMask = DataMask_1000;
			break;
		case NavNetwork:
			targetMask = DataMask_Network;
			break;
		case NavImplement:
			targetMask = DataMask_Implement;
			break;
		case NavDiagnostics:
			targetMask = DataMask_Diagnostics;
			break;
		case NavConfig:
			targetMask = DataMask_Config;
			break;
		default:
			break;
	}

	if (targetMask != 0xFFFF)
	{
		vtClient->send_change_active_mask(WorkingSet_0, targetMask);
		log("VT") << "Navigating to mask " << targetMask << std::endl;
	}
}

void Application::handle_vt_numeric_value(std::uint16_t objectID, std::uint32_t value)
{
	const bool enabled = (value != 0);
	bool handled = true;
	bool saved = true;
	switch (objectID)
	{
		case ConfigNmeaSend:
			if (nmea2000MessageInterface)
			{
				saved = settings->set_nmea_send_enabled(enabled);
				if (saved)
				{
					nmea2000MessageInterface->set_enable_sending_cog_sog_cyclically(enabled && tecuPlan.sends(TecuMessage::CogSogRapidUpdate));
				}
			}
			else
			{
				saved = false;
			}
			break;
		case ConfigTecuEnabled:
			saved = settings->set_tecu_enabled(enabled);
			break;
		default:
			handled = false;
			break;
	}
	if (handled)
	{
		log("VT") << (saved ? "Saved" : "Failed to save") << " configuration object " << objectID << " = " << enabled << std::endl;
	}
	if (handled && !saved)
	{
		bool storedValue = false;
		switch (objectID)
		{
			case ConfigNmeaSend:
				storedValue = settings->is_nmea_send_enabled();
				break;
			case ConfigTecuEnabled:
				storedValue = settings->is_tecu_enabled();
				break;
			default:
				break;
		}
		vtClient->send_change_numeric_value(objectID, storedValue ? 1U : 0U);
	}
}

void Application::update_vt_status_strings(bool aogConnected)
{
	lastVtStatusUpdateMs = isobus::SystemTiming::get_timestamp_ms();

	// Change String Value must not exceed the length declared for the object in the pool
	// (AOG_TC.iop); the VT rejects longer strings with "Invalid string length". Keep every
	// literal below within its object's declared length.
	send_vt_string_if_changed(VTWorkingSetStatusLabel, "AOG IP"); // pool length 6
	send_vt_string_if_changed(VTAogIPStr, udpConnections->get_local_ip_address());
	const std::string packetAge = (lastAogPacketMs == 0) ? "never" : (std::to_string(isobus::SystemTiming::get_time_elapsed_ms(lastAogPacketMs) / 1000) + " s");
	const bool taskRunning = tcServer->get_task_totals_active();
	auto clients = tcServer->get_clients(); // snapshot copy — see get_clients()'s declaration

	std::uint32_t totalSections = 0;
	for (const auto &client : clients)
	{
		totalSections += client.second.get_number_of_sections();
	}

	std::string implementName = "No implement";
	std::string sectionControl = "DISABLED";
	std::string workingWidth = "n/a";
	std::string boomOffset = "n/a";
	std::uint8_t implementSections = 0;
	if (!clients.empty())
	{
		auto &state = clients.begin()->second;
		const ImplementDetails details = derive_implement_details(state);
		implementName = details.displayName;
		sectionControl = state.is_section_control_enabled() ? "ENABLED" : "DISABLED";
		implementSections = details.sections;
		workingWidth = details.widthText.empty() ? "n/a" : details.widthText;
		boomOffset = details.boomOffsetText.empty() ? "n/a" : details.boomOffsetText;
	}
	const std::string implementDisplayName = implementName.substr(0, 16);
	const std::string activeDDOP = clients.empty() ? "none" : implementDisplayName;
	if (boomOffset.size() > 16)
	{
		boomOffset.resize(16);
	}

	bool havePreferredAddress = tcCF && tcCF->get_address_valid() && (tcCF->get_address() == PREFERRED_TC_ADDRESS);
	std::string status = !havePreferredAddress ? "ADDR!" : (aogConnected ? "OK" : "OFF");
	send_vt_string_if_changed(VTWorkingSetStatusStr, status);

	// Count online control functions on the bus (ISOBUS network summary).
	const auto controlFunctions = isobus::CANNetworkManager::CANNetwork.get_control_functions(false);
	std::uint32_t cfCount = 0;
	for (const auto &cf : controlFunctions)
	{
		if (cf && cf->get_address_valid())
		{
			cfCount++;
		}
	}

	std::ostringstream mainImplementStatus;
	mainImplementStatus << "Name             " << implementDisplayName << '\n'
	                    << "Sections         " << totalSections << '\n'
	                    << "Section control  " << sectionControl;

	// Live guidance track from AOG, plus the track control levels the implement reports (DDI 505)
	{
		std::string trackState = "OFF";
		if (!aogConnected)
		{
			trackState = "n/a";
		}
		else if (currentTrackContext.valid)
		{
			trackState = "ref:" + std::to_string(currentTrackContext.guidanceReferenceLineId) +
			  " track:" + std::to_string(currentTrackContext.actualTrackNumber);
		}

		int implementTrackLevels = 0;
		for (const auto &client : clients)
		{
			if (client.second.get_supported_track_control_levels() != 0)
			{
				implementTrackLevels = client.second.get_supported_track_control_levels();
				break;
			}
		}
		std::string trackLevels;
		if (implementTrackLevels & static_cast<int>(TrackControlLevel::Level1))
			trackLevels += "L1 ";
		if (implementTrackLevels & static_cast<int>(TrackControlLevel::Level2))
			trackLevels += "L2 ";
		if (implementTrackLevels & static_cast<int>(TrackControlLevel::Level3))
			trackLevels += "L3 ";
		if (trackLevels.empty())
			trackLevels = "NONE";

		mainImplementStatus << "\nTrack state      " << trackState
		                    << "\nTrack levels     " << trackLevels;
	}
	send_vt_string_if_changed(VTSectionsFromAOGS, mainImplementStatus.str());

	std::ostringstream distanceText;
	if (distanceCounter.totalMm < 1000000U)
	{
		distanceText << std::fixed << std::setprecision(1) << (static_cast<double>(distanceCounter.totalMm) / 1000.0) << " m";
	}
	else
	{
		distanceText << std::fixed << std::setprecision(2) << (static_cast<double>(distanceCounter.totalMm) / 1000000.0) << " km";
	}

	std::ostringstream mainSystemStatus;
	mainSystemStatus << "Control funcs    " << cfCount << '\n'
	                 << "Task state       " << (taskRunning ? "RUNNING" : "STOPPED") << '\n'
	                 << "Direction        " << (!aogConnected ? "--" : (lastSpeedValue < 0 ? "REV" : "FWD")) << '\n'
	                 << "Distance         " << distanceText.str() << '\n'
	                 << "AOG packet age   " << packetAge;
	send_vt_string_if_changed(VTControlFunctionsStr, mainSystemStatus.str());
	send_vt_string_if_changed(ConfigHydliftLabel, "Hydlift: not impl.");
	send_vt_string_if_changed(ConfigNmeaReadLabel, "NMEA Read: N/A"); // pool length 14
	send_vt_string_if_changed(
	  ConfigNmeaSendLabel, // pool length 14
	  nmea2000MessageInterface ? (std::string("NMEA Send: ") + (settings->is_nmea_send_enabled() ? "ON" : "OFF")) : "NMEA Send: N/A");
	send_vt_string_if_changed(
	  ConfigTecuLabel, // pool length 23. Off: the tractor's TECU leads and ours only fills its gaps
	  settings->is_tecu_enabled() ? "TECU: AOG (restart req)" : "TECU: tractor (restart)");

	std::ostringstream networkRows;
	std::uint8_t displayedCFs = 0;
	for (const auto &cf : controlFunctions)
	{
		if (displayedCFs >= 7)
		{
			break;
		}
		if (!cf || !cf->get_address_valid())
		{
			continue;
		}

		std::uint8_t sectionCount = 0;
		auto client = clients.find(cf);
		if (client != clients.end())
		{
			sectionCount = client->second.get_number_of_sections();
		}

		const auto name = cf->get_NAME();
		if (displayedCFs != 0)
		{
			networkRows << '\n';
		}
		networkRows << std::dec << std::nouppercase << std::setfill(' ') << std::left
		            << std::setw(6) << format_hex_address(cf->get_address())
		            << std::setw(10) << static_cast<int>(name.get_function_code())
		            << std::setw(6) << name.get_manufacturer_code()
		            << std::setw(9) << name.get_identity_number()
		            << static_cast<int>(sectionCount);
		displayedCFs++;
	}
	if (displayedCFs == 0)
	{
		networkRows << "No control functions online";
	}
	send_vt_string_if_changed(NetworkConnectedValue, std::to_string(cfCount));
	send_vt_string_if_changed(NetworkRows, networkRows.str());

	// Implement page: show the first active task-controller client and its section state.
	send_vt_string_if_changed(ImplementActiveDDOP, implementDisplayName);
	send_vt_string_if_changed(ImplementSectionControl, sectionControl);
	send_vt_string_if_changed(ImplementWorkingWidth, workingWidth);
	send_vt_string_if_changed(ImplementBoomOffset, boomOffset);
	send_vt_string_if_changed(ImplementSectionCount, std::to_string(implementSections));

	// Diagnostics page: compact state block plus one actionable alarm line.
	const std::string tcAddress = (tcCF && tcCF->get_address_valid()) ? format_hex_address(tcCF->get_address()) : "not claimed";
	send_vt_string_if_changed(DiagnosticsValues, aogConnected ? "ONLINE" : "OFFLINE");
	send_vt_string_if_changed(DiagnosticsLastPacket, packetAge);
	send_vt_string_if_changed(DiagnosticsTcAddress, tcAddress);
	send_vt_string_if_changed(DiagnosticsTaskState, taskRunning ? "RUNNING" : "STOPPED");
	send_vt_string_if_changed(DiagnosticsActiveDDOP, activeDDOP);
	send_vt_string_if_changed(DiagnosticsTcClients, std::to_string(clients.size()));

	std::string alarm = "No active alarms";
	if (!havePreferredAddress)
	{
		alarm = (tcCF && tcCF->get_address_valid()) ? "TC address conflict" : "TC address not claimed";
	}
	else if (!aogConnected)
	{
		alarm = "AOG heartbeat missing";
	}
	else if (clients.empty())
	{
		alarm = "Waiting for implement";
	}
	send_vt_string_if_changed(DiagnosticsAlarmValue, alarm);
}

void Application::stop()
{
	if (vtClient && vtClientStarted)
	{
		vtClient->terminate();
	}
	if (tcServer)
	{
		tcServer->terminate();
	}
	// start() also starts the update thread when the driver fails to open, so check is_running()
	// rather than whether start() succeeded.
	if (isobus::CANHardwareInterface::is_running())
	{
		isobus::CANHardwareInterface::stop();
	}
}
