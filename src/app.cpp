/**
 * @author Daan Steenbergen
 * @brief The main application class
 * @version 0.1
 * @date 2025-1-20
 *
 * @copyright 2025 Daan Steenbergen
 */
#include "app.hpp"

#include "isobus/hardware_integration/available_can_drivers.hpp"
#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/isobus/can_internal_control_function.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_parameter_group_number_request_protocol.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool_helpers.hpp"
#include "isobus/isobus/isobus_preferred_addresses.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/isobus/isobus_task_controller_server.hpp"
#include "isobus/utility/system_timing.hpp"

#include "task_controller.hpp"
#include "tc_number_choice.hpp"
#include "tc_number_conflict.hpp"
#include "tractor_facilities.hpp"

#include "logging_utils.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <sstream>
#include <thread>
#include <utility>

using boost::asio::ip::udp;

static std::string format_hex_address(std::uint8_t address)
{
	std::ostringstream value;
	value << "0x" << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << static_cast<int>(address);
	return value.str();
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

	auto allCFs = isobus::CANNetworkManager::CANNetwork.get_control_functions(false);

	std::uint32_t cfCount = 0;

	for (const auto &cf : allCFs)
	{
		if (!cf)
			continue;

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

// Another TC on the bus with our TC number, nullptr when there is none
static std::shared_ptr<isobus::ControlFunction> find_tc_number_conflict(const std::shared_ptr<isobus::InternalControlFunction> &ourTC)
{
	if (!ourTC || !ourTC->get_address_valid())
	{
		return nullptr;
	}
	for (const auto &cf : isobus::CANNetworkManager::CANNetwork.get_control_functions(false))
	{
		if (cf && (cf != ourTC) && cf->get_address_valid() && is_tc_number_conflict(ourTC->get_NAME(), cf->get_NAME()))
		{
			return cf;
		}
	}
	return nullptr;
}

// TC numbers claimed on the bus during discovery. Static because the stack can still run a frame listener once
// after it has been removed.
static std::atomic<TcNumbersTaken> tcNumbersSeen{ 0 };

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

	tcNumbersSeen |= taken_tc_number(isobus::NAME(rawName));
}

static std::unique_ptr<isobus::DiagnosticProtocol> make_diagnostic_protocol(const std::shared_ptr<isobus::InternalControlFunction> &controlFunction, const std::string &model)
{
	using Field = isobus::DiagnosticProtocol::ECUIdentificationFields;
	auto diagnostics = std::make_unique<isobus::DiagnosticProtocol>(controlFunction);
	diagnostics->set_ecu_id_field(Field::PartNumber, "AOG-TC");
	diagnostics->set_ecu_id_field(Field::ManufacturerName, "AgOpenGPS");
	diagnostics->set_ecu_id_field(Field::Type, model);
	diagnostics->set_product_identification_code("AOG-TC");
	diagnostics->set_product_identification_brand("AgOpenGPS");
	diagnostics->set_product_identification_model(model);
	diagnostics->set_software_id_field(0, "AOG-TC " PROJECT_VERSION " (" + std::string(git_Describe()) + ")");
	diagnostics->initialize();
	return diagnostics;
}

Application::Application(std::shared_ptr<isobus::CANHardwarePlugin> canDriver) :
  canDriver(canDriver)
{
}

bool Application::initialize(const std::function<bool(std::uint32_t)> &waitWhileRunning)
{
	bool initialized = false;
	settings->load();

	if (setup_can_hardware(waitWhileRunning) && setup_control_functions())
	{
		setup_task_controller_server();
		setup_tecu_interfaces();
		busIdentityLogger = std::make_unique<BusIdentityLogger>(tcCF, [](const std::string &line) { log("Bus ID") << line << std::endl; });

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

bool Application::setup_can_hardware(const std::function<bool(std::uint32_t)> &waitWhileRunning)
{
	if (nullptr == canDriver)
	{
		log() << "Unable to find a CAN driver. Please make sure the selected driver is installed." << std::endl;
		return false;
	}
	isobus::CANHardwareInterface::set_number_of_can_channels(1);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, canDriver);

	// Before the start, so the claim of a VT that is on the bus already isn't missed
	isobus::CANNetworkManager::CANNetwork.add_global_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::AddressClaim), on_address_claim, nullptr);
	bool started = isobus::CANHardwareInterface::start();
#if defined(ISOBUS_PROEMIONCANLINK_AVAILABLE)
	// The driver only reconnects by itself after a first connection, and a CANlink can still be starting when we do
	static constexpr std::uint32_t CANLINK_START_WAIT_MS = 60000;
	const auto startWaitBegin = isobus::SystemTiming::get_timestamp_ms();
	while ((!started) && (nullptr != std::dynamic_pointer_cast<isobus::ProemionCANLinkInterface>(canDriver)) &&
	       (isobus::SystemTiming::get_time_elapsed_ms(startWaitBegin) < CANLINK_START_WAIT_MS))
	{
		log("Init") << "The CANlink can't be reached yet, trying again..." << std::endl;
		if (!waitWhileRunning(1000))
		{
			break;
		}
		started = isobus::CANHardwareInterface::start();
	}
#endif

	if ((!started) || (!canDriver->get_is_valid()))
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

	return waitWhileRunning(0);
}

bool Application::setup_control_functions()
{
	enumerate_bus_control_functions("Before creating internal control functions");

	isobus::NAME ourNAME(0);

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
	tcNumberAtStart = tcNumber;
	if (settings->is_tc_number_automatic())
	{
		const TcNumbersTaken taken = tcNumbersSeen;
		for (std::uint8_t number = 1; number <= Settings::MAX_TC_NUMBER; number++)
		{
			if (0 != (taken & (TcNumbersTaken{ 1 } << (number - 1))))
			{
				log("TC Discovery") << "Another task controller has TC number " << static_cast<int>(number) << std::endl;
			}
		}
		const auto chosen = choose_tc_number(taken, settings->get_last_automatic_tc_number());
		if (!chosen)
		{
			log("TC Config") << "No free TC number available" << std::endl;
			return false;
		}
		tcNumber = *chosen;
		if (tcNumber != settings->get_last_automatic_tc_number())
		{
			remember_automatic_tc_number(tcNumber);
		}
		log("TC Config") << "Automatically selected TC number " << static_cast<int>(tcNumber) << std::endl;
	}
	tcNAME.set_function_instance(static_cast<std::uint8_t>(tcNumber - 1));

	tecuNameTemplate = ourNAME;
	tecuNameTemplate.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::TractorECU));
	tecuNameTemplate.set_ecu_instance(0);

	log("Init") << "Creating Task Controller control function (TC number " << static_cast<int>(tcNumber) << ")..." << std::endl;
	tcCF = isobus::CANNetworkManager::CANNetwork.create_internal_control_function(tcNAME, 0, settings->get_tc_address(tcNumber).value_or(preferred_tc_address(tcNumber)));
	// Created before the address is claimed so that no request is refused; the answers go out from update()
	tcDiagnostics = make_diagnostic_protocol(tcCF, "Task Controller");

	// Wait for TC address claim with bounded wait loop (no async to avoid blocking on destruction)
	// J1939-81: wait 250 ms after claiming an address in 128-247 before sending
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

	auto tcAddressClaimedTime = isobus::SystemTiming::get_timestamp_ms();
	log("Init") << "TC claimed address " << static_cast<int>(tcCF->get_address()) << std::endl;
	remember_tc_address();
	add_event({ "", "Task controller started", "Version " + std::string(git_Describe()) + " · address " + std::to_string(tcCF->get_address()), UiColour::Grey });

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
	// A set tecuNumber decides the role instead: 1 is the primary, anything higher a secondary.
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
		std::vector<std::uint8_t> otherInstances;
		for (const auto &other : others)
		{
			otherInstances.push_back(other.functionInstance);
		}
		tecuNumberAtStart = settings->get_tecu_number();
		tecuEnabledAtStart = settings->is_tecu_enabled();
		const TecuClaim claim = choose_tecu_claim(tecuNumberAtStart, tecuEnabledAtStart, otherInstances);
		if (claim.numberTaken)
		{
			log("Warning") << "Another Tractor ECU has number " << static_cast<int>(tecuNumberAtStart) << " already: picked number "
			               << static_cast<int>(claim.functionInstance + 1) << " instead" << std::endl;
		}
		if (!claim.primary)
		{
			log("Init") << "The TECU only fills in what the tractor's Tractor ECU does not provide" << std::endl;
		}
		start_tecu_claim(claim.primary ? TecuRole::Primary : TecuRole::Secondary, claim.functionInstance);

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
			tecuClaimFailed = true;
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

	const bool announceTcGeo = settings->is_announce_tc_geo();
	tcServer = std::make_shared<MyTCServer>(tcCF, tcVersionEnum, announceTcGeo);
	const isobus::NAMEFilter filterVirtualTerminal(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	// Before the partner exists: a VT that is on the bus already comes online right away
	isobus::CANNetworkManager::CANNetwork.add_control_function_status_change_callback(on_control_function_state);
	partnerVT = isobus::CANNetworkManager::CANNetwork.create_partnered_control_function(0, { filterVirtualTerminal });
	// It takes no Language Command itself: the stack doesn't check the bytes, on_language_command does
	tcLanguageInterface.emplace(tcCF, true, false);
	// At start the VT's setup comes first, so nothing is broadcast: a VT that takes any Language Command
	// (AgIsoVirtualTerminal) would switch to ours. Without a language code the stack leaves requests unanswered until
	// the VT was heard or the quiet period is over (update_vt_language).
	tcLanguageInterface->set_send_on_address_claim(false);
	tcLanguageInterface->initialize();
	isobus::CANHardwareInterface::get_periodic_update_event_dispatcher().add_listener([this]() { apply_language(); });
	tcServer->initialize_without_language_interface();
	const auto directory = std::filesystem::path(Settings::get_filename_path("tasks.json")).parent_path();
	tcServer->load_tasks(directory);
	officeImport.load(directory);
	tcServer->set_office_folder(officeImport.get_current_folder());
	tcServer->set_section_control_on_connect(settings->is_section_control_on_connect());
	tcServer->start_stale_client_detection();
	// An implement still connected to a previous run of the TC (a restart takes only a few seconds) would keep
	// talking to us without reconnecting, and get NACKed, unless it sees our TC Status stop for longer than 6 s.
	start_tc_quiet_period("startup");
	tcServer->set_task_totals_active(true); // stays on for an AOG that never sends PGN 0xF3
	// the VT's language and units (Language Command, broadcast), see update_vt_language()
	isobus::CANNetworkManager::CANNetwork.add_global_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::LanguageCommand), on_language_command, this);
	isobus::CANNetworkManager::CANNetwork.add_any_control_function_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::WheelBasedSpeedAndDistance), on_tractor_speed, this);
	isobus::CANNetworkManager::CANNetwork.add_any_control_function_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::GroundBasedSpeedAndDistance), on_tractor_speed, this);
	auto &tcFunctionalities = tcDiagnostics->ControlFunctionFunctionalitiesMessageInterface;
	tcFunctionalities.set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerBasicServer,
	  1,
	  true);
	tcFunctionalities.set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerGeoServer,
	  1,
	  announceTcGeo); // setting announceTcGeo: TC-GEO without polygon maps (the TC sends rate setpoints)
	tcFunctionalities.set_task_controller_geo_server_option_state(
	  isobus::ControlFunctionFunctionalities::TaskControllerGeoServerOptions::PolygonBasedPrescriptionMapsAreSupported,
	  false);
	tcFunctionalities.set_functionality_is_supported(
	  isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerSectionControlServer,
	  1,
	  true);
	tcFunctionalities.set_task_controller_section_control_server_option_state(1, 64);

	// Announce the Task Controller TRACK Server (functionality 27; the stack still calls it Tramline),
	// telling implements this TC negotiates a track control level.
	tcFunctionalities.set_functionality_is_supported(isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerTramlineServer, 1, true);

	log("Init") << "TC announced TC-BAS" << (announceTcGeo ? ", TC-GEO (no polygon maps)" : "") << ", TC-SC (1 boom / 64 sections) and TC-TRACK via PGN 64654" << std::endl;
}

void Application::setup_tecu_interfaces()
{
	// Initialize speed and distance messages. A primary that did not get 0xF0 waits for update_tecu()
	// to step it down instead of sending from another address.
	if (tecuCF && tecuCF->get_address_valid() &&
	    ((TecuRole::Primary != tecuRole) || (isobus::preferred_addresses::IndustryGroup2::TractorECU == tecuCF->get_address())))
	{
		log("Init") << "Creating TECU Control Function Functionalities..." << std::endl;
		auto &tecuFunctionalities = tecuDiagnostics->ControlFunctionFunctionalitiesMessageInterface;
		// Announce as Basic Tractor ECU Server Class 1
		tecuFunctionalities.set_functionality_is_supported(
		  isobus::ControlFunctionFunctionalities::Functionalities::BasicTractorECUServer,
		  2, // Generation 2 (Version 2)
		  true);
		tecuFunctionalities.set_basic_tractor_ECU_server_option_state(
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
		lastOtherPositionMs = isobus::SystemTiming::get_timestamp_ms();
		nmea2000MessageInterface->get_position_rapid_update_event_publisher().add_listener([this](const std::shared_ptr<isobus::NMEA2000Messages::PositionRapidUpdate> &, bool) {
			lastOtherPositionMs = isobus::SystemTiming::get_timestamp_ms();
		});
		nmea2000MessageInterface->get_gnss_position_data_event_publisher().add_listener([this](const std::shared_ptr<isobus::NMEA2000Messages::GNSSPositionData> &, bool) {
			lastOtherPositionMs = isobus::SystemTiming::get_timestamp_ms();
		});
		log("Init") << "NMEA2000 Message Interface created and initialized." << std::endl;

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
		tecuClaimFailed = false;
		tecuInterfacesReadyMs = isobus::SystemTiming::get_timestamp_ms();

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
	// Created before the address is claimed so that no request is refused; the answers go out from update()
	tecuDiagnostics = make_diagnostic_protocol(tecuCF, "Tractor ECU");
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
	sendingPosition = false; // A rebuilt interface starts without it
	// Like tractorFacilities: the stack thread may still be in one of its callbacks
	if (tecuDiagnostics)
	{
		tecuDiagnostics->terminate();
		retiredTecuDiagnostics = std::move(tecuDiagnostics);
	}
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
			tecuClaimFailed = true;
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

void Application::check_tc_number_conflict()
{
	static const std::string EVENT_KEY = "tcnumber";
	const auto other = find_tc_number_conflict(tcCF);
	const std::uint64_t otherName = other ? other->get_NAME().get_full_name() : 0;
	if (otherName == tcNumberConflict)
	{
		return; // Told once: a tractor's own TC can stay on the bus all day
	}

	if (0 != tcNumberConflict)
	{
		events.resolve(EVENT_KEY);
	}
	if (other)
	{
		const isobus::NAME name = other->get_NAME();
		const std::string number = std::to_string(get_tc_number(name));
		const std::string where = "maker " + std::to_string(name.get_manufacturer_code()) + " at address " + std::to_string(other->get_address());
		log("Warning") << "TC number " << number << " (function instance " << static_cast<int>(name.get_function_instance()) << ") is also used by " << where
		               << ", identity " << name.get_identity_number() << ". Our address is " << static_cast<int>(tcCF->get_address())
		               << ". Implements may connect to the other task controller." << std::endl;
		send_hardware_message("TC number " + number + " is also used by " + where, 20, HW_MSG_ALERT);
		add_event({ "", "TC number " + number + " used twice", "Also " + where, UiColour::Red, EVENT_KEY, true });
	}
	else
	{
		log("TC") << "No other task controller has our TC number any more" << std::endl;
		send_hardware_message("TC number conflict resolved", 5, HW_MSG_INFO);
	}
	tcNumberConflict = otherName;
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
	aogSectionControlOn = true;
	if (developerMode.is_on())
	{
		log("TC") << "AOG " << how << ": ignored in developer mode" << std::endl;
		return;
	}

	// Saves pressing AOG's SC button after every field change; same effect as PGN 241 "enabled"
	log("TC") << "AOG " << how << ": switching section control on, as if AOG's SC button was pressed" << std::endl;
	tcServer->update_section_control_enabled(true);
}

void Application::on_control_function_state(std::shared_ptr<isobus::ControlFunction> controlFunction, isobus::ControlFunctionState state)
{
	// partnerVT is the only partner
	if ((nullptr != controlFunction) && (isobus::ControlFunctionState::Online == state) &&
	    (isobus::ControlFunction::Type::Partnered == controlFunction->get_type()))
	{
		// What waits is from the VT before this one
		std::scoped_lock lock(languageMutex);
		receivedVtLanguage = 0;
		vtCameOnline = true;
		reportLanguage = false;
	}
}

void Application::on_address_claim(const isobus::CANMessage &message, void *)
{
	if (message.get_data_length() >= 8)
	{
		claimedNames[message.get_identifier().get_source_address()] = message.get_uint64_at(0);
	}
}

void Application::on_language_command(const isobus::CANMessage &message, void *parent)
{
	const auto *app = static_cast<Application *>(parent);
	if ((nullptr == app) || (message.get_data_length() < 8))
	{
		return;
	}
	// The stack updates its control functions before it hands out the messages queued ahead of the claim, so the source of
	// the former VT's last message is our partner with the new NAME. The claims handed out so far tell who really sent it
	const std::uint64_t data = message.get_uint64_at(0);
	const std::uint64_t vtName = app->partnerVT->get_NAME().get_full_name(); // 0 until a VT was found
	if ((0 != vtName) && (claimedNames[message.get_identifier().get_source_address()] == vtName) &&
	    LanguageSetup::from_message(data, {}))
	{
		std::scoped_lock lock(languageMutex);
		receivedVtLanguage = data;
	}
}

// a Tractor ECU's wheel-based or ground-based speed (PGN 65096, 65097): bytes 0-1 in mm/s
void Application::on_tractor_speed(const isobus::CANMessage &message, void *parent)
{
	auto *app = static_cast<Application *>(parent);
	const auto source = message.get_source_control_function();
	// Our own TECU sends the test speed in developer mode, which must not end it. A sender without an address claim is not ours
	if ((nullptr != app) && (8 == message.get_data_length()) &&
	    ((nullptr == source) || (source->get_type() != isobus::ControlFunction::Type::Internal)))
	{
		app->developerMode.set_tractor_speed(message.get_uint16_at(0));
	}
}

// A VT started before AOG-TC sent its Language Command already, so ask until it answers: every second at first, then
// every 10 s. Also while the TC is quiet, so its setup is known before an implement connects and asks us for it
void Application::update_vt_language()
{
	std::uint64_t message = 0;
	bool cameOnline = false;
	{
		std::scoped_lock lock(languageMutex);
		message = std::exchange(receivedVtLanguage, 0);
		cameOnline = std::exchange(vtCameOnline, false);
	}

	// Another VT took over, or ours came back, and it may have another setup
	if (cameOnline)
	{
		vtLanguageKnown = false;
		vtLanguageRequests = 0;
	}

	if (0 != message)
	{
		take_vt_language(message);
	}
	else if (tcLanguageInterface->get_language_code().empty() && !tcQuiet.is_quiet())
	{
		hand_over_language(stored_language(), false);
	}

	// An implement that doesn't ask for our setup gets it too. Before the VT was heard ours may differ from the VT's, and
	// a VT that takes any Language Command would switch to it; take_vt_language() reports it then
	if (tcServer->take_client_connected() && vtLanguageKnown)
	{
		hand_over_language(stored_language(), true);
	}

	if (partnerVT->get_address_valid() && !vtLanguageKnown && tcCF && tcCF->get_address_valid() &&
	    ((0 == vtLanguageRequests) || isobus::SystemTiming::time_expired_ms(lastVtLanguageRequestMs, (vtLanguageRequests < 10) ? 1000 : 10000)))
	{
		vtLanguageRequests = static_cast<std::uint8_t>(std::min(vtLanguageRequests + 1, 10));
		lastVtLanguageRequestMs = isobus::SystemTiming::get_timestamp_ms();
		isobus::ParameterGroupNumberRequestProtocol::request_parameter_group_number(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::LanguageCommand), tcCF, partnerVT);
	}
}

void Application::take_vt_language(std::uint64_t message)
{
	const LanguageSetup stored = stored_language();
	const LanguageSetup setup = LanguageSetup::from_message(message, stored).value_or(stored);
	// Also when nothing changed: at start the stack has no setup yet, and an implement may have connected before the VT was heard
	hand_over_language(setup, !vtLanguageKnown || (setup != stored));

	vtLanguageKnown = true;
	vtUnits = static_cast<std::uint8_t>(message >> 32);
	if (vtUnits != vtUnitsLogged)
	{
		vtUnitsLogged = vtUnits;
		static const char *const Volume[] = { "L", "imp gal", "US gal", "-" };
		static const char *const Mass[] = { "kg", "lb (imp)", "lb (US)", "-" };
		log("Rate") << "VT units: area " << (((vtUnits >> 4) & 3) == 0 ? "ha" : (((vtUnits >> 4) & 3) == 1 ? "ac" : "-"))
		            << ", volume " << Volume[(vtUnits >> 2) & 3] << ", mass " << Mass[vtUnits & 3] << " (0x" << std::hex
		            << static_cast<int>(vtUnits) << std::dec << "), to RateController in 0xF5" << std::endl;
	}

	if (setup != stored)
	{
		std::ostringstream formats;
		formats << std::hex << std::uppercase << std::setfill('0');
		for (const auto value : setup.formats)
		{
			formats << ' ' << std::setw(2) << static_cast<int>(value);
		}
		log("VT") << "The VT's language is " << setup.language << ", country " << (setup.country.empty() ? "-" : setup.country)
		          << ", formats" << formats.str() << std::endl;
		settings->set_language_code(setup.language, false);
		settings->set_country_code(setup.country, false);
		if (!settings->set_language_formats(setup.formats))
		{
			log("Warning") << "Could not save the VT's language to settings.json" << std::endl;
		}
	}
}

void Application::hand_over_language(const LanguageSetup &setup, bool report)
{
	std::scoped_lock lock(languageMutex);
	languageToApply = setup;
	reportLanguage = reportLanguage || (report && !vtCameOnline); // a VT that came online meanwhile may have another setup
}

void Application::apply_language()
{
	std::optional<LanguageSetup> setup;
	bool report = false;
	{
		std::scoped_lock lock(languageMutex);
		setup = std::exchange(languageToApply, std::nullopt);
		report = std::exchange(reportLanguage, false);
	}
	if (!setup)
	{
		return;
	}

	setup->apply_to(*tcLanguageInterface);
	if (report)
	{
		tcLanguageInterface->send_language_command();
	}
}

LanguageSetup Application::stored_language() const
{
	return { settings->get_language_code(), settings->get_country_code(), settings->get_language_formats() };
}

void Application::setup_udp_connections()
{
	auto packetHandler = [this](std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data) {
		// PGN 0xD6 (214) — GPS/IMU data from AOG (src=0x7C, frame [0x80,0x81,0x7C,0xD6,...]).
		// The fix quality, and the position for when no corrected one (PGN 0x64) arrives.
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
			if (const auto position = parse_receiver_position(data))
			{
				on_position_received(receiverPosition, *position);
			}

			if (quality != lastLoggedQuality)
			{
				log("GNSS") << "fix quality byte=" << static_cast<int>(quality)
				            << " -> DDI514=" << static_cast<int>(gnssFixQuality) << std::endl;
				lastLoggedQuality = quality;
			}
			return;
		}

		constexpr std::uint16_t DDI_RX_STATE = 158; // RateController's prescription request
		if (src == RATE_CONTROLLER_SOURCE)
		{
			// RateController (clsTaskControllerRate) sends from its own source, so its 0xF4 can't be taken for AOG's
			// Guidance Track Context (also 0xF4, from 0x7F, forwarded to 8888 by AgIO). Not AOG traffic, so
			// lastAogPacketMs is left alone.
			if (pgn == 0xF4 && data.size() >= 3) // 244 - Rate channel info: [channel][DDI lo, hi][name]
			{
				const std::uint16_t ddi = static_cast<std::uint16_t>(data[1] | (data[2] << 8));
				const std::string name(data.begin() + 3, data.end());
				const udp::endpoint sender = udpConnections->get_last_sender();
				if (rateControllerEndpoint && *rateControllerEndpoint != sender)
				{
					tcServer->on_rate_controller_restarted(); // a quick restart: no silence to see it by
				}
				tcServer->update_rate_channel_info(data[0], ddi, name);

				lastRateControllerMs = isobus::SystemTiming::get_timestamp_ms();
				if (!rateControllerEndpoint || *rateControllerEndpoint != sender)
				{
					log("Rate") << "RateController at " << sender.address().to_string() << ":" << sender.port() << ", actuals (PGN 0xF5) go there" << std::endl;
					rateControllerEndpoint = sender;
				}
			}
			else if (pgn == 0xF2 && data.size() >= 6) // 242 - Rate setpoint or prescription request
			{
				const std::uint16_t ddi = static_cast<std::uint16_t>(data[0] | (data[1] << 8));
				const std::uint32_t rawValue =
				  static_cast<std::uint32_t>(data[2]) |
				  (static_cast<std::uint32_t>(data[3]) << 8) |
				  (static_cast<std::uint32_t>(data[4]) << 16) |
				  (static_cast<std::uint32_t>(data[5]) << 24);
				const std::int32_t value = static_cast<std::int32_t>(rawValue);
				// [6] = rate channel 1-5 (RateController's product + 1); without it, channel 1
				const std::uint8_t channel = (data.size() >= 7) ? data[6] : 1;
				if (MyTCServer::is_rate_setpoint_ddi(ddi))
				{
					tcServer->update_rate_setpoint(channel, ddi, value);
				}
				else if (ddi == DDI_RX_STATE)
				{
					// [DDI 158][0 = VR off, 1 = ask again, 2 = OffMap (RC value, not ISO 158)][channel]
					tcServer->update_rate_rx_request(channel, value);
				}
			}
			else if (pgn == 0xF7 && data.size() >= 14) // 247 - Set an element's rate source: [NAME u64][element][DDI][mode][source]; a 15th byte (old share) is ignored
			{
				on_rate_assignment(data);
			}
			return;
		}

		if (src != 0x7F)
		{
			return;
		}

		if (pgn == 0x64) // 100 - Corrected position, at the GPS rate
		{
			// A packet that is not a position is skipped: the last one runs out by itself
			if (const auto position = parse_aog_position(data))
			{
				on_position_received(correctedPosition, *position);
			}
		}
		else if (pgn == 0xE5 && data.size() >= 8) // 229 - 64 sections PGN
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
			// Received in developer mode too, so a field opened then is still seen
			const bool resumed = sectionDemand.receive(sectionStates, lastAogPacketMs);
			if (!developerMode.is_on())
			{
				tcServer->update_section_states(sectionStates);
			}
			if (resumed && !aogSendsFieldName)
			{
				add_event({ "", "Field opened", "AgOpenGPS sent no name", UiColour::Grey });
				on_aog_field_opened("started sending section states (PGN 229)");
			}
		}
		else if (pgn == 0xF1 && !data.empty()) // 241 - Section Control
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			std::uint8_t sectionControlState = data[0];
			log() << "Received request from AOG to change section control state to " << (sectionControlState == 1 ? "enabled" : "disabled") << std::endl;
			aogSectionControlOn = (sectionControlState == 1);
			if (!developerMode.is_on())
			{
				tcServer->update_section_control_enabled(aogSectionControlOn);
			}
		}
		else if (pgn == 0xF3) // 243 - Field name, empty when the field is closed
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			aogSendsFieldName = true;

			// The whole payload IS the UTF-8 field name — no length prefix, no offset.
			// Confirmed against a live packet: a documented "length byte at offset 4,
			// name at offset 5+" layout does not match what AOG actually sends — the
			// payload was exactly N raw UTF-8 name bytes, nothing else. An empty
			// payload means the field is closed.
			tcServer->set_open_field(std::string(data.begin(), data.end()));
			if (data.empty())
			{
				if (!openFieldName.empty())
				{
					log("Field") << "AOG closed field '" << openFieldName << "'" << std::endl;
					add_event({ "", "Field closed", openFieldName, UiColour::Grey });
				}
				openFieldName.clear();
				// Invalidate any in-flight track context immediately — broadcasting
				// DDI 508 without a field to scope it to would defeat the point of the
				// field index folded into it below.
				currentTrackContext.valid = false;
			}
			else
			{
				// AOG caps the name at 248 bytes, and a UDP packet's length byte allows at most 255
				std::string fieldName(reinterpret_cast<const char *>(data.data()), data.size());
				if (fieldName != openFieldName)
				{
					openFieldName = fieldName;
					currentFieldIndex = fieldRegistry.get_or_assign_index(fieldName);
					log("Field") << "AOG opened field '" << openFieldName << "' (index " << currentFieldIndex << ")" << std::endl;
					add_event({ "", "Field opened", fieldName, UiColour::Grey });
					on_aog_field_opened("opened field '" + fieldName + "'");
				}
			}
		}
		else if (pgn == 0xF4) // 244 - Guidance Track Context
		{
			lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();

			// An accepted packet replaces the context, including valid=false (guidance off / no active
			// track) so the TC stops broadcasting it. A rejected one (short, duplicate, out of order)
			// keeps the current context until AOG's next packet, at most a second later.
			// The field index is folded in when sending (scoped_track_context()), so it follows field changes.
			if (const auto parsed = trackProvider.parse(data))
			{
				currentTrackContext = *parsed;
			}
		}
		else if (pgn == 0xF2 && data.size() >= 6) // Process Data
		{
			auto identifier = static_cast<isobus::DataDescriptionIndex>(data[0] | (data[1] << 8));

			const std::uint32_t rawValue =
			  static_cast<std::uint32_t>(data[2]) |
			  (static_cast<std::uint32_t>(data[3]) << 8) |
			  (static_cast<std::uint32_t>(data[4]) << 16) |
			  (static_cast<std::uint32_t>(data[5]) << 24);
			const std::int32_t value = static_cast<std::int32_t>(rawValue);
			const auto ddi = static_cast<std::uint16_t>(identifier);
			const bool rateControllerDdi = MyTCServer::is_rate_setpoint_ddi(ddi) || (ddi == DDI_RX_STATE);
			if (!rateControllerDdi)
			{
				lastAogPacketMs = isobus::SystemTiming::get_timestamp_ms();
			}

			if (rateControllerDdi)
			{
				// rate setpoints and 158 are RateController's, taken only from its own source (above)
			}
			else if (identifier == isobus::DataDescriptionIndex::ActualSpeed)
			{
				aogSpeedMmPerS = value;
				if (developerMode.should_leave(value))
				{
					leave_developer_mode("AgOpenGPS reports " + format_speed(value));
				}
				if (!developerMode.is_on())
				{
					set_tecu_speed(value);
				}
			}
			else if (identifier == isobus::DataDescriptionIndex::GuidanceLineDeviation)
			{
				lastXteValue = value;
				lineDeviationMm = aog_line_deviation_to_mm(value);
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

bool Application::ReceivedPosition::is_current() const
{
	return position && !isobus::SystemTiming::time_expired_ms(receivedMs, AOG_POSITION_TIMEOUT_MS);
}

void Application::on_position_received(ReceivedPosition &source, const AogPosition &position)
{
	const bool hadPosition = nullptr != current_position_source();
	source.position = position;
	source.receivedMs = isobus::SystemTiming::get_timestamp_ms();

	const ReceivedPosition *inUse = current_position_source();
	if (inUse == &source)
	{
		positionSequenceIdentifier = static_cast<std::uint8_t>((positionSequenceIdentifier + 1) % 253);
	}
	if (!hadPosition || inUse != loggedPositionSource)
	{
		loggedPositionSource = inUse;
		log("GNSS") << "Using the " << (inUse == &correctedPosition ? "corrected position (PGN 0x64)" : "receiver's position (PGN 0xD6), not corrected for roll")
		            << (inUse->position->headingDegrees ? "" : ", without heading") << std::endl;
	}
}

const Application::ReceivedPosition *Application::current_position_source() const
{
	if (correctedPosition.is_current())
	{
		return &correctedPosition;
	}
	return receiverPosition.is_current() ? &receiverPosition : nullptr;
}

std::optional<AogPosition> Application::current_aog_position() const
{
	const ReceivedPosition *source = current_position_source();
	return source ? source->position : std::nullopt;
}

void Application::set_tecu_speed(std::int32_t value)
{
	lastSpeedValue = value;
	if (tcServer)
	{
		tcServer->set_ground_speed_mm_s(value); // for the area of implements without DDI 116 (width x speed x time)
	}
	const std::uint16_t speed = std::abs(value);
	const auto direction = value < 0 ? isobus::MachineDirection::Reverse : isobus::MachineDirection::Forward;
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
	}
}

std::uint8_t Application::current_gnss_quality() const
{
	if (0 == lastGnssQualityMs)
	{
		return 1;
	}
	return isobus::SystemTiming::time_expired_ms(lastGnssQualityMs, GNSS_QUALITY_TIMEOUT_MS) ? 0 : gnssFixQuality;
}

void Application::update_nmea2000_position()
{
	using CourseReference = isobus::NMEA2000Messages::CourseOverGroundSpeedOverGroundRapidUpdate::CourseOverGroundReference;
	constexpr std::uint16_t COURSE_NOT_AVAILABLE = 0xFFFF;

	const auto position = current_aog_position();
	const bool hasCourse = position && position->headingDegrees;
	auto &cogSog = nmea2000MessageInterface->get_cog_sog_transmit_message();
	cogSog.set_course_over_ground(hasCourse ? course_over_ground(*position->headingDegrees, lastSpeedValue < 0 && !position->headingIsCourse) : COURSE_NOT_AVAILABLE);
	cogSog.set_course_over_ground_reference(hasCourse ? CourseReference::True : CourseReference::NotApplicableOrNull);

	// A position that still arrives after 0xD6 stopped has a fix of unknown quality, such as AOG's simulator after a real receiver
	const bool qualityKnown = 0 != lastGnssQualityMs && !isobus::SystemTiming::time_expired_ms(lastGnssQualityMs, GNSS_QUALITY_TIMEOUT_MS);
	const std::uint8_t quality = qualityKnown ? gnssFixQuality : 1;
	const bool otherSender = !isobus::SystemTiming::time_expired_ms(lastOtherPositionMs, OTHER_POSITION_TIMEOUT_MS);
	const bool send = settings->is_nmea_send_enabled() && position && (0 != quality) && !otherSender;
	if (send)
	{
		fill_position(nmea2000MessageInterface->get_position_rapid_update_transmit_message(), *position);
		auto &gnssPosition = nmea2000MessageInterface->get_gnss_position_data_transmit_message();
		fill_position(gnssPosition, *position, quality, std::chrono::system_clock::now());
		gnssPosition.set_sequence_id(positionSequenceIdentifier);
	}
	if (send != sendingPosition)
	{
		sendingPosition = send;
		nmea2000MessageInterface->set_enable_sending_position_rapid_update_cyclically(send);
		nmea2000MessageInterface->set_enable_sending_gnss_position_data_cyclically(send);
		tractorFacilities->set_position_active(send);
		// Class 1N while we send it (ISO 11783-9 4.4.2.5), the same as the facilities
		tecuDiagnostics->ControlFunctionFunctionalitiesMessageInterface.set_basic_tractor_ECU_server_option_state(
		  isobus::ControlFunctionFunctionalities::BasicTractorECUOptions::NavigationOption,
		  send);
		tractorFacilitiesSentOnPowerUp = false; // The facilities changed: send them again
		std::string text = "Sending AgOpenGPS's position on the bus (NMEA 2000)";
		if (!send)
		{
			text = "Position on the bus stopped: ";
			text += !settings->is_nmea_send_enabled() ? "turned off in the settings" : (otherSender ? "another device sends its own" : "no valid position from AgOpenGPS");
		}
		log("GNSS") << text << std::endl;
	}
}

void Application::enter_developer_mode()
{
	const bool aogConnected = 0 != lastAogPacketMs && !isobus::SystemTiming::time_expired_ms(lastAogPacketMs, AOG_CONNECTED_MS);
	if (!developerMode.enter(aogConnected, aogSpeedMmPerS, isobus::SystemTiming::get_timestamp_ms()))
	{
		const std::int32_t tractorSpeed = developerMode.tractor_speed();
		const std::string reason = (0 != tractorSpeed) ? "the tractor reports " + format_speed(tractorSpeed) : "AgOpenGPS reports " + format_speed(aogSpeedMmPerS);
		developerRefusal = "Stop first: " + reason;
		log("TC") << "Developer mode refused: " << reason << std::endl;
		return;
	}
	developerRefusal.clear();
	set_tecu_speed(0);
	feed_developer_demand();
	tcServer->update_section_control_enabled(true);
	tcServer->set_totals_active_without_task(true);
	barSections = 0xFF;
	// The check is paused while on, so a warning from before would stay; after leaving it starts again
	events.resolve("unrecorded");
	sectionDemand.forget_unrecorded();
	for (const auto &client : tcServer->get_clients())
	{
		const std::uint64_t name = client.first->get_NAME().get_full_name();
		events.resolve(implement_event_key("wwd", name));
		sectionDemand.forget(name);
	}
	log("TC") << "Developer mode on: AgOpenGPS sections and speed are ignored until it is turned off" << std::endl;
	add_event({ "", "Developer mode on", "AgOpenGPS sections and speed are ignored", UiColour::Amber });
}

void Application::leave_developer_mode(const std::string &reason)
{
	developerMode.leave();
	set_tecu_speed(0);
	feed_developer_demand();
	tcServer->update_section_control_enabled(aogSectionControlOn);
	tcServer->set_totals_active_without_task(false);
	log("TC") << "Developer mode off: " << reason << std::endl;
	add_event({ "", "Developer mode off", reason, UiColour::Grey });
}

void Application::feed_developer_demand()
{
	tcServer->update_section_states(developerMode.demand());
	lastDeveloperFeedMs = isobus::SystemTiming::get_timestamp_ms();
}

void Application::update_developer_mode()
{
	const std::uint32_t now = isobus::SystemTiming::get_timestamp_ms();
	developerMode.update_tractor_speed(now);
	if (!developerMode.is_on())
	{
		return;
	}
	const std::int32_t tractorSpeed = developerMode.tractor_speed();
	if (developerMode.should_leave(tractorSpeed))
	{
		leave_developer_mode("The tractor reports " + format_speed(tractorSpeed));
		return;
	}
	if (developerMode.is_idle(now))
	{
		leave_developer_mode("No key pressed on the VT for 10 minutes");
		return;
	}
	if (isobus::SystemTiming::time_expired_ms(lastDeveloperFeedMs, DeveloperMode::FEED_INTERVAL_MS))
	{
		feed_developer_demand();
	}
}

namespace
{
	// Every periodic transmit is paced by how often update() is called, so warn when a gap passes the threshold.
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
	// Before tcServer->update(), like AOG's packets, so a late loop never finds the demand expired
	update_developer_mode();
	update_vt_language();
	busIdentityLogger->update();

	if (is_tc_quiet())
	{
		// Not calling update() holds the TC Status, which only the stack sends; messages wait in its queue
		lastTcServerUpdateCallMs = 0;
		tcServer->discard_queued_messages();
		tcServer->clear_stale_clients();
	}
	else
	{
		tcServer->request_measurement_commands();
		tcServer->update_rate_setpoints();
		tcServer->check_section_demand_lost();
		// element-to-channel changes, on AOG's map; one banner, as a second would replace the first
		std::string rateMessage;
		for (const auto &message : tcServer->take_rate_messages())
		{
			rateMessage += (rateMessage.empty() ? "" : "; ") + message;
		}
		if (!rateMessage.empty())
		{
			send_hardware_message(rateMessage, 5, HW_MSG_INFO);
		}
		// prescription control alarms (refused, no reply, RC lost): one banner
		std::string rateAlert;
		for (const auto &alert : tcServer->take_rate_alerts())
		{
			rateAlert += (rateAlert.empty() ? "" : "; ") + alert;
		}
		if (!rateAlert.empty())
		{
			send_hardware_message(rateAlert, 10, HW_MSG_ALERT);
		}
		send_rate_actuals();
		send_implement_list();
		warn_if_late("tcServer->update()", lastTcServerUpdateCallMs, 200);
		// Taken before update(): a reconnecting client's Working Set Master can still be queued when its
		// first Client Task arrives, and only after update() has processed it is the client active
		const auto staleCandidates = tcServer->take_stale_client_candidates();
		tcServer->update();
		tcServer->update_task_totals();
		recover_stale_clients(staleCandidates);
		for (const auto name : tcServer->take_refused_restores())
		{
			const auto snapshot = implementSnapshots.find(name);
			add_event({ "", "Totals not restored", "TC adds them up: " + (snapshot != implementSnapshots.end() ? snapshot->second.displayName : std::string("an implement")), UiColour::Amber });
		}
	}
	if (tcDiagnostics)
		tcDiagnostics->update();
	if (tecuDiagnostics && tecuCF)
		tecuDiagnostics->update();
	if (speedMessagesInterface)
	{
		warn_if_late("speedMessagesInterface->update()", lastSpeedUpdateCallMs, 200);
		speedMessagesInterface->update();
	}
	if (nmea2000MessageInterface)
	{
		update_nmea2000_position();
		nmea2000MessageInterface->update();
	}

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

	check_automatic_tc_number();
	remember_tc_address();

	if (vtClient)
	{
		update_events();
		update_vt_client();
	}

	log_section_demand();
	static std::uint32_t lastSectionDemandCheckMs = 0;
	if (isobus::SystemTiming::time_expired_ms(lastSectionDemandCheckMs, 1000))
	{
		check_section_demand();
		check_interrupted_task();
		check_office_tasks();
		check_office_import();
		lastSectionDemandCheckMs = isobus::SystemTiming::get_timestamp_ms();
	}

	static std::uint32_t lastConflictCheck = 0;
	if (isobus::SystemTiming::time_expired_ms(lastConflictCheck, 15000))
	{
		check_tc_number_conflict();
		lastConflictCheck = isobus::SystemTiming::get_timestamp_ms();
	}

	// Diff active implement clients once per second so disconnect messages retain prior metadata.
	static std::uint32_t lastImplementScanMs = 0;
	if (isobus::SystemTiming::time_expired_ms(lastImplementScanMs, 1000))
	{
		std::map<std::uint64_t, ImplementSnapshot> currentImplementSnapshots;
		for (auto &client : tcServer->get_clients())
		{
			auto &state = client.second;
			const bool announced = implementSnapshots.find(client.first->get_NAME().get_full_name()) != implementSnapshots.end();
			// A new implement waits for its geometry answers, so its connect message can name its width. The requests
			// are queued with the measurement commands; before that, nothing to wait for doesn't mean settled.
			if (state.get_number_of_sections() > 0 && (announced || (state.are_measurement_commands_sent() && state.is_geometry_settled(isobus::SystemTiming::get_timestamp_ms()))))
			{
				const ImplementDetails details = derive_implement_details(state);
				currentImplementSnapshots[client.first->get_NAME().get_full_name()] = { details, client.first->get_NAME().get_device_class(), client.first->get_address() };
			}
		}

		for (const auto &[name, implement] : currentImplementSnapshots)
		{
			if (implementSnapshots.find(name) == implementSnapshots.end())
			{
				events.resolve(implement_event_key("lost", name));
				add_event({ "", implement.displayName + " connected", std::string(device_class_name(implement.deviceClass)) + " · address " + std::to_string(implement.address) + " · " + std::to_string(implement.sections) + " sections", UiColour::Green });
				if (implement.sections > 64)
				{
					// Leads with the limit: the 60-byte banner cap cuts the end, and the name can be long.
					send_hardware_message("Only 64 of " + std::to_string(implement.sections) + " sections switch: " + implement.displayName, 20, HW_MSG_ALERT);
					continue;
				}
				std::ostringstream message;
				message << "Implement: " << implement.displayName << " (" << static_cast<int>(implement.sections) << " sections";
				if (implement.widthMm > 0)
				{
					message << ", " << format_metres(implement.widthMm);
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
				add_event({ "", implement.displayName + " lost", "It stopped answering", UiColour::Red, implement_event_key("lost", name), true });
				events.resolve(implement_event_key("wwd", name));
				sectionDemand.forget(name);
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

	// When no clients with sections, send 0 sections as heartbeat so AOG knows TC is alive
	if (isobus::SystemTiming::time_expired_ms(lastHeartbeatTransmit, 100))
	{
		bool anyClientWithSections = false;
		// While quiet the implements are reconnecting and their reports are discarded: report no sections,
		// so AOG maps coverage on its own instead of from the last known states
		const bool tcQuietNow = is_tc_quiet();
		for (auto &client : tcServer->get_clients())
		{
			if (tcQuietNow)
			{
				break;
			}
			auto &state = client.second;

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

		if (settings->is_aog_heartbeat_enabled() && !anyClientWithSections)
		{
			std::vector<uint8_t> heartbeatData = { 0, 0 }; // section control disabled, 0 sections
			udpConnections->send(0x80, 0xF0, heartbeatData);
		}

		lastHeartbeatTransmit = isobus::SystemTiming::get_next_period_start_ms(lastHeartbeatTransmit, 100);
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
			lastJ1939SpeedTransmit = isobus::SystemTiming::get_next_period_start_ms(lastJ1939SpeedTransmit, 100);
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
		tcServer->send_gnss_quality(current_gnss_quality());
		lastGnssSendMs = isobus::SystemTiming::get_next_period_start_ms(lastGnssSendMs, 250);
	}

	// Send guidance track data (DDI 507-511, 513) to implements every 250 ms
	static std::uint32_t lastTrackSendMs = 0;
	if (tcServer && isobus::SystemTiming::time_expired_ms(lastTrackSendMs, 250))
	{
		// While AOG is disconnected nothing is sent, so implements see the updates stop. Sequence
		// tracking restarts, in case AOG did, and the line deviation is dropped until AOG sends a new one.
		const bool aogConnectedNow = is_aog_connected();
		if (!aogConnectedNow && aogWasConnectedForTrack)
		{
			trackProvider.reset(); // Treat next packet as fresh start after the gap
			lineDeviationMm.reset();
		}
		aogWasConnectedForTrack = aogConnectedNow;

		if (aogConnectedNow)
		{
			tcServer->send_guidance_track_data(scoped_track_context(), lineDeviationMm);
		}
		lastTrackSendMs = isobus::SystemTiming::get_next_period_start_ms(lastTrackSendMs, 250);
	}

	// NMEA2000 XTE every second, from the first deviation AOG sent. It goes on without a line or without AOG,
	// saying so: an implement must not keep steering on the last deviation.
	static std::uint8_t xteSid = 0;
	static std::uint32_t lastXteTransmit = 0;
	if (lastXteValue && isobus::SystemTiming::time_expired_ms(lastXteTransmit, 1000))
	{
		const auto xteData = nmea2000_xte_message(xteSid % 253 + 1, lineDeviationMm);
		if (isobus::CANNetworkManager::CANNetwork.send_can_message(0x1F903, xteData.data(), xteData.size(), tcCF))
		{
			xteSid = xteData[0];
			lastXteTransmit = isobus::SystemTiming::get_next_period_start_ms(lastXteTransmit, 1000);
		}
	}

	return true;
}

/// @brief Appends at most maxBytes of text, cut on a UTF-8 character boundary
static void append_utf8_cut(std::vector<std::uint8_t> &out, const std::string &text, std::size_t maxBytes)
{
	std::size_t length = std::min(text.size(), maxBytes);
	while ((length > 0) && (length < text.size()) && ((static_cast<std::uint8_t>(text[length]) & 0xC0) == 0x80))
	{
		length--; // don't split a multi-byte character
	}
	out.insert(out.end(), text.begin(), text.begin() + static_cast<std::ptrdiff_t>(length));
}

void Application::on_rate_assignment(std::span<const std::uint8_t> data)
{
	std::uint64_t clientName = 0;
	for (std::uint8_t i = 0; i < 8; i++)
	{
		clientName |= static_cast<std::uint64_t>(data[i]) << (8 * i);
	}
	const std::uint16_t elementNumber = static_cast<std::uint16_t>(data[8] | (data[9] << 8));
	const std::uint16_t ddi = static_cast<std::uint16_t>(data[10] | (data[11] << 8));
	const std::uint8_t modeValue = data[12];
	const std::uint8_t source = data[13];
	if (modeValue > static_cast<std::uint8_t>(RateAssignMode::None))
	{
		log("Rate") << "RateController: element " << elementNumber << " (DDI " << ddi << "): unknown rate source mode " << int(modeValue) << ", ignored" << std::endl;
		return;
	}
	const auto mode = static_cast<RateAssignMode>(modeValue);
	const RateAssignResult result = tcServer->set_rate_assignment(clientName, elementNumber, ddi, mode, source);
	std::string modeText = (mode == RateAssignMode::None) ? "None" : "Auto";
	if (mode == RateAssignMode::Source)
	{
		modeText = "Source " + std::to_string(source);
	}
	const char *resultText = "not found";
	switch (result)
	{
		case RateAssignResult::Done:
			resultText = "done";
			break;
		case RateAssignResult::Unchanged:
			resultText = "unchanged";
			break;
		case RateAssignResult::Applying:
			resultText = "refused, implement applying";
			break;
		default:
			break;
	}
	log("Rate") << "RateController: element " << elementNumber << " (DDI " << ddi << ") of " << clientName << " -> " << modeText << ": " << resultText << std::endl;
	lastImplementListCheckMs = 0; // the changed row goes back at once
}

void Application::send_implement_list()
{
	// PGN 0xF6 to RateController, one message per rate element:
	// [generation u16][row][rows] then [NAME u64][element u16][DDI u16][mode][source][resolved channel][Rx state 0-7]
	// [flags: bit 0 applying, 1 not installed (158 = 3), 2 held rate][implement no.][100: was the share, kept for the frame layout][designator length]
	// [designator][implement name]; rows 0 = no rate elements (header only)
	if (!rateControllerEndpoint)
	{
		implementRows.clear();
		implementListSent = false; // a newly linked RC gets the list at once
		return;
	}
	if ((lastImplementListCheckMs != 0) && !isobus::SystemTiming::time_expired_ms(lastImplementListCheckMs, IMPLEMENT_LIST_CHECK_MS))
	{
		return;
	}
	lastImplementListCheckMs = std::max<std::uint32_t>(isobus::SystemTiming::get_timestamp_ms(), 1); // 0 means "check now"

	std::vector<std::vector<std::uint8_t>> rows;
	for (const auto &assignment : tcServer->get_rate_assignments().rows)
	{
		std::vector<std::uint8_t> row;
		for (std::uint8_t i = 0; i < 8; i++)
		{
			row.push_back(static_cast<std::uint8_t>(assignment.clientName >> (8 * i)));
		}
		row.push_back(static_cast<std::uint8_t>(assignment.elementNumber & 0xFF));
		row.push_back(static_cast<std::uint8_t>(assignment.elementNumber >> 8));
		row.push_back(static_cast<std::uint8_t>(assignment.ddi & 0xFF));
		row.push_back(static_cast<std::uint8_t>(assignment.ddi >> 8));
		row.push_back(static_cast<std::uint8_t>(assignment.mode));
		row.push_back((assignment.mode == RateAssignMode::Source) ? assignment.source : 0);
		row.push_back(assignment.resolved);
		row.push_back(static_cast<std::uint8_t>(assignment.rxState));
		row.push_back(static_cast<std::uint8_t>((assignment.applying ? 0x01 : 0x00) | (assignment.notInstalled ? 0x02 : 0x00) | (assignment.heldRate ? 0x04 : 0x00)));
		row.push_back(assignment.clientIndex);
		row.push_back(100); // was the share: kept so RateController's parser is unchanged
		std::vector<std::uint8_t> designator;
		append_utf8_cut(designator, assignment.designator, IMPLEMENT_TEXT_MAX);
		row.push_back(static_cast<std::uint8_t>(designator.size()));
		row.insert(row.end(), designator.begin(), designator.end());
		const auto implement = implementSnapshots.find(assignment.clientName);
		if (implement != implementSnapshots.end())
		{
			append_utf8_cut(row, implement->second.displayName, IMPLEMENT_TEXT_MAX);
		}
		rows.push_back(std::move(row));
	}

	const bool changed = (rows != implementRows) || !implementListSent;
	if (changed)
	{
		if (rows != implementRows)
		{
			implementListGeneration++;
			log("Rate") << "Implement list to RateController: " << rows.size() << " rate element" << (rows.size() == 1 ? "" : "s") << ", generation " << implementListGeneration << std::endl;
		}
		implementRows = std::move(rows);
	}
	if (changed || isobus::SystemTiming::time_expired_ms(lastImplementListSentMs, IMPLEMENT_LIST_RESEND_MS))
	{
		lastImplementListSentMs = isobus::SystemTiming::get_timestamp_ms();
		implementListSent = true;
		const std::uint8_t count = static_cast<std::uint8_t>(std::min<std::size_t>(implementRows.size(), 255));
		std::vector<std::uint8_t> payload;
		if (count == 0)
		{
			payload = { static_cast<std::uint8_t>(implementListGeneration & 0xFF), static_cast<std::uint8_t>(implementListGeneration >> 8), 0, 0 };
			udpConnections->send_to(*rateControllerEndpoint, 0x80, 0xF6, payload);
		}
		for (std::uint8_t i = 0; i < count; i++)
		{
			payload = { static_cast<std::uint8_t>(implementListGeneration & 0xFF), static_cast<std::uint8_t>(implementListGeneration >> 8), i, count };
			payload.insert(payload.end(), implementRows[i].begin(), implementRows[i].end());
			udpConnections->send_to(*rateControllerEndpoint, 0x80, 0xF6, payload);
		}
	}
}

GuidanceTrackContext Application::scoped_track_context() const
{
	// AOG's own guidance reference ID (see GuidanceTrackProvider) is only unique
	// within whichever field AOG currently has open — fold in the field's own
	// persistent index (upper 16 bits) so DDI 508 is unique across fields too.
	// Without an active field, there's nothing to scope the ID to — don't send it.
	GuidanceTrackContext scoped = currentTrackContext;
	if (scoped.valid)
	{
		if (!openFieldName.empty())
		{
			scoped.guidanceReferenceLineId = (static_cast<std::uint32_t>(currentFieldIndex) << 16) |
			  (scoped.guidanceReferenceLineId & 0xFFFFu);
		}
		else
		{
			scoped.valid = false;
		}
	}
	return scoped;
}

bool Application::is_aog_connected() const
{
	return (lastAogPacketMs != 0) && !isobus::SystemTiming::time_expired_ms(lastAogPacketMs, AOG_CONNECTION_TIMEOUT_MS);
}

bool Application::is_field_open() const
{
	// Older AgOpenGPS versions send no field name, only section demand while a field is open
	return is_aog_connected() && (!openFieldName.empty() || sectionDemand.is_arriving());
}

void Application::send_rate_actuals()
{
	// PGN 0xF5 to RateController, per announced channel (elements 0 when none match) and once after it loses them:
	// [channel][actual DDI lo, hi][rate int32][total DDI lo, hi][total int32][elements][flags][288][width mm int32][area m2 int32]
	// [default rate int32, -1 = not known][VT units: Language Command byte 4, 0xFF = not known]
	// [rate DVP scale float32, 0 = none][DVP text length n, 0-32][n text bytes][states]
	// flags: bit 0 rate valid, 1 total valid, 2-3 158 as reported, 4 has 158, 5 no reply, 6 width valid, 7 area valid
	// states (RateChannelState, any element): bit 0 blocked, 1 not released, 2 held rate, 3 no 158 keeps the last rate,
	// 4 not used (was share kept), 5 confirming 158
	if (rateControllerEndpoint && isobus::SystemTiming::time_expired_ms(lastRateControllerMs, RATE_CONTROLLER_TIMEOUT_MS))
	{
		// RateController has closed (or stopped announcing channels): stop sending to its old port. Its next
		// 0xF4 sets it again.
		log("Rate") << "RateController silent for " << RATE_CONTROLLER_TIMEOUT_MS / 1000 << " s, actuals (PGN 0xF5) stopped" << std::endl;
		rateControllerEndpoint.reset();
	}
	if (rateControllerEndpoint && isobus::SystemTiming::time_expired_ms(lastRateActualsMs, 1000))
	{
		lastRateActualsMs = isobus::SystemTiming::get_next_period_start_ms(lastRateActualsMs, 1000);
		for (const auto &actuals : tcServer->get_rate_channel_actuals())
		{
			std::vector<std::uint8_t> payload = {
				actuals.channel,
				static_cast<std::uint8_t>(actuals.actualDdi & 0xFF),
				static_cast<std::uint8_t>(actuals.actualDdi >> 8),
				static_cast<std::uint8_t>(actuals.rate & 0xFF),
				static_cast<std::uint8_t>((actuals.rate >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.rate >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.rate >> 24) & 0xFF),
				static_cast<std::uint8_t>(actuals.totalDdi & 0xFF),
				static_cast<std::uint8_t>(actuals.totalDdi >> 8),
				static_cast<std::uint8_t>(actuals.total & 0xFF),
				static_cast<std::uint8_t>((actuals.total >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.total >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.total >> 24) & 0xFF),
				actuals.elements,
				actuals.flags,
				actuals.mode,
				static_cast<std::uint8_t>(actuals.widthMm & 0xFF),
				static_cast<std::uint8_t>((actuals.widthMm >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.widthMm >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.widthMm >> 24) & 0xFF),
				static_cast<std::uint8_t>(actuals.areaM2 & 0xFF),
				static_cast<std::uint8_t>((actuals.areaM2 >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.areaM2 >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.areaM2 >> 24) & 0xFF),
				static_cast<std::uint8_t>(actuals.defaultRate & 0xFF),
				static_cast<std::uint8_t>((actuals.defaultRate >> 8) & 0xFF),
				static_cast<std::uint8_t>((actuals.defaultRate >> 16) & 0xFF),
				static_cast<std::uint8_t>((actuals.defaultRate >> 24) & 0xFF),
				vtUnits
			};
			// the rate's unit as the implement presents it (DVP): RateController shows its units from it
			std::uint32_t scaleBits = 0;
			static_assert(sizeof(scaleBits) == sizeof(actuals.dvpScale), "float32");
			std::memcpy(&scaleBits, &actuals.dvpScale, sizeof(scaleBits));
			for (std::uint8_t i = 0; i < 4; i++)
			{
				payload.push_back(static_cast<std::uint8_t>((scaleBits >> (8 * i)) & 0xFF));
			}
			const std::size_t textLength = std::min<std::size_t>(actuals.dvpText.size(), 32);
			payload.push_back(static_cast<std::uint8_t>(textLength));
			payload.insert(payload.end(), actuals.dvpText.begin(), actuals.dvpText.begin() + static_cast<std::ptrdiff_t>(textLength));
			payload.push_back(actuals.states); // after the text, so a receiver that reads only 34 + n bytes is unaffected
			udpConnections->send_to(*rateControllerEndpoint, 0x80, 0xF5, payload);
		}
	}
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
	// Some implements leave the designators empty (the Kverneland E-COM sim does): fall back to the root
	// element's designator, then to the device class from the NAME the implement put in its DDOP.
	std::string name;
	std::string software;
	std::uint8_t deviceClass = 0;
	for (std::uint16_t i = 0; i < pool.size(); i++)
	{
		const auto object = pool.get_object_by_index(i);
		if (!object)
		{
			continue;
		}
		if (isobus::task_controller_object::ObjectTypes::Device == object->get_object_type())
		{
			const auto device = std::static_pointer_cast<isobus::task_controller_object::DeviceObject>(object);
			deviceClass = isobus::NAME(device->get_iso_name()).get_device_class();
			software = device->get_software_version();
			if (!device->get_designator().empty())
			{
				name = device->get_designator();
				break;
			}
		}
		else if (name.empty() &&
		         isobus::task_controller_object::ObjectTypes::DeviceElement == object->get_object_type() &&
		         isobus::task_controller_object::DeviceElementObject::Type::Device == std::static_pointer_cast<isobus::task_controller_object::DeviceElementObject>(object)->get_type())
		{
			name = object->get_designator();
		}
	}
	if (name.empty() && pool.size() > 0)
	{
		// The Kverneland demos name themselves only in the software version ("PWRW_II_ISO_SIM,1.03,2017-2-9")
		name = implement_name_without_designator(software, deviceClass);
	}
	if (!name.empty())
	{
		details.displayName = name;
	}

	// Sections add up per boom, so an implement with two booms is as wide as its widest one
	const auto geometry = isobus::DeviceDescriptorObjectPoolHelper::get_implement_geometry(pool);
	for (const auto &boom : geometry.booms)
	{
		std::int32_t boomWidthMillimetres = 0;
		for (const auto &section : boom.sections)
		{
			if (section.width_mm)
			{
				boomWidthMillimetres += section.width_mm.get();
			}
		}
		for (const auto &subBoom : boom.subBooms)
		{
			if (subBoom.sections.empty() && subBoom.width_mm)
			{
				boomWidthMillimetres += subBoom.width_mm.get();
			}
			for (const auto &section : subBoom.sections)
			{
				if (section.width_mm)
				{
					boomWidthMillimetres += section.width_mm.get();
				}
			}
		}
		details.widthMm = std::max(details.widthMm, boomWidthMillimetres);
	}

	// Implements that keep their widths as process data (a reversible plough: its sections cover both turn
	// sides) are only known by request: the device element's actual width (DDI 67) and default width (DDI 68)
	for (std::uint16_t i = 0; i < pool.size(); i++)
	{
		const auto element = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(pool.get_object_by_index(i));
		if (!element || isobus::task_controller_object::DeviceElementObject::Type::Device != element->get_type())
		{
			continue;
		}
		const auto actual = state.get_geometry_value(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkingWidth), element->get_element_number());
		if (0 == details.widthMm && actual && *actual > 0)
		{
			details.widthMm = *actual;
		}
		const auto defaultWidth = state.get_geometry_value(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::DefaultWorkingWidth), element->get_element_number());
		if (defaultWidth && *defaultWidth > 0)
		{
			details.defaultWidthMm = *defaultWidth;
		}
		break;
	}

	// Others answer only for their sections (a sprayer's boom reports 0): add up the requested section widths
	// per top-level boom, sub-booms included, like the DDOP widths above
	if (0 == details.widthMm)
	{
		std::map<std::uint16_t, std::int32_t> boomWidths;
		for (std::uint16_t i = 0; i < pool.size(); i++)
		{
			const auto section = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(pool.get_object_by_index(i));
			if (!section || isobus::task_controller_object::DeviceElementObject::Type::Section != section->get_type())
			{
				continue;
			}
			const auto width = state.get_geometry_value(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkingWidth), section->get_element_number());
			if (!width || *width <= 0)
			{
				continue;
			}
			if (const auto boom = boom_of_section(pool, section))
			{
				boomWidths[boom->get_object_id()] += *width;
			}
		}
		for (const auto &boom : boomWidths)
		{
			details.widthMm = std::max(details.widthMm, boom.second);
		}
	}

	return details;
}

void Application::start_tc_quiet_period(const std::string &reason)
{
	tcQuiet.start(reason, isobus::SystemTiming::get_timestamp_ms());
	tcServer->set_quiet(true);
}

bool Application::is_tc_quiet()
{
	if (tcQuiet.end_if_over(isobus::SystemTiming::get_timestamp_ms()))
	{
		tcServer->set_quiet(false);
	}
	return tcQuiet.is_quiet();
}

void Application::recover_stale_clients(const std::vector<std::shared_ptr<isobus::ControlFunction>> &candidates)
{
	if (tcQuiet.has_recoveries())
	{
		for (const auto &connected : tcServer->get_clients()) // snapshot copy — see get_clients()'s declaration
		{
			if (nullptr != connected.first)
			{
				tcQuiet.reconnected(connected.first->get_NAME().get_full_name());
			}
		}
	}

	const std::uint32_t nowMs = isobus::SystemTiming::get_timestamp_ms();
	for (const auto &client : tcServer->find_stale_clients(candidates))
	{
		const std::uint64_t name = client->get_NAME().get_full_name();
		const std::string clientText = format_hex_address(client->get_address()) + " (NAME " + std::to_string(name) + ")";
		switch (tcQuiet.recover(name, clientText, nowMs))
		{
			case TcQuietPeriod::Recovery::Wait:
				break;
			case TcQuietPeriod::Recovery::GiveUp:
				// Not connected, so no DDOP is loaded to take its name from
				send_hardware_message("Power-cycle " + std::string(device_class_name(client->get_NAME().get_device_class())) + " (address " + std::to_string(client->get_address()) + "): won't reconnect", 20, HW_MSG_ALERT);
				break;
			case TcQuietPeriod::Recovery::Start:
				send_hardware_message("Reconnecting implement", 5, HW_MSG_INFO);
				start_tc_quiet_period("stale client " + clientText);
				return; // One quiet period reconnects every client
		}
	}
}

void Application::log_section_demand()
{
	const std::uint32_t nowMs = isobus::SystemTiming::get_timestamp_ms();
	if (!sectionDemand.log_due(nowMs))
	{
		return;
	}
	std::uint8_t numberOfSections = 0;
	for (const auto &client : tcServer->get_clients())
	{
		numberOfSections = std::max(numberOfSections, client.second.get_number_of_sections());
	}
	sectionDemand.write_log(numberOfSections, nowMs);
}

void Application::remember_automatic_tc_number(std::uint8_t number)
{
	if (!settings->set_last_automatic_tc_number(number))
	{
		log("TC Config") << "Failed to save TC number " << static_cast<int>(number) << " for the next start" << std::endl;
	}
}

void Application::remember_tc_address()
{
	if (!tcCF->get_address_valid())
	{
		return;
	}
	const std::uint8_t number = tcCF->get_NAME().get_function_instance() + 1;
	const std::uint8_t address = tcCF->get_address();
	if (settings->get_tc_address(number) == address)
	{
		return;
	}
	// ISO 11783-5, 4.3.3.4: a new address is the one to claim at every later start. Some VTs also need it (#221).
	log("TC Config") << "TC number " << static_cast<int>(number) << " claims address " << static_cast<int>(address) << " first from now on" << std::endl;
	if (!settings->set_tc_address(number, address))
	{
		log("TC Config") << "Failed to save the address of the task controller for the next start" << std::endl;
	}
}

void Application::check_automatic_tc_number()
{
	if (Settings::TC_NUMBER_AUTOMATIC != tcNumberAtStart || !settings->is_tc_number_automatic() ||
	    !isobus::SystemTiming::time_expired_ms(lastTcNumberCheckMs, 1000))
	{
		return;
	}
	lastTcNumberCheckMs = isobus::SystemTiming::get_timestamp_ms();

	TcNumbersTaken taken = 0;
	for (const auto &cf : isobus::CANNetworkManager::CANNetwork.get_control_functions(false))
	{
		if (cf && cf->get_address_valid() && isobus::ControlFunction::Type::Internal != cf->get_type())
		{
			taken |= taken_tc_number(cf->get_NAME());
		}
	}
	const std::uint8_t last = settings->get_last_automatic_tc_number();
	const auto next = choose_tc_number(taken, last);
	if (!next || *next == last)
	{
		return;
	}
	// The number is part of our NAME: changing it now would drop every implement during work
	log("TC Config") << "Another task controller has TC number " << static_cast<int>(last) << ". We use number " << static_cast<int>(*next) << " from the next start." << std::endl;
	send_hardware_message("TC number " + std::to_string(last) + " is taken. Restart AOG-TaskController to use number " + std::to_string(*next), 20, HW_MSG_ALERT);
	remember_automatic_tc_number(*next);
}

void Application::check_section_demand()
{
	const std::uint32_t nowMs = isobus::SystemTiming::get_timestamp_ms();
	sectionDemand.update_arriving(nowMs);
	if (developerMode.is_on())
	{
		return;
	}
	bool workingNow = false;
	bool demandWarned = false;
	std::string warnedNames;
	for (auto &client : tcServer->get_clients())
	{
		const std::uint64_t name = client.first->get_NAME().get_full_name();
		auto &state = client.second;
		std::vector<bool> actual;
		for (std::uint8_t i = 0; i < state.get_number_of_sections(); i++)
		{
			actual.push_back(SectionState::ON == state.get_section_actual_state(i));
		}
		workingNow = workingNow || (actual.end() != std::find(actual.begin(), actual.end(), true));
		const auto warning = sectionDemand.check_working(name,
		                                                 format_hex_address(client.first->get_address()),
		                                                 state.is_section_control_enabled(),
		                                                 actual,
		                                                 nowMs);
		if (SectionDemand::Warning::Cleared == warning)
		{
			events.resolve(implement_event_key("wwd", name));
		}
		else if (SectionDemand::Warning::Raised == warning)
		{
			const bool arriving = sectionDemand.is_arriving();
			const std::string implementName = derive_implement_details(state).displayName;
			add_event({ "", "Working, no sections asked", (arriving ? "Section Auto on in AOG? " : "Field open in AOG? ") + implementName, UiColour::Red, implement_event_key("wwd", name), true });
			warnedNames += (warnedNames.empty() ? "" : ", ") + implementName;
		}
		demandWarned = demandWarned || sectionDemand.is_warned(name);
	}
	if (!warnedNames.empty())
	{
		// One banner, as a second would replace the first. The names go last: it is cut at 60 bytes
		send_hardware_message((sectionDemand.is_arriving() ? "Working, check AOG section Auto: " : "No field open in AOG, working: ") + warnedNames, 20, HW_MSG_ALERT);
	}

	const auto shown = tcServer->shown_task();
	const bool recorded = !aogSendsFieldName || !openFieldName.empty() || (shown && shown->running);
	const auto unrecorded = sectionDemand.check_unrecorded(workingNow, recorded, nowMs);
	if (SectionDemand::Warning::Cleared == unrecorded)
	{
		events.resolve("unrecorded");
	}
	else if (SectionDemand::Warning::Raised == unrecorded && !demandWarned)
	{
		// The no-sections-asked event already names this cause
		add_event({ "", "Working, no task running", "Open a field in AgOpenGPS to record it", UiColour::Amber, "unrecorded", true });
	}
}

void Application::check_interrupted_task()
{
	const auto field = tcServer->interrupted_field();
	if (field.has_value() == interruptedListed)
	{
		return;
	}
	interruptedListed = field.has_value();
	if (!interruptedListed)
	{
		events.resolve("interrupted");
		return;
	}
	log("Tasks") << "Task \"" << *field << "\" was running when the TC last stopped" << std::endl;
	add_event({ "", "Task was interrupted", "Open to go on: " + *field, UiColour::Amber, "interrupted", true });
}

void Application::check_office_tasks()
{
	officeTasksToPick = 0;
	const auto visit = tcServer->current_visit();
	if (!visit || !officeImport.get_current())
	{
		return;
	}
	const TaskStore store = tcServer->get_task_store();
	const Task &record = store.tasks[visit->task];
	const TaskPeriod &period = record.periods[visit->period];
	if (!period.stop.empty() || record.office || period.start == officeAnsweredStart)
	{
		return;
	}
	const auto offered = offered_office_tasks(store);
	officeTasksToPick = static_cast<std::size_t>(std::count_if(offered.begin(), offered.end(), [](const office_tasks::Offered &task) { return task.matches; }));
	if (officeTasksToPick > 0 && period.start != officeAskedStart)
	{
		officeAskedStart = period.start;
		add_event({ "", "Field has " + std::to_string(officeTasksToPick) + (1 == officeTasksToPick ? " office task" : " office tasks"), "Pick one under Task, Task list", UiColour::Grey });
	}
}

std::vector<office_tasks::Offered> Application::offered_office_tasks(const TaskStore &store) const
{
	if (!officeImport.get_current())
	{
		return {};
	}
	return office_tasks::offered(store, tcServer->current_visit(), *officeImport.get_current(), officeImport.get_current_folder());
}

void Application::check_office_import()
{
	if (!is_field_open())
	{
		officeImport.retry();
		tcServer->set_office_folder(officeImport.get_current_folder());
	}
	const bool ready = officeImport.look();
	if (ready == officeFolderReady)
	{
		return;
	}
	officeFolderReady = ready;
	officeImportResult.clear();
	if (ready)
	{
		log("Tasks") << "Found a TASKDATA folder to import" << std::endl;
		add_event({ "", "Office file ready", "Press Import on the Task page", UiColour::Grey });
	}
}

void Application::stop()
{
	// First, while CAN is still running. The main loop has ended, so nothing turns the sections on again.
	const bool implementsReleased = tcServer && isobus::CANHardwareInterface::is_running() && tcServer->release_implements();
	if (implementsReleased)
	{
		log("TC") << "Stopping: every section off and section control off" << std::endl;
	}
	if (vtClient && vtClientStarted)
	{
		vtClient->terminate();
	}
	isobus::CANNetworkManager::CANNetwork.remove_global_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::LanguageCommand), on_language_command, this);
	isobus::CANNetworkManager::CANNetwork.remove_global_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::AddressClaim), on_address_claim, nullptr);
	isobus::CANNetworkManager::CANNetwork.remove_control_function_status_change_callback(on_control_function_state);
	isobus::CANNetworkManager::CANNetwork.remove_any_control_function_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::WheelBasedSpeedAndDistance), on_tractor_speed, this);
	isobus::CANNetworkManager::CANNetwork.remove_any_control_function_parameter_group_number_callback(static_cast<std::uint32_t>(isobus::CANLibParameterGroupNumber::GroundBasedSpeedAndDistance), on_tractor_speed, this);
	busIdentityLogger.reset();
	if (tcServer)
	{
		tcServer->terminate();
	}
	// start() also starts the update thread when the driver fails to open, so check is_running()
	// rather than whether start() succeeded.
	if (isobus::CANHardwareInterface::is_running())
	{
		if (implementsReleased)
		{
			// CANHardwareInterface::stop() drops the frames still in its transmit queue
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
		isobus::CANHardwareInterface::stop();
	}
}
