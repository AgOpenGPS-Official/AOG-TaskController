/**
 * @author Daan Steenbergen
 * @brief The main application class
 * @version 0.1
 * @date 2025-1-20
 *
 * @copyright 2025 Daan Steenbergen
 */
#pragma once

#include <array>
#include <atomic>
#include <boost/asio.hpp>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "isobus/hardware_integration/can_hardware_plugin.hpp"
#include "isobus/isobus/isobus_functionalities.hpp"
#include "isobus/isobus/isobus_speed_distance_messages.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client_update_helper.hpp"
#include "isobus/isobus/nmea2000_message_interface.hpp"

#include "distance_counter.hpp"
#include "logging_utils.hpp"
#include "settings.hpp"
#include "task_controller.hpp"
#include "tractor_facilities.hpp"
#include "udp_connections.hpp"

class Application
{
public:
	Application(std::shared_ptr<isobus::CANHardwarePlugin> canDriver);

	bool initialize();
	bool update();
	void stop();

private:
	struct ImplementDetails
	{
		std::string displayName = "No implement";
		std::uint8_t sections = 0;
		std::string widthText;
		std::string boomOffsetText;
	};

	struct ImplementSnapshot
	{
		std::string displayName;
		std::uint8_t sections = 0;
		std::string widthText;
	};

	struct WorkingWithoutDemand
	{
		std::uint32_t sinceMs = 0;
		bool warned = false;
	};

	void send_task_controller_status_message();

	/// @brief Keeps the TC off the bus (no TC Status, no TC server update) for TC_QUIET_PERIOD_MS
	/// @param reason Logged, so the log shows why clients are about to reconnect
	void start_tc_quiet_period(const std::string &reason);
	bool is_tc_quiet(); ///< Also ends an expired quiet period
	void recover_stale_clients(const std::vector<std::shared_ptr<isobus::ControlFunction>> &candidates);

	/// @brief Logs AOG's section demand (PGN 229) when it changed, at most every SECTION_DEMAND_LOG_INTERVAL_MS
	void log_section_demand();
	/// @brief Logs when PGN 229 starts and stops, and warns when an implement in automatic is working
	/// while AOG asks for no sections — e.g. AOG's own section Auto button is off after a field change
	void check_section_demand();
	static std::string describe_section_demand(const std::vector<bool> &demand, std::uint8_t numberOfSections);

	bool setup_can_hardware();
	bool setup_control_functions();
	void setup_task_controller_server();
	void setup_tecu_interfaces();
	void setup_udp_connections();

	void setup_vt_client();
	void update_vt_client();
	void process_vt_events();
	void handle_vt_soft_key(std::uint16_t objectID);
	void handle_vt_numeric_value(std::uint16_t objectID, std::uint32_t value);
	void try_start_vt_client();
	void handle_vt_disconnected();
	void log_vt_capabilities_once();
	void sync_vt_config_once();
	void update_vt_section_map();
	void update_vt_status_strings(bool aogConnected);

	void send_vt_string_if_changed(std::uint16_t objectID, const std::string &value);
	void send_hardware_message(const std::string &text, std::uint8_t duration, std::uint8_t color);
	ImplementDetails derive_implement_details(ClientState &state) const;

	static constexpr std::uint8_t HW_MSG_ALERT = 0;
	static constexpr std::uint8_t HW_MSG_INFO = 1;

	std::shared_ptr<Settings> settings = std::make_shared<Settings>();
	boost::asio::io_context ioContext = boost::asio::io_context();
	std::shared_ptr<UdpConnections> udpConnections = std::make_shared<UdpConnections>(settings, ioContext);

	std::shared_ptr<isobus::CANHardwarePlugin> canDriver;
	std::shared_ptr<MyTCServer> tcServer;
	std::shared_ptr<isobus::InternalControlFunction> tcCF = nullptr;
	std::shared_ptr<isobus::InternalControlFunction> tecuCF = nullptr;
	std::unique_ptr<isobus::SpeedMessagesInterface> speedMessagesInterface;
	std::unique_ptr<isobus::NMEA2000MessageInterface> nmea2000MessageInterface;
	std::unique_ptr<TractorFacilities> tractorFacilities;
	std::unique_ptr<isobus::ControlFunctionFunctionalities> tecuFunctionalities;
	std::unique_ptr<isobus::ControlFunctionFunctionalities> tcFunctionalities;
	std::shared_ptr<isobus::VirtualTerminalClient> vtClient;
	std::unique_ptr<isobus::VirtualTerminalClientUpdateHelper> vtUpdateHelper;
	std::vector<std::uint8_t> vtObjectPool;
	bool vtClientStarted = false;
	bool vtConfigSynced = false;
	bool vtWasConnected = false;
	bool vtConnectionWarningLogged = false;
	bool vtCapabilitiesLogged = false;
	/// The VT listeners run on the stack update thread, so they only store the event and main handles it.
	/// Only the latest of each is kept, so a burst of events can't push out a config edit.
	std::mutex vtEventsMutex;
	std::optional<std::uint16_t> pendingVtSoftKey;
	std::map<std::uint16_t, std::uint32_t> pendingVtValues; ///< Latest value per config object
	std::uint8_t nmea2000SequenceIdentifier = 0;
	std::uint32_t lastJ1939SpeedTransmit = 0;
	std::uint32_t lastTCStatusTransmit = 0;

	/// Longer than the 6 s a client waits for TC Status before it drops the connection and starts over
	static constexpr std::uint32_t TC_QUIET_PERIOD_MS = 6500;
	/// Minimum time between two quiet periods started for stale clients, so reconnecting clients get time to finish
	static constexpr std::uint32_t STALE_CLIENT_RECOVERY_COOLDOWN_MS = 30000;
	/// A client still stale after this many quiet periods does not reconnect this way; stop disturbing the others
	static constexpr std::uint8_t MAX_STALE_CLIENT_RECOVERIES = 3;
	bool tcQuiet = false;
	std::uint32_t tcQuietUntilMs = 0; ///< Valid while tcQuiet
	bool staleClientRecoveryStarted = false;
	std::uint32_t lastStaleClientRecoveryMs = 0; ///< Valid once staleClientRecoveryStarted
	std::map<std::uint64_t, std::uint8_t> staleClientRecoveries; ///< Quiet periods started per client NAME, reset once it reconnects
	std::int32_t lastSpeedValue = 0;
	std::int32_t lastXteValue = 0;
	std::uint8_t gnssFixQuality = 0; ///< AOG fix quality (NMEA 2000 GNSS Method): 0=invalid, 1=GPS, 2=DGPS, 3=PPS, 4=RTK Fix, 5=Float, 6=Estimated, 7=Manual, 8=Simulated
	std::uint32_t lastGnssQualityMs = 0; ///< Timestamp of last PGN 0xD6 fix-quality update (0 = never received)
	static constexpr std::uint32_t GNSS_QUALITY_TIMEOUT_MS = 2000; ///< No PGN 0xD6 for this long = fix quality unknown
	DistanceCounter distanceCounter;
	std::uint32_t lastAogPacketMs = 0;
	static constexpr std::uint8_t RATE_CONTROLLER_SOURCE = 0x70; ///< AgIO-framing source of RateController's 0xF2 / 0xF4 (AOG's own 0xF4 comes from 0x7F)
	std::optional<udp::endpoint> rateControllerEndpoint; ///< Where RateController's channel info (PGN 0xF4) came from: actuals (0xF5) go back there
	std::uint32_t lastRateActualsMs = 0; ///< When PGN 0xF5 was last sent
	/// The VT's Language Command byte 4 (mass bits 0-1, volume 2-3, area 4-5, distance 6-7), 0xFF = none yet;
	/// set on the CAN thread, sent to RateController in 0xF5 byte 28 so its units follow the VT
	std::atomic<std::uint8_t> vtUnits{ 0xFF };
	std::uint8_t vtUnitsLogged = 0xFF;
	std::uint32_t lastVtUnitsRequestMs = 0;
	static void on_language_command(const isobus::CANMessage &message, void *parent);
	void update_vt_units();
	std::uint32_t lastRateControllerMs = 0; ///< When RateController's channel info (PGN 0xF4) last came
	static constexpr std::uint32_t RATE_CONTROLLER_TIMEOUT_MS = 5000; ///< No 0xF4 for this long (RC sends it every 2 s): RC closed, no more 0xF5

	/// @brief Sends each rate channel's actual rate and total to RateController (PGN 0xF5), once a second
	void send_rate_actuals();

	bool tractorFacilitiesSentOnPowerUp = false;

	/// @brief AOG opened a field: switch section control on, as if AOG's SC button was pressed (if enabled in settings)
	/// @param how What showed the field opening, for the log
	void on_aog_field_opened(const std::string &how);
	/// The field name (PGN 0xF3) and PGN 229 resuming both report one field opening; act on it once
	static constexpr std::uint32_t FIELD_OPEN_DEDUPLICATE_MS = 5000;
	std::uint32_t lastFieldOpenAppliedMs = 0; ///< When on_aog_field_opened() last switched section control on, 0 = never
	/// Set once AOG sent a field name (PGN 0xF3). From then on only a new field name counts as a field opening:
	/// a gap in PGN 229 (AOG stalling, lost UDP packets) must not override the operator switching section control off.
	bool aogSendsFieldName = false;
	std::string openFieldName; ///< Last field name AOG reported, empty while no field is open

	static constexpr std::uint32_t SECTION_DEMAND_LOG_INTERVAL_MS = 200;
	static constexpr std::uint32_t SECTION_DEMAND_TIMEOUT_MS = 2000; ///< AOG sends PGN 229 every frame while a field is open
	static constexpr std::uint32_t WORKING_WITHOUT_DEMAND_WARNING_MS = 10000;
	std::vector<bool> sectionDemand; ///< Last section states from AOG (PGN 229)
	std::vector<bool> loggedSectionDemand; ///< The section demand last written to the log
	std::uint32_t sectionDemandChangesSinceLog = 0;
	std::uint32_t lastSectionDemandMs = 0; ///< When PGN 229 was last received, 0 = never
	std::uint32_t lastSectionDemandLogMs = 0;
	bool sectionDemandArriving = false;
	std::map<std::uint64_t, WorkingWithoutDemand> workingWithoutDemand; ///< Per client NAME
	std::uint32_t vtDisconnectedSinceMs = 0;
	std::uint32_t lastVtStatusUpdateMs = 0;
	std::uint32_t lastVtSectionUpdateMs = 0;
	bool tcAddressConflictActive = false;
	bool tecuAddressClaimFailed = false;
	std::map<std::uint64_t, ImplementSnapshot> implementSnapshots;
	std::map<std::uint16_t, std::string> lastVtStrings;
};
