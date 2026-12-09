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
#include "isobus/isobus/isobus_preferred_addresses.hpp"
#include "isobus/isobus/isobus_speed_distance_messages.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"
#include "isobus/isobus/nmea2000_message_interface.hpp"

#include "distance_counter.hpp"
#include "logging_utils.hpp"
#include "settings.hpp"
#include "task_controller.hpp"
#include "tractor_facilities.hpp"
#include "udp_connections.hpp"
#include "ui_status.hpp"

// git.h defines a non-inline function, so only main.cpp can include it
extern "C" const char *git_Describe();

static constexpr std::uint8_t PREFERRED_TC_ADDRESS = isobus::preferred_addresses::IndustryGroup2::TaskController_MappingComputer;

class Application
{
public:
	Application(std::shared_ptr<isobus::CANHardwarePlugin> canDriver, bool simulate);

	bool initialize();
	bool update();
	void stop();

private:
	struct ImplementDetails
	{
		std::string displayName = "No implement";
		std::uint8_t sections = 0;
		std::int32_t widthMm = 0;
	};

	struct ImplementSnapshot : ImplementDetails
	{
		std::uint8_t deviceClass = 0;
		std::uint8_t address = 0;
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
	void set_tecu_speed(std::int32_t value);

	void setup_vt_client();
	void update_vt_client();
	void process_vt_events();
	void handle_vt_soft_key(std::uint16_t objectID);
	void handle_vt_numeric_value(std::uint16_t objectID, std::uint32_t value);
	void try_start_vt_client();
	void handle_vt_disconnected();
	void log_vt_capabilities_once();
	void sync_vt_config_once();

	void add_event(UiEvent event);
	void update_events();
	void update_mismatch_events(const std::vector<SectionView> &views, ClientState *implement, std::uint64_t implementName);
	/// @brief Collects what compute_ui_status() needs, and feeds the section mismatch timers
	/// @param implement the shown implement, nullptr when none
	/// @param implementName its NAME, the key of workingWithoutDemand
	UiInputs gather_ui_inputs(ClientState *implement, std::uint64_t implementName);
	/// @brief Brings every VT page up to date, then makes sure the right mask is showing
	/// @param full true on the first run after the VT connects
	void update_vt_pages(bool full);
	void update_vt_home(const UiStatus &status, ClientState *implement);
	/// @brief Raises the "AgOpenGPS lost" alarm once per loss and closes it when the condition ends
	void update_vt_alarm(const UiStatus &status);
	void update_vt_sections(const UiStatus &status, ClientState *implement);
	/// @brief Lays out the bars when needed and refreshes their glyphs
	/// @param full true when the layout and every state must be sent again
	void update_vt_bars(const std::vector<SectionView> &views, bool full);
	/// @brief Positions and sizes the bars for the given section count
	/// @param sections the number of sections to lay out, at most 64
	void layout_vt_bars(std::uint8_t sections);
	void update_vt_events();
	void update_vt_devices(ClientState *implement, const std::shared_ptr<isobus::ControlFunction> &implementCF);
	void update_vt_settings();

	/// @brief The senders below send only what differs from the last value the VT accepted, and return true when the VT shows the value.
	/// @param latin1 ISO 8859-1 bytes, cut to the capacity of the VT object
	bool vt_string(std::uint16_t id, const std::string &latin1, std::size_t capacity);
	bool vt_number(std::uint16_t id, std::uint32_t value);
	bool vt_attribute(std::uint16_t id, std::uint8_t aid, std::uint32_t value);
	bool vt_position(std::uint16_t id, std::uint16_t parent, std::int16_t x, std::int16_t y);
	bool vt_size(std::uint16_t id, std::uint16_t w, std::uint16_t h);
	bool vt_shown(std::uint16_t id, bool shown);
	bool vt_active_mask(std::uint16_t mask);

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
	std::vector<std::uint8_t> vtObjectPool;
	bool vtClientStarted = false;
	bool vtConfigSynced = false;
	bool vtWasConnected = false;
	bool vtConnectionWarningLogged = false;
	bool vtCapabilitiesLogged = false;
	/// The VT listeners run on the stack update thread, so they only store the event and main handles it.
	/// Only the latest value of each config object is kept, so a burst of events can't push out a config edit.
	std::mutex vtEventsMutex;
	std::vector<std::uint16_t> pendingVtKeys; ///< Every press is kept, so a navigation key can't push out an All off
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
	std::optional<std::int32_t> lastXteValue; ///< nullopt until AOG sent one
	std::int32_t testSpeedMmPerS = 0; ///< Shown instead of AOG's speed while above 0
	bool simulate; ///< Shows the test speed and section taps on the VT; set before the VT client starts and never changes
	std::uint8_t gnssFixQuality = 0; ///< AOG fix quality (NMEA 2000 GNSS Method): 0=invalid, 1=GPS, 2=DGPS, 3=PPS, 4=RTK Fix, 5=Float, 6=Estimated, 7=Manual, 8=Simulated
	std::uint32_t lastGnssQualityMs = 0; ///< Timestamp of last PGN 0xD6 fix-quality update (0 = never received)
	static constexpr std::uint32_t GNSS_QUALITY_TIMEOUT_MS = 2000; ///< No PGN 0xD6 for this long = fix quality unknown
	DistanceCounter distanceCounter;
	std::uint32_t lastAogPacketMs = 0;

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
	bool tcAddressConflictActive = false;
	bool tecuAddressClaimFailed = false;
	bool tecuClaimFailed = false; ///< Stays set for the VT; tecuAddressClaimFailed is cleared once the banner went out
	std::map<std::uint64_t, ImplementSnapshot> implementSnapshots;

	struct VtSent
	{
		std::map<std::uint16_t, std::string> strings;
		std::map<std::uint16_t, std::uint32_t> numbers;
		std::map<std::uint32_t, std::uint32_t> attributes; ///< Key: id << 8 | attribute id
		std::map<std::uint32_t, std::uint32_t> positions; ///< Key: id << 16 | parent, value: x << 16 | y
		std::map<std::uint16_t, std::uint32_t> sizes; ///< Value: width << 16 | height
		std::map<std::uint16_t, bool> shown;
		std::uint16_t activeMask = 0; ///< 0 = not sent yet
	} vtSent;
	std::uint16_t vtDataMask = 0; ///< The data mask to show when no alarm is up
	std::uint8_t barSections = 0xFF; ///< The section count the bars are laid out for, 0xFF = not laid out
	std::uint16_t barMask = 0; ///< The data mask whose bar was last brought up to date
	std::uint32_t lastBarUpdateMs = 0;
	bool alarmShown = false;
	bool alarmRaisedThisLoss = false;
	SectionMismatchTracker mismatchTracker;
	EventList events;
	bool aogSeen = false;
	std::optional<std::uint32_t> aogLostAtMs; ///< The lastAogPacketMs value when the loss was noticed
	std::uint64_t scImplementName = 0;
	bool scWasOn = false;
	std::uint64_t mismatchImplementName = 0;
	std::vector<SectionView> lastViews;
	std::array<std::uint32_t, MAX_UI_SECTIONS> mismatchSinceMs{};
};
