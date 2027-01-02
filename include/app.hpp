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
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

#include "isobus/hardware_integration/can_hardware_plugin.hpp"
#include "isobus/isobus/isobus_diagnostic_protocol.hpp"
#include "isobus/isobus/isobus_language_command_interface.hpp"
#include "isobus/isobus/isobus_preferred_addresses.hpp"
#include "isobus/isobus/isobus_speed_distance_messages.hpp"
#include "isobus/isobus/isobus_virtual_terminal_client.hpp"
#include "isobus/isobus/nmea2000_message_interface.hpp"

#include "aog_position.hpp"
#include "bus_identity.hpp"
#include "developer_mode.hpp"
#include "distance_counter.hpp"
#include "field_registry.hpp"
#include "guidance_track_context.hpp"
#include "logging_utils.hpp"
#include "nmea2000_position.hpp"
#include "office_import.hpp"
#include "office_tasks.hpp"
#include "section_demand.hpp"
#include "settings.hpp"
#include "task_controller.hpp"
#include "tc_quiet_period.hpp"
#include "tecu_coexistence.hpp"
#include "tractor_facilities.hpp"
#include "udp_connections.hpp"
#include "ui_status.hpp"
#include "vt_command_cache.hpp"
#include "vt_language.hpp"

// git.h defines a non-inline function, so only main.cpp can include it
extern "C" const char *git_Describe();

class Application
{
public:
	explicit Application(std::shared_ptr<isobus::CANHardwarePlugin> canDriver);

	/// @param waitWhileRunning waits that many ms, returns false when the app has to stop
	bool initialize(const std::function<bool(std::uint32_t)> &waitWhileRunning);
	bool update();
	void stop();

private:
	struct ImplementDetails
	{
		std::string displayName = "No implement";
		std::uint8_t sections = 0;
		std::int32_t widthMm = 0;
		std::int32_t defaultWidthMm = 0; ///< DDI 68 of the device element, 0 = not known
	};

	struct ImplementSnapshot : ImplementDetails
	{
		std::uint8_t deviceClass = 0;
		std::uint8_t address = 0;
	};

	/// @brief Keeps the TC off the bus (no TC Status, no TC server update) for TcQuietPeriod::DURATION_MS
	/// @param reason Logged, so the log shows why clients are about to reconnect
	void start_tc_quiet_period(const std::string &reason);
	bool is_tc_quiet(); ///< Also ends an expired quiet period
	void recover_stale_clients(const std::vector<std::shared_ptr<isobus::ControlFunction>> &candidates);

	/// @brief Logs AOG's section demand (PGN 229) when it changed, at most every SectionDemand::LOG_INTERVAL_MS
	void log_section_demand();
	/// @brief Warns about implements working while AOG asks for none of their sections. Call every second.
	void check_section_demand();
	/// @brief Tells the operator once when another TC has our TC number, and once when that ends
	void check_tc_number_conflict();
	/// @brief Lists the interrupted task as an active event while there is one. Call every second.
	void check_interrupted_task();
	/// @brief Says once per visit that the open field has office tasks. Call every second.
	void check_office_tasks();
	/// @returns nothing without a current office file
	std::vector<office_tasks::Offered> offered_office_tasks(const TaskStore &store) const;
	/// @brief Looks for a folder to import and adds an event when one appears. Call every second.
	void check_office_import();

	bool setup_can_hardware(const std::function<bool(std::uint32_t)> &waitWhileRunning);
	bool setup_control_functions();
	void setup_task_controller_server();
	void setup_tecu_interfaces();

	/// Our TECU's place among the Tractor ECUs on the bus (ISO 11783-9 4.4.2.1)
	enum class TecuRole
	{
		None, ///< No TECU (disabled, or it could not claim an address)
		Primary, ///< Function instance 0 at address 0xF0: sends everything
		Secondary ///< Another Tractor ECU is on the bus: we only add what it lacks
	};
	/// @brief Create the TECU control function and start its address claim (does not wait for it)
	void start_tecu_claim(TecuRole role, std::uint8_t functionInstance);
	/// @brief Finishes a pending claim, and once a second checks for other Tractor ECUs:
	/// steps down from primary when one appears, and as a secondary sends only what they lack.
	void update_tecu();
	/// @brief Destroy the TECU interfaces and control function, so it can be claimed again with another NAME
	void teardown_tecu();
	/// @brief Start or stop our TECU messages to match the plan, and advertise them in PGN 65033
	void apply_tecu_plan(const TecuMessagePlan &plan);
	void create_speed_messages_interface(const TecuMessagePlan &plan);
	void setup_udp_connections();
	void set_tecu_speed(std::int32_t value);
	void enter_developer_mode();
	void leave_developer_mode(const std::string &reason);
	/// @brief Gives the TC the developer mode demand, so it counts as current
	void feed_developer_demand();
	void update_developer_mode();

	void setup_vt_client();
	void queue_vt_soft_key(const isobus::VirtualTerminalClient::VTKeyEvent &event);
	void update_vt_client();
	void process_vt_events();
	void handle_vt_soft_key(std::uint16_t objectID);
	void handle_vt_numeric_value(std::uint16_t objectID, std::uint32_t value);
	/// @brief Moves the source of a rate page row to the next choice of the cycle
	/// @param row the row as the operator saw it, 0 to RATE_ROWS_PER_PAGE - 1
	void change_rate_source(std::size_t row);
	/// @brief Finishes the task the page last showed, or keeps it open when it already was finished; logs it and adds an event
	void toggle_shown_task_finished();
	/// @brief Takes in the office file from the import folder, unless a field is open; logs how it went and adds an event
	void import_office_file();
	/// @brief Moves the visit the task list was about
	/// @param link nothing: to no office task
	void pick_office_task(const std::optional<OfficeLink> &link);
	void try_start_vt_client();
	void handle_vt_disconnected();
	void log_vt_capabilities();

	void add_event(UiEvent event);
	void update_events();
	void update_mismatch_events(const std::vector<SectionView> &views, ClientState *implement, std::uint64_t implementName);
	/// @brief Collects what compute_ui_status() needs, and feeds the section mismatch timers
	/// @param implement the shown implement, nullptr when none
	/// @param implementName its NAME
	/// @param otherSectionsOn the sections that report on at the other implements, those with section control on
	UiInputs gather_ui_inputs(ClientState *implement, std::uint64_t implementName, std::uint32_t otherSectionsOn);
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
	/// @brief Draws one row per boom on the Sections page when sectionsBoomRows
	void update_vt_boom_rows(const BoomRowsLayout &layout, const std::vector<SectionView> &views);
	void update_vt_events();
	/// @brief Sends the rows, warning and paging of the rate page, and remembers the rows sent
	void update_vt_rate();
	/// @brief Sends the texts of the task page, and remembers the task they show
	void update_vt_task();
	/// @brief Sends the texts of the task list, and remembers what they show
	void update_vt_task_list();
	/// @param clients the snapshot update_vt_pages() took, which implement points into
	void update_vt_devices(const UiStatus &status, std::map<std::shared_ptr<isobus::ControlFunction>, ClientState> &clients, const ClientState *implement);
	void update_vt_device_details(const std::map<std::shared_ptr<isobus::ControlFunction>, ClientState> &clients);
	void open_device_details(std::size_t row);
	void update_vt_settings();

	void send_hardware_message(const std::string &text, std::uint8_t duration, std::uint8_t color);
	ImplementDetails derive_implement_details(ClientState &state) const;

	static constexpr std::uint8_t HW_MSG_ALERT = 0;
	static constexpr std::uint8_t HW_MSG_INFO = 1;

	bool is_aog_connected() const;
	/// @returns false also when AOG has gone silent, as it may have crashed with the field open
	bool is_field_open() const;

	std::shared_ptr<Settings> settings = std::make_shared<Settings>();
	boost::asio::io_context ioContext = boost::asio::io_context();
	std::shared_ptr<UdpConnections> udpConnections = std::make_shared<UdpConnections>(settings, ioContext);

	std::shared_ptr<isobus::CANHardwarePlugin> canDriver;
	std::shared_ptr<MyTCServer> tcServer;
	std::shared_ptr<isobus::InternalControlFunction> tcCF = nullptr;
	std::shared_ptr<isobus::InternalControlFunction> tecuCF = nullptr;
	std::uint8_t tecuNumberAtStart = 0; ///< The tecuNumber and tecuEnabled settings this run started with
	bool tecuEnabledAtStart = false;
	std::uint8_t tcNumberAtStart = 0; ///< The tcNumber setting this run started with; a later change needs a restart
	std::uint32_t lastTcNumberCheckMs = 0;
	std::unique_ptr<isobus::SpeedMessagesInterface> speedMessagesInterface;
	std::unique_ptr<isobus::NMEA2000MessageInterface> nmea2000MessageInterface;
	std::unique_ptr<TractorFacilities> tractorFacilities;
	/// The last shut-down instance, kept alive for a PGN 65032 callback the stack may still run (see teardown_tecu())
	std::unique_ptr<TractorFacilities> retiredTractorFacilities;
	std::unique_ptr<BusIdentityLogger> busIdentityLogger;
	std::unique_ptr<isobus::DiagnosticProtocol> tecuDiagnostics; ///< Also holds the TECU's functionalities; rebuilt with the TECU
	/// The last shut-down one, kept alive for a callback the stack may still run (see teardown_tecu())
	std::unique_ptr<isobus::DiagnosticProtocol> retiredTecuDiagnostics;
	std::unique_ptr<isobus::DiagnosticProtocol> tcDiagnostics;
	std::shared_ptr<isobus::PartneredControlFunction> partnerVT; ///< The VT we connect to; its language and units are followed also when the VT UI is off
	std::shared_ptr<isobus::VirtualTerminalClient> vtClient;
	std::unique_ptr<VtCommandCache> vtCommands;
	std::vector<std::uint8_t> vtObjectPool;
	bool vtClientStarted = false;
	bool vtWasConnected = false;
	bool vtConnectionWarningLogged = false;
	/// The VT listeners run on the stack update thread, so they only store the event and main handles it.
	/// Only the latest value of each config object is kept, so a burst of events can't push out a config edit.
	std::mutex vtEventsMutex;
	std::vector<std::uint16_t> pendingVtKeys; ///< Every press is kept, so a navigation key can't push out an All off
	struct SettingsKeyEvent
	{
		DeveloperMode::KeyActivation activation;
		std::uint32_t ms;
	};
	std::vector<SettingsKeyEvent> pendingSettingsKey; ///< Timestamped in the listener, so a late main loop can't stretch a hold
	std::map<std::uint16_t, std::uint32_t> pendingVtValues; ///< Latest value per config object
	std::uint8_t nmea2000SequenceIdentifier = 0;
	std::uint32_t lastJ1939SpeedTransmit = 0;

	TcQuietPeriod tcQuiet;
	std::int32_t lastSpeedValue = 0;
	std::optional<std::int32_t> lastXteValue; ///< nullopt until AOG sent one
	DeveloperMode developerMode;
	std::int32_t aogSpeedMmPerS = 0; ///< AOG's last speed, also while developer mode ignores it
	bool aogSectionControlOn = false; ///< What AOG last asked for, restored when developer mode ends
	bool interruptedListed = false; ///< The interrupted task is an active event
	OfficeImport officeImport;
	bool officeFolderReady = false; ///< There is a folder to import
	std::string officeImportResult; ///< How the last import went, until a folder comes or goes
	std::string developerRefusal; ///< Shown as the Settings hint, empty: none
	std::uint32_t lastDeveloperFeedMs = 0;
	std::uint8_t gnssFixQuality = 0; ///< AOG fix quality (NMEA 2000 GNSS Method): 0=invalid, 1=GPS, 2=DGPS, 3=PPS, 4=RTK Fix, 5=Float, 6=Estimated, 7=Manual, 8=Simulated
	std::uint32_t lastGnssQualityMs = 0; ///< Timestamp of last PGN 0xD6 fix-quality update (0 = never received)
	static constexpr std::uint32_t GNSS_QUALITY_TIMEOUT_MS = 2000; ///< No PGN 0xD6 for this long = fix quality unknown
	/// @brief The fix quality to tell implements, see update() for what a missing PGN 0xD6 means
	std::uint8_t current_gnss_quality() const;
	/// @brief The last position from one kind of message, however old
	struct ReceivedPosition
	{
		std::optional<AogPosition> position;
		std::uint32_t receivedMs = 0;
		bool is_current() const;
	};
	ReceivedPosition correctedPosition; ///< PGN 0x64
	ReceivedPosition receiverPosition; ///< PGN 0xD6
	const ReceivedPosition *loggedPositionSource = nullptr; ///< The one the log named last
	static constexpr std::uint32_t AOG_POSITION_TIMEOUT_MS = 2000; ///< No message for this long = no position from it
	/// @brief Keeps a position that arrived, and logs when the TC starts to use the other message
	void on_position_received(ReceivedPosition &source, const AogPosition &position);
	/// @returns Where the position comes from: the corrected one (PGN 0x64) while it arrives, else the receiver's own (PGN 0xD6), else null
	const ReceivedPosition *current_position_source() const;
	/// @returns The position to use, nothing when there is none or it is too old
	std::optional<AogPosition> current_aog_position() const;
	/// When another device last sent its position, set on the stack update thread. Starts as the time we began to
	/// listen, so a receiver already on the bus is heard before we send
	std::atomic<std::uint32_t> lastOtherPositionMs{ 0 };
	static constexpr std::uint32_t OTHER_POSITION_TIMEOUT_MS = 5000; ///< PGN 129029 comes once a second
	bool sendingPosition = false;
	std::uint8_t positionSequenceIdentifier = 0;
	/// @brief Puts AOG's position in the NMEA 2000 messages, and turns them off while there is none or another device sends its own
	void update_nmea2000_position();
	static constexpr std::uint32_t AOG_CONNECTION_TIMEOUT_MS = 3000; ///< No AOG packet for this long = disconnected

	// Guidance track context — real data from AOG PGN 0xF4, as AOG reported it: the reference line ID is
	// AOG's own, scoped to the open field only when it is sent (see scoped_track_context()).
	GuidanceTrackProvider trackProvider;
	GuidanceTrackContext currentTrackContext;
	bool aogWasConnectedForTrack = false; ///< Edge-detection for AOG connect/disconnect transitions
	/// @brief currentTrackContext with the open field's index folded into the upper 16 bits of DDI 508,
	/// invalid while no field is open
	GuidanceTrackContext scoped_track_context() const;
	/// AOG's last line deviation in mm (DDI 513 via PGN 0xF2), unset when AOG has no distance to the line.
	/// AOG sends it only on change, so the last value stays current while AOG is connected.
	std::optional<std::int32_t> lineDeviationMm;

	// Field identity — from AOG PGN 0xF3. Folded into the upper 16 bits of DDI 508
	// (see the PGN 0xF4 handling in setup_udp_connections()) so a track's guidance reference
	// line ID is unique across fields, not just within whichever field AOG currently has open.
	FieldRegistry fieldRegistry;
	std::string openFieldName; ///< Last field name AOG reported, empty while no field is open
	std::uint16_t currentFieldIndex = 0;

	DistanceCounter distanceCounter;
	std::uint32_t lastAogPacketMs = 0;
	static constexpr std::uint8_t RATE_CONTROLLER_SOURCE = 0x70; ///< AgIO-framing source of RateController's 0xF2 / 0xF4 (AOG's own 0xF4 comes from 0x7F)
	std::optional<udp::endpoint> rateControllerEndpoint; ///< Where RateController's channel info (PGN 0xF4) came from: actuals (0xF5) go back there
	std::uint32_t lastRateActualsMs = 0; ///< When PGN 0xF5 was last sent
	/// Byte 4 (counted from 0) of the VT's Language Command (mass bits 0-1, volume 2-3, area 4-5, distance 6-7),
	/// 0xFF = no setup heard from a VT yet; sent to RateController in 0xF5 byte 28 so its units follow the VT
	std::uint8_t vtUnits = 0xFF;
	std::uint8_t vtUnitsLogged = 0xFF;
	bool vtLanguageKnown = false; ///< The connected VT sent its setup
	std::uint32_t lastVtLanguageRequestMs = 0;
	std::uint8_t vtLanguageRequests = 0; ///< Requests sent while the VT's Language Command isn't known, counted to 10
	static void on_control_function_state(std::shared_ptr<isobus::ControlFunction> controlFunction, isobus::ControlFunctionState state);
	static inline std::array<std::uint64_t, 256> claimedNames{}; ///< By address, from the claims handed out so far; CAN thread only
	static void on_address_claim(const isobus::CANMessage &message, void *parent);
	static void on_language_command(const isobus::CANMessage &message, void *parent);
	static void on_tractor_speed(const isobus::CANMessage &message, void *parent);
	void update_vt_language();
	void take_vt_language(std::uint64_t message);
	void hand_over_language(const LanguageSetup &setup, bool report);
	void apply_language(); ///< On the CAN thread, which also answers requests, so no answer has half of a setup
	LanguageSetup stored_language() const;
	std::optional<isobus::LanguageCommandInterface> tcLanguageInterface; ///< Answers requests for our setup, in place of the server's own
	// Between main and the CAN thread, guarded by languageMutex. Static: the stack's control function state callback has no parent pointer
	static inline std::mutex languageMutex;
	static inline std::uint64_t receivedVtLanguage = 0; ///< The VT's last Language Command with a setup, 0 = none; for main
	static inline bool vtCameOnline = false; ///< For main
	static inline std::optional<LanguageSetup> languageToApply; ///< For the CAN thread
	static inline bool reportLanguage = false; ///< Send languageToApply on the bus too; a VT that comes online clears it
	std::uint32_t lastRateControllerMs = 0; ///< When RateController's channel info (PGN 0xF4) last came
	static constexpr std::uint32_t RATE_CONTROLLER_TIMEOUT_MS = 5000; ///< No 0xF4 for this long (RC sends it every 2 s): RC closed, no more 0xF5

	/// @brief Sends each rate channel's actual rate and total to RateController (PGN 0xF5), once a second
	void send_rate_actuals();

	/// @brief Sends the implement list to RateController (PGN 0xF6, one message per rate element): at once when it
	/// changed, else every IMPLEMENT_LIST_RESEND_MS
	void send_implement_list();
	/// @brief With the automatic TC number, picks another one for the next start when a TC with ours comes on the bus
	void check_automatic_tc_number();
	void remember_tc_address(); ///< Saves the address when the TC got a new one
	void remember_automatic_tc_number(std::uint8_t number);
	/// @brief RateController's rate source choice for an element (PGN 0xF7)
	void on_rate_assignment(std::span<const std::uint8_t> data);
	std::vector<std::vector<std::uint8_t>> implementRows; ///< The list last sent, each row from byte 4 on
	std::uint16_t implementListGeneration = 0; ///< Changes whenever a row's content changes
	std::uint32_t lastImplementListSentMs = 0;
	std::uint32_t lastImplementListCheckMs = 0; ///< 0 = check at the next update (set after a 0xF7)
	bool implementListSent = false; ///< The current list has gone to this RC at least once
	static constexpr std::uint32_t IMPLEMENT_LIST_CHECK_MS = 250;
	static constexpr std::uint32_t IMPLEMENT_LIST_RESEND_MS = 2000;
	static constexpr std::size_t IMPLEMENT_TEXT_MAX = 32; ///< Designator and implement name, bytes

	bool tractorFacilitiesSentOnPowerUp = false;

	static constexpr std::uint32_t TECU_CLAIM_TIMEOUT_MS = 5000;
	static constexpr std::uint32_t TECU_CHECK_INTERVAL_MS = 1000;
	/// As a secondary, send nothing until the other TECUs answered PGN 65033, or this long has passed
	static constexpr std::uint32_t TECU_PLAN_SETTLE_MS = 2500;
	/// ...but always watch the bus at least this long, for messages they send without advertising
	static constexpr std::uint32_t TECU_PLAN_MIN_SETTLE_MS = 1000;
	static constexpr std::uint8_t SECONDARY_TECU_PREFERRED_ADDRESS = 0x80; ///< Arbitrary range; never 0xF0
	static constexpr std::uint8_t ALL_FUNCTION_INSTANCES = 31; ///< Highest NAME function instance (5 bits)
	isobus::NAME tecuNameTemplate{ 0 }; ///< Our NAME fields, set in setup_control_functions()
	OtherTecuMonitor otherTecus;
	TecuRole tecuRole = TecuRole::None;
	std::uint8_t tecuFunctionInstance = 0;
	std::uint32_t tecuClaimStartedMs = 0;
	std::uint32_t tecuClaimedMs = 0; ///< 0 while the claim is pending
	bool tecuInterfacesReady = false;
	std::uint32_t tecuInterfacesReadyMs = 0;
	std::uint32_t lastTecuCheckMs = 0;
	bool tecuPlanSettled = false;
	TecuMessagePlan tecuPlan; ///< What our TECU sends now
	std::set<std::uint8_t> knownOtherTecuAddresses; ///< To log other TECUs appearing and leaving

	/// @brief AOG opened a field: switch section control on, as if AOG's SC button was pressed (if enabled in settings)
	/// @param how What showed the field opening, for the log
	void on_aog_field_opened(const std::string &how);
	/// The field name (PGN 0xF3) and PGN 229 resuming both report one field opening; act on it once
	static constexpr std::uint32_t FIELD_OPEN_DEDUPLICATE_MS = 5000;
	std::uint32_t lastFieldOpenAppliedMs = 0; ///< When on_aog_field_opened() last switched section control on, 0 = never
	/// Set once AOG sent a field name (PGN 0xF3). From then on only a new field name counts as a field opening:
	/// a gap in PGN 229 (AOG stalling, lost UDP packets) must not override the operator switching section control off.
	bool aogSendsFieldName = false;

	SectionDemand sectionDemand;
	std::uint32_t vtDisconnectedSinceMs = 0;
	std::uint32_t lastVtStatusUpdateMs = 0;
	std::uint64_t tcNumberConflict = 0; ///< NAME of the other TC with our TC number, 0 = none
	bool tecuAddressClaimFailed = false;
	bool tecuClaimFailed = false; ///< Stays set for the VT until a later claim succeeds; tecuAddressClaimFailed is cleared once the banner went out
	std::map<std::uint64_t, ImplementSnapshot> implementSnapshots;
	std::uint16_t vtDataMask = 0; ///< The data mask to show when no alarm is up
	struct ShownDevice
	{
		std::optional<std::uint8_t> address;
		std::string name; ///< UTF-8
		std::string info; ///< UTF-8
	};
	std::vector<ShownDevice> devicesShown; ///< The rows on the Devices page now
	std::uint64_t detailsName = 0; ///< NAME of the device on the details page: its address can change
	std::string detailsTitle, detailsInfo;
	std::size_t detailsPage = 0; ///< Wraps around
	std::size_t devicesPage = 0; ///< The Devices page shown, wraps around
	std::uint64_t sectionsImplement = 0; ///< NAME of the implement the Sections page and Home show, 0 until one with sections connects
	std::uint64_t pickedImplement = 0; ///< NAME of the implement to go back to when it was away: the one turned to, or the first that connected
	std::vector<std::uint64_t> sectionsPages; ///< NAMEs of the implements with sections, in page order, as last shown
	bool sectionsBoomRows = false; ///< The Sections page shows one row per boom instead of the single bar
	bool barBoomRows = false; ///< sectionsBoomRows when the bars were last laid out
	std::uint8_t barSections = 0xFF; ///< The section count the bars are laid out for, 0xFF = not laid out
	bool barDeveloper = false; ///< Whether the bars are laid out for developer mode
	std::uint16_t barMask = 0; ///< The data mask whose bar was last brought up to date
	std::uint32_t lastBarUpdateMs = 0;
	bool alarmShown = false;
	bool alarmRaisedThisLoss = false;
	std::size_t ratePage = 0;
	std::vector<RateAssignmentRow> rateShown; ///< The rows as last sent, so a press acts on the row the operator saw
	RateAssignmentRow ratePressed; ///< The row whose hint the operator asked for, ddi 0 when none
	std::string rateRefusal; ///< Why the last source change was refused, empty when it wasn't
	std::uint32_t rateRefusedMs = 0;
	std::size_t taskPage = 0; ///< The Task page shown
	std::optional<ShownTask> taskShown; ///< As last sent, so the button acts on the task the operator saw
	bool taskShownFinished = false;
	std::string taskShownField; ///< UTF-8
	std::size_t taskListPage = 0;
	std::optional<Visit> taskListVisit; ///< The visit the task list was about as last sent, so a press moves the one the operator saw
	std::vector<OfficeLink> taskListShown; ///< Its rows as last sent
	std::uint32_t taskListChangedMs = 0; ///< When the visit or a row last changed
	std::size_t officeTasksToPick = 0; ///< Of the open field, until the operator picks one or "No office task"
	std::string officeAskedStart; ///< Start of the visit the event asked about: unlike its position, it stays the same when the visit moves
	std::string officeAnsweredStart; ///< Start of the visit the operator picked for
	SectionMismatchTracker mismatchTracker;
	EventList events;
	bool aogSeen = false;
	std::string eventIgnoredSender;
	std::optional<std::string> eventPcAddress;
	std::optional<std::uint32_t> aogLostAtMs; ///< The lastAogPacketMs value when the loss was noticed
	std::uint64_t scImplementName = 0;
	bool scWasOn = false;
	std::uint64_t mismatchImplementName = 0;
	std::vector<SectionView> lastViews;
	std::array<std::uint32_t, MAX_UI_SECTIONS> mismatchSinceMs{};
};
