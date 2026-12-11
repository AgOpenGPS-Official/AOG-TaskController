/**
 * @author Daan Steenbergen
 * @brief An ISOBUS Task Controller for AgOpenGPS
 * @version 0.1
 * @date 2025-1-20
 *
 * @copyright 2025 Daan Steenbergen
 */

#pragma once

#include "element_hierarchy.hpp"
#include "guidance_track_context.hpp"
#include "isobus/isobus/isobus_data_dictionary.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/isobus/isobus_task_controller_server.hpp"

#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <vector>

constexpr std::uint8_t NUMBER_SECTIONS_PER_CONDENSED_MESSAGE = 16;

enum SectionState : std::uint8_t
{
	OFF = 0, ///< Section is off
	ON = 1, ///< Section is on
	ERROR_SATE = 2, ///< Section is in an error state
	NOT_INSTALLED = 3 ///< Section is not installed
};

/// @brief Track control levels, as the bits an implement sets in DDI 505 for the levels it supports.
/// Only Level 1 is implemented by the TC.
enum class TrackControlLevel : std::uint8_t
{
	None = 0,
	Level1 = 1,
	Level2 = 2,
	Level3 = 4
};

class ClientState
{
public:
	void set_number_of_sections(std::uint8_t number);
	void set_section_setpoint_state(std::uint8_t section, std::uint8_t state);
	void set_section_actual_state(std::uint8_t section, std::uint8_t state);
	std::uint8_t get_number_of_sections() const;
	std::uint8_t get_section_setpoint_state(std::uint8_t section) const;
	std::uint8_t get_section_actual_state(std::uint8_t section) const;
	std::uint16_t get_element_number_for_section(std::uint8_t section) const;
	void set_element_number_for_section(std::uint8_t section, std::uint16_t elementNumber);
	bool try_get_section_for_element(std::uint16_t elementNumber, std::uint8_t &section) const;
	bool is_any_section_setpoint_on() const;
	bool get_setpoint_work_state() const;
	void set_setpoint_work_state(bool state);
	bool get_actual_work_state() const;
	void set_actual_work_state(bool state);
	bool is_section_control_enabled() const;
	void set_section_control_enabled(bool state);
	bool uses_per_element_control() const;
	void set_uses_per_element_control(bool state);
	std::uint16_t get_per_element_setpoint_ddi() const;
	void set_per_element_setpoint_ddi(std::uint16_t ddi);
	isobus::DeviceDescriptorObjectPool &get_pool();
	bool are_measurement_commands_sent() const;
	void mark_measurement_commands_sent();
	/// @brief Schedules the TC's section control state to be applied to this client at the given time.
	void schedule_initial_section_control(std::uint32_t dueMs);
	/// @brief Returns true (once) when the scheduled initial section control state is due.
	bool take_due_initial_section_control(std::uint32_t nowMs);
	std::uint16_t get_element_number_for_ddi(isobus::DataDescriptionIndex ddi) const;
	void set_element_number_for_ddi(isobus::DataDescriptionIndex ddi, std::uint16_t elementNumber);
	bool has_element_number_for_ddi(isobus::DataDescriptionIndex ddi) const;
	bool is_element_or_parent_off(std::uint16_t elementNumber) const; ///< Checks if the element or any of its parents is off
	/// @brief Caches each element's parent from the pool. Call once the pool is deserialized.
	void build_element_hierarchy();
	// Element work state management these act like master / override for actual sections
	void set_element_work_state(std::uint16_t elementNumber, bool isWorking);
	bool try_get_element_work_state(std::uint16_t elementNumber, bool &isWorking) const;

	/// @brief Advances the DDI 507 sequence number if the track or reference line differs from the
	/// last one announced to this client, and remembers the new values.
	/// @returns The sequence number to announce.
	std::uint32_t update_guidance_track_sequence(std::int32_t trackNumber, std::uint32_t referenceLineId);

	// Track control level negotiation. The implement reports the levels it supports in DDI 505,
	// the TC answers by writing the level it wants to use to DDI 506, and the implement's echo of
	// that completes the negotiation.
	int get_supported_track_control_levels() const;
	void set_supported_track_control_levels(int levels);
	bool is_track_control_level_sent() const;
	void set_track_control_level_sent(bool sent);
	bool are_track_control_ddis_mapped() const;
	void mark_track_control_ddis_mapped();
	bool is_track_negotiation_complete() const;
	void set_track_negotiation_complete(bool complete);

private:
	isobus::DeviceDescriptorObjectPool pool; ///< The device descriptor object pool (DDOP) for the TC
	bool areMeasurementCommandsSent = false; ///< Whether or not the measurement commands have been sent
	std::optional<std::uint32_t> initialSectionControlDueMs; ///< When to apply the TC's section control state after connect
	std::map<isobus::DataDescriptionIndex, std::uint16_t> ddiToElementNumber; ///< Mapping of DDI to element number // TODO: better way to do this?

	std::uint8_t numberOfSections;
	std::vector<std::uint8_t> sectionSetpointStates; // 2 bits per section (0 = off, 1 = on, 2 = error, 3 = not installed)
	std::vector<std::uint8_t> sectionActualStates; // 2 bits per section (0 = off, 1 = on, 2 = error, 3 = not installed)
	std::vector<std::uint16_t> sectionToElementNumber; // Maps section index to element number for hierarchy checking
	std::map<std::uint16_t, std::uint8_t> elementToSection; ///< Reverse mapping: element number -> section index
	bool setpointWorkState = false; ///< The overall work state desired (DDI 289)
	bool actualWorkState = false; ///< The overall work state actual
	std::map<std::uint16_t, bool> elementWorkStates; ///< Work state per element (element number -> is working)
	element_hierarchy::ParentMap elementParents; ///< Parent of each element, built once at pool activation
	bool isSectionControlEnabled = false; ///< Stores auto vs manual mode setting
	bool usesPerElementControl = false; ///< Legacy mode: use per-element setpoint instead of condensed
	std::uint16_t perElementSetpointDDI = 0; ///< The DDI to use for per-element setpoints (289 or 141), 0 if not applicable
	std::int32_t lastSentTrackNumber = 0; ///< Last track number announced, for DDI 507 change detection
	std::uint32_t lastSentReferenceLineId = 0; ///< Last reference line ID announced, for DDI 507 change detection
	std::uint32_t guidanceTrackSequenceNumber = 0; ///< Per-client DDI 507 sequence number
	int supportedTrackControlLevels = 0; ///< Raw DDI 505 bitmask from the implement (bit 0 = Level 1, bit 1 = Level 2, bit 2 = Level 3)
	bool trackControlLevelSent = false; ///< Whether DDI 506 has been written
	bool trackNegotiationComplete = false; ///< Whether the implement confirmed the level written to DDI 506
	bool trackControlDdisMapped = false; ///< Whether DDI 505/506/515 were mapped and subscribed to; independent of sections
};

// Create the task controller server object, this will handle all the ISOBUS communication for us
class MyTCServer : public isobus::TaskControllerServer
{
public:
	MyTCServer(std::shared_ptr<isobus::InternalControlFunction> internalControlFunction,
	           isobus::TaskControllerServer::TaskControllerVersion version = isobus::TaskControllerServer::TaskControllerVersion::SecondEditionDraft);
	bool activate_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF, ObjectPoolActivationError &, ObjectPoolErrorCodes &, std::uint16_t &, std::uint16_t &) override;
	bool change_designator(std::shared_ptr<isobus::ControlFunction>, std::uint16_t, const std::vector<std::uint8_t> &) override;
	bool deactivate_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF) override;
	bool delete_device_descriptor_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF, ObjectPoolDeletionErrors &) override;
	bool get_is_stored_device_descriptor_object_pool_by_structure_label(std::shared_ptr<isobus::ControlFunction>, const std::vector<std::uint8_t> &, const std::vector<std::uint8_t> &) override;
	bool get_is_stored_device_descriptor_object_pool_by_localization_label(std::shared_ptr<isobus::ControlFunction>, const std::array<std::uint8_t, 7> &) override;
	bool get_is_enough_memory_available(std::uint32_t) override;
	void identify_task_controller(std::uint8_t) override;
	void on_client_timeout(std::shared_ptr<isobus::ControlFunction> partner) override;
	void on_client_version_received(std::shared_ptr<isobus::ControlFunction> clientControlFunction, std::uint8_t version) override;
	void on_process_data_acknowledge(std::shared_ptr<isobus::ControlFunction> partner, std::uint16_t dataDescriptionIndex, std::uint16_t elementNumber, std::uint8_t errorCodesFromClient, ProcessDataCommands processDataCommand) override;
	bool on_value_command(std::shared_ptr<isobus::ControlFunction> partner,
	                      std::uint16_t dataDescriptionIndex,
	                      std::uint16_t elementNumber,
	                      std::int32_t processDataValue,
	                      std::uint8_t &errorCodes) override;
	bool store_device_descriptor_object_pool(std::shared_ptr<isobus::ControlFunction> partnerCF, const std::vector<std::uint8_t> &binaryPool, bool appendToPool) override;

	/// @brief Most bytes a client may upload without activating; real DDOPs are a few kB.
	static constexpr std::uint32_t MAX_POOL_BYTES = 256 * 1024;

	/// @brief Returns a copy of the client map, so the result stays valid after clientsMutex is released.
	std::map<std::shared_ptr<isobus::ControlFunction>, ClientState> get_clients();
	void request_measurement_commands();
	void update_section_states(std::vector<bool> &sectionStates);
	void update_section_control_enabled(bool enabled);

	/// @brief Flips whether a section is held off regardless of AOG's demand, and resends the setpoints.
	/// @param section 0-based section index; values of 64 and above are ignored
	void toggle_section_forced_off(std::uint8_t section);

	/// @brief Returns the forced-off sections, bit i = section i.
	std::uint64_t get_forced_off_sections() const;

	/// @brief Commands every section off on every client in automatic. Clients in manual are left alone.
	/// @details AOG's next section demand turns sections on again; forced-off sections stay off.
	void turn_all_sections_off();

	/// @brief Sets whether implements are switched to section control when they connect (settings: sectionControlOnConnect).
	/// @details When on, section control starts enabled for implements that connect before AOG asks for a state.
	/// When off, nothing is sent on connect, as before; AOG's SC button still switches every connected client.
	void set_section_control_on_connect(bool enabled);

	/// @brief Sends GNSS quality (DDI 514) to every client that declares that DDI.
	/// @param quality NMEA 2000 GNSS Method: 0=No GNSS, 1=GNSS, 2=DGNSS, 3=Precise, 4=RTK Fixed, 5=RTK Float, 6=Estimated, 7=Manual, 8=Simulated
	void send_gnss_quality(std::uint8_t quality);

	/// @brief Announces the current guidance track (DDI 507-511) and line deviation (DDI 513) to every
	/// client that declares those DDIs. Does nothing while the context is not valid.
	/// @param ctx Current guidance track state from AOG
	/// @param lineDeviationMm Deviation from the guidance line in mm; DDI 513 is not sent without one
	void send_guidance_track_data(const GuidanceTrackContext &ctx, std::optional<std::int32_t> lineDeviationMm);

	/// @brief Writes the track control state (DDI 515) to every client that has finished negotiating
	/// a track control level and declares that DDI.
	/// @param enabled true = automatic, false = manual/off
	void update_track_control_enabled(bool enabled);

	/// @brief Starts watching for clients that talk to us as if connected although we do not know them.
	/// See find_stale_clients(). Call once, after initialize().
	void start_stale_client_detection();

	/// @brief Takes the clients that sent us a Client Task or Value message since the last call.
	/// Call right before update() and pass the result to find_stale_clients() after it. update() then has
	/// processed every message that arrived before these, such as the Working Set Master message a
	/// reconnecting client sends just before its first Client Task.
	std::vector<std::shared_ptr<isobus::ControlFunction>> take_stale_client_candidates();

	/// @brief Returns the candidates that are not one of our active clients. Such a client still believes
	/// it is connected (typically because the TC restarted faster than the client's 6 s TC Status timeout)
	/// and the stack ignores or NACKs it until it reconnects, which it will not do while it keeps seeing
	/// our TC Status. Call from the thread that calls update(), after update().
	std::vector<std::shared_ptr<isobus::ControlFunction>> find_stale_clients(const std::vector<std::shared_ptr<isobus::ControlFunction>> &candidates);

	/// @brief While quiet, nothing is sent to implements: AOG's section demand and SC state are only
	/// recorded, and implements get them when they reconnect. See Application::start_tc_quiet_period().
	void set_quiet(bool quiet);

	/// @brief Drops the stale client candidates collected so far, e.g. ones that arrived while the TC was quiet
	void clear_stale_clients();

	/// @brief Drops the messages the stack queued for update() while the TC is quiet. Processing them after the
	/// quiet period would NACK every Client Task / Value message the disconnecting clients sent meanwhile.
	void discard_queued_messages();

	~MyTCServer() override;

private:
	static void on_process_data_for_stale_check(const isobus::CANMessage &message, void *parentPointer);

	/// @brief Sends every condensed setpoint block and DDI 289, even when unchanged (ISO 11783-10 F.3.5.3 b)
	void send_all_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client);
	/// @brief Maps DDI 505/506/515 to their elements and subscribes to them. Caller must hold clientsMutex.
	void map_track_control_ddis(std::shared_ptr<isobus::ControlFunction> client, ClientState &state);
	void send_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client, std::uint8_t ddiOffset, bool forceWorkState = false);
	void send_section_control_state(std::shared_ptr<isobus::ControlFunction> client, bool enabled);
	/// @brief Sets the local auto/manual flag and commands DDI 160 if the client supports it. Caller must hold clientsMutex.
	void apply_section_control_state(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, bool enabled);
	bool is_section_forced_off(std::uint8_t section) const;
	/// @brief Whether AOG's last section demand is newer than SECTION_DEMAND_TIMEOUT_MS. Caller must hold clientsMutex.
	bool is_section_demand_current() const;
	/// @brief Sends the sections that differ from demand (forced-off sections count as off, missing entries as off). Caller must hold clientsMutex.
	void send_changed_setpoints(const std::vector<bool> &demand);
	bool is_ddi_settable(std::shared_ptr<isobus::ControlFunction> client, std::uint16_t ddi);

	std::map<std::shared_ptr<isobus::ControlFunction>, ClientState> clients;
	std::map<std::shared_ptr<isobus::ControlFunction>, std::deque<std::vector<std::uint8_t>>> uploadedPools;
	bool quiet = false; ///< See set_quiet(). Guarded by clientsMutex
	bool desiredSectionControlEnabled = false; ///< Applied to implements when they connect; follows AOG's ISOBUS SC button. Guarded by clientsMutex
	bool sectionControlOnConnect = false; ///< Whether desiredSectionControlEnabled is applied on connect at all. Guarded by clientsMutex

	static constexpr std::uint32_t SECTION_DEMAND_TIMEOUT_MS = 2000; ///< AOG sends PGN 229 every frame while a field is open
	std::vector<bool> aogSectionDemand; ///< Last section states from AOG (PGN 229). Guarded by clientsMutex
	std::uint32_t lastSectionDemandMs = 0; ///< When AOG's section demand was last received, 0 = never. Guarded by clientsMutex
	std::uint64_t forcedOffSections = 0; ///< Sections held off regardless of demand, bit i = section i. Guarded by clientsMutex

	/// @brief Guards clients, uploadedPools and the section-control fields above.
	///
	/// Today only the main thread takes it: the stack thread only queues TC
	/// messages, and every override above runs inside tcServer->update(), which
	/// Application::update() calls. It stays for a host that calls these methods
	/// from another thread; it does not cover the inherited TaskControllerServer
	/// methods or objects shared through the pools. Recursive because these
	/// methods call each other (update_section_states ->
	/// send_section_setpoint_states). See docs/CONCURRENCY.md.
	mutable std::recursive_mutex clientsMutex;

	/// @brief Sources of Client Task / Value messages to us, collected on the CAN thread and checked
	/// against the active clients in find_stale_clients(). Guarded by staleCandidatesMutex.
	std::vector<std::shared_ptr<isobus::ControlFunction>> staleCandidates;
	std::mutex staleCandidatesMutex;
	bool staleClientDetectionStarted = false;
};
