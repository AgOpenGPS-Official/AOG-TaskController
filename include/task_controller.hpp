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
#include "section_layout.hpp"
#include "task_totals.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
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

/// @brief A rate element's prescription state (see PROTOCOL.md "Channel states, per element")
enum class RxState : std::uint8_t
{
	Off = 0, ///< No RC rate: VR off or the channel not in use; the implement uses its own rate
	Starting = 1, ///< 287 = 1, 158 = 1 and the setpoint sent; waiting for the implement to report 158 = 1
	Active = 2, ///< The implement takes RC's rate (158 = 1, or the element has no 158)
	Refused = 3, ///< The implement turned 158 off, refused it, reports an error, or never replied; only "Ask again" restarts it
	Fallback = 4, ///< Nothing from RC for RATE_TIMEOUT_MS: its default rate (287 = 2), else handed back (158 = 0)
	Default = 5, ///< RC's OffMap command (0xF2 [158][2], an RC value, not ISO 158 = 2): 158 kept at 1, the live default rate with 287 = 2
	Blocked = 6, ///< Wants the implement's own rate, but another element holds their shared 158 at 1: its default rate, else the last rate
	NotReleased = 7 ///< The implement answered 1 or 2 to the 158 = 0 for it: rate as Blocked; ends with a later 0 or 3 from the implement
};

/// @brief How a rate element picks its rate source (the operator's choice, from a VT page or RateController)
enum class RateAssignMode : std::uint8_t
{
	Auto = 0, ///< The only in-use source of the element's type; none when there are zero or two or more
	Source = 1, ///< The source the operator chose, while it is in use and of the element's type
	None = 2 ///< No source: the implement uses its own rate
};

/// @brief Why an element on Auto has no source although sources are in use (Auto never puts two elements of one type
/// on one source, on any connected implement), or will lose the one it keeps while its implement is applying
enum class AutoBlock : std::uint8_t
{
	None = 0, ///< Not blocked: resolved, or no in-use source of its type
	SeveralSources = 1, ///< Two or more in-use sources of its type: the operator chooses
	SameTypeAuto = 2, ///< Another element of its type, on any implement, is on Auto too: the operator chooses
	SourceTaken = 3, ///< The only source of its type is the chosen source of another element
	Settling = 4 ///< RateController has just started or come back: not matched until its channels are known
};

/// @brief A rate source a page can offer (today RateController's products)
struct RateSourceInfo
{
	std::uint8_t id = 0; ///< 1 to MyTCServer::MAX_RATE_CHANNELS
	std::string name; ///< As the source names it
	std::uint16_t ddi = 0; ///< Its rate DDI (1, 6 or 11), 0 = not in use
	bool hasSetpoint = false; ///< A setpoint is flowing (VR on, not lost)
	std::int32_t setpoint = 0; ///< Last setpoint, raw in ddi's unit
};

/// @brief One implement rate element as a rate source page shows it. The texts are for the operator and name no
/// particular rate source or make, so any page shows the same words.
struct RateAssignmentRow
{
	std::uint64_t clientName = 0; ///< The implement's NAME
	std::uint8_t clientIndex = 0; ///< 1-based position among connected implements
	std::uint16_t elementNumber = 0;
	std::uint16_t ddi = 0;
	std::string designator;
	std::string label; ///< The designator, with "(n)" for the implement when more than one is connected
	RateAssignMode mode = RateAssignMode::Auto;
	std::uint8_t source = 0; ///< The chosen source when mode is Source
	std::uint8_t resolved = 0; ///< The source driving it now, 0 = none
	std::uint8_t autoCandidates = 0; ///< In-use sources of its type (Auto picks one only when this is 1)
	AutoBlock autoBlock = AutoBlock::None; ///< On Auto with no source: why. With resolved != 0: the source is kept only while applying
	std::string takenBy; ///< SourceTaken: the label of the element that has the source
	RxState rxState = RxState::Off;
	bool noReply = false; ///< Refused because its 158 got no reply
	bool rxError = false; ///< Refused with 158 = 2 (error) from the implement
	bool heldRate = false; ///< Blocked or NotReleased without a default rate: the implement holds the last rate
	bool notInstalled = false; ///< Its 158 reports 3: the product is disabled on the implement
	bool applying = false; ///< Its implement has a section or its work state on: a change of source is refused
	bool canAskAgain = false; ///< Refused or no reply, with a rate to ask for: ask_again() acts on it
	std::string now; ///< What it is on, e.g. "Map 120 kg/ha", "Default 100 kg/ha", "Own rate", "Refused", "--"
	std::string hint; ///< What happened and what to do, prefixed with the label; also the setup problems "<label>: Source n not available", "<label>: choose a source" and "<label>: Source n already feeds <label>"; empty in normal states
};

/// @brief Everything a rate source page needs, copied under the clients lock
struct RateAssignmentSnapshot
{
	std::uint32_t generation = 0; ///< Changes whenever a source or row changes: redraw only then
	std::vector<RateSourceInfo> sources; ///< Every source slot, in use or not
	std::vector<RateAssignmentRow> rows;
	std::string warning; ///< The first that applies: a row's hint, "Source n not available", "choose a source", "No implement rate elements"; empty = none
};

/// @brief Result of an operator's assignment change
enum class RateAssignResult : std::uint8_t
{
	Done = 0,
	Unchanged = 1,
	Applying = 2, ///< Refused: the implement is applying (a section or its work state on)
	NotFound = 3 ///< The implement or element is gone, or the choice is not valid
};

/// @brief One DDI 158 on the implement, shared by every rate element under it (often one per bin, or one on the boom for
/// several bins). The 158 command, its confirm and the reported value belong here, not to the elements.
struct RxGroup
{
	std::int8_t commanded = -1; ///< 158 last commanded: 1 on, 0 off, -1 never
	bool confirming = false; ///< Waiting for the implement to confirm commanded
	std::uint32_t commandMs = 0; ///< When commanded was last sent
	bool asked = false; ///< 158 requested since the last command
	std::uint32_t askedMs = 0; ///< When it was requested
	std::uint8_t tries = 0; ///< Commands sent for this request (RX_TRIES without a reply = no reply)
	bool noReply = false; ///< No reply after the resends; cleared when 158 is reported or a new command goes out
	std::int32_t reported = -1; ///< 158 as the implement last reported it, -1 = never
	std::uint32_t reportedMs = 0; ///< When, 0 = never
};

/// @brief One DDI 287 on the implement, shared by every rate element under it
struct SourceGroup
{
	std::int8_t sent = -1; ///< 287 last sent: 1 TC rate, 2 Prescription Default, -1 never
};

/// @brief A measurement subscription or request for a rate element's 158 / 287 / 288 / default, sent once RateController is heard
struct RateSubscription
{
	std::uint16_t ddi;
	std::uint16_t element;
	std::uint8_t kind; ///< 0 on change, 1 every second, 2 one request
};

/// @brief An implement element that takes a rate setpoint, and the rate channel that drives it
struct RateElement
{
	std::uint16_t ddi; ///< Settable rate DDI: 1 volume, 6 mass or 11 count per area
	std::uint16_t elementNumber; ///< The element the DDI belongs to
	std::uint8_t channel; ///< Rate channel (1 = RateController product 1), 0 = not matched to a channel
	std::string designator; ///< The element's DDOP designator, for the log
	std::uint16_t actualDdi = 0; ///< Its actual rate DDI (2, 7 or 12) when the DDOP declares it, else 0
	std::uint16_t totalDdi = 0; ///< An application total of the same kind (80/81/82/351/352) on it or a parent, else 0
	std::uint16_t totalElement = 0; ///< The element the total belongs to (may be a parent, shared by several rate elements)
	std::int32_t actualValue = 0; ///< Last actual rate from the implement, raw
	std::uint32_t actualMs = 0; ///< When it arrived, 0 = never
	std::int32_t totalValue = 0; ///< Last total from the implement, raw
	std::uint32_t totalMs = 0; ///< When it arrived, 0 = never
	bool pollActual = false; ///< The implement offers no time-interval or on-change trigger: request it every second
	bool pollTotal = false; ///< As pollActual, for the total
	bool actualOnChange = false; ///< The actual is reported on change only: a steady value isn't resent, so it doesn't age
	bool totalOnChange = false; ///< As actualOnChange, for the total

	// working width and area (see PROTOCOL.md "Width and area"), each on the element or its nearest parent
	bool hasWidth = false; ///< DDI 67 is declared on the element or a parent
	std::uint16_t widthElement = 0; ///< The element with DDI 67 Actual Working Width
	std::int32_t widthValue = 0; ///< Last DDI 67, mm
	std::uint32_t widthMs = 0; ///< When it arrived, 0 = never
	bool pollWidth = false; ///< As pollActual, for DDI 67
	bool hasArea = false; ///< DDI 116 is declared on the element or a parent
	std::uint16_t areaElement = 0; ///< The element with DDI 116 Total Area
	std::int32_t areaValue = 0; ///< Last DDI 116, m2
	std::uint32_t areaMs = 0; ///< When it arrived, 0 = never
	bool pollArea = false; ///< As pollActual, for DDI 116

	// prescription control: each DDI on the element or its nearest parent that has it
	bool has158 = false; ///< DDI 158 Prescription Control State is declared
	std::uint16_t rxElement = 0; ///< The element that has 158
	bool has287 = false; ///< DDI 287 Setpoint Prescription Mode is declared and settable
	std::uint16_t sourceElement = 0; ///< The element that has 287
	bool has288 = false; ///< DDI 288 Actual Prescription Mode is declared
	std::uint16_t modeElement = 0; ///< The element that has 288
	bool hasDefault = false; ///< The default rate (DDI 3 / 8 / 13) is known
	std::int32_t defaultRate = 0; ///< In the rate DDI's unit
	std::uint16_t defaultElement = 0; ///< The element of a default rate held as process data (requested), when liveDefault
	bool liveDefault = false; ///< The default rate is process data the TC asked for (element 0 is a valid element, so not defaultElement != 0)
	std::uint32_t defaultFirstAskMs = 0; ///< When the TC first asked for the live default, 0 = not yet: asked again until it arrives
	std::uint32_t defaultAskMs = 0; ///< When the TC last asked for it (every 1 s for 10 s, then every 10 s)

	// how the implement presents its rate (the setpoint's DVP), for RateController's units
	float dvpScale = 0.0f; ///< Shown value = raw x this; 0 = no DVP
	std::string dvpText; ///< The DVP's unit text (e.g. "US Gal/ac"), at most 32 characters; empty = no DVP

	RxState rxState = RxState::Off;
	std::int32_t modeReported = 0; ///< 288 as last reported, 0 = unknown
	std::uint8_t rxWanted = 0; ///< What this element wants: 1 the TC's rate, 0 the implement's own rate (its 158 group decides what is sent)
	bool heldRate = false; ///< Blocked or NotReleased without a default rate: the implement holds the last rate
	bool no158Last = false; ///< No 158 and no default rate, handed back or RC lost: no setpoint sent, the implement keeps the last rate

	// rate source assignment, stored per implement in <NAME>/rate_assignments.json
	RateAssignMode assignMode = RateAssignMode::Auto;
	std::uint8_t assignSource = 0; ///< The chosen source when assignMode is Source
	bool autoHeld = false; ///< On Auto, keeping its channel only because its implement is applying: matched again once it stops
};

/// @brief What one rate channel's elements report, for RateController (PGN 0xF5)
struct RateChannelActuals
{
	std::uint8_t channel = 0; ///< 1 to 5
	std::uint16_t actualDdi = 0; ///< 2, 7 or 12
	std::int32_t rate = 0; ///< Mean of the elements' actual rates, raw in actualDdi's unit
	std::uint16_t totalDdi = 0; ///< 351 (mL), 352 (g) or 82 (count); 0 = no total
	std::int32_t total = 0; ///< Sum of the elements' totals (a parent's total counted once), in totalDdi's unit
	std::uint8_t elements = 0; ///< Elements matched to the channel
	std::uint8_t flags = 0; ///< bit 0 rate valid, bit 1 total valid, bits 2-3 158 as reported, bit 4 has 158, bit 5 no reply
	std::uint8_t mode = 0; ///< 288 as the first element with it reports it, 0 = unknown / not present
	std::int32_t widthMm = 0; ///< Working width of the channel's implements, mm (flags bit 6)
	std::int32_t areaM2 = 0; ///< Area of the channel's implements, m2 (flags bit 7)
	std::int32_t defaultRate = -1; ///< The first element's default rate (DDI 3 / 8 / 13: what it applies without the TC's rate), raw in the setpoint DDI's unit; -1 = not known
	float dvpScale = 0.0f; ///< The first element's rate DVP scale (shown = raw x scale), 0 = none
	std::string dvpText; ///< Its unit text, at most 32 characters; empty = none
	std::uint8_t states = 0; ///< RateChannelState bits: at least one of the channel's elements is in that case
};

/// @brief Bits of RateChannelActuals::states (PGN 0xF5, the byte after the DVP text)
namespace RateChannelState
{
	constexpr std::uint8_t Blocked = 0x01; ///< Wants its own rate, but another element holds their shared 158 at 1
	constexpr std::uint8_t NotReleased = 0x02; ///< The implement answered 1 or 2 to its 158 = 0
	constexpr std::uint8_t HeldRate = 0x04; ///< A Blocked or NotReleased element has no default rate and holds the last rate
	constexpr std::uint8_t No158LastRate = 0x08; ///< An element without 158 or a default rate keeps the TC's last rate
	// 0x10 was ShareKept (shares removed): not sent
	constexpr std::uint8_t Confirming = 0x20; ///< A 158 command is waiting for its answer
} // namespace RateChannelState

/// @brief One geometry message for a client: a request value command, or a change threshold measurement command
struct GeometryCommand
{
	std::uint16_t ddi = 0;
	std::uint16_t element = 0;
	bool changeThreshold = false; ///< A measurement command (answered by PDACK) rather than a request (answered by a value)
	bool operator==(const GeometryCommand &other) const
	{
		return ddi == other.ddi && element == other.element && changeThreshold == other.changeThreshold;
	}
};

/// @brief What to do with a client's geometry messages now, see ClientState::next_geometry_command()
struct GeometryStep
{
	std::optional<GeometryCommand> send; ///< The message to send now, if any
	bool retry = false; ///< The message sent is the one that had no answer
	std::optional<GeometryCommand> abandoned; ///< The message that had no answer after its last try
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
	/// @brief The element that reported the section's state (Actual Condensed Work State), for a section the DDOP
	/// gave no element of its own. A section element from the DDOP stays: per-element setpoints (DDI 141) go to it,
	/// and its parents, the reporting element among them, are what is_element_or_parent_off() walks.
	void note_section_reported_by(std::uint8_t section, std::uint16_t elementNumber);
	bool try_get_section_for_element(std::uint16_t elementNumber, std::uint8_t &section) const;
	bool is_any_section_setpoint_on() const;
	/// @brief Records the DDI 289 value for one boom. True if it differs from the last one recorded (or none was).
	bool update_owner_setpoint_work_state(std::uint16_t elementNumber, bool on);
	/// @brief A section reports on, or the implement's actual work state is on: a change of rate source is refused
	bool is_applying() const;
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
	/// @brief Queues a geometry message, sent by next_geometry_command() one at a time
	void queue_geometry_command(const GeometryCommand &command);
	/// @brief Queues every change threshold again, except those still waiting in the queue. An implement stops all its
	/// measurements when the task totals active bit changes.
	void requeue_geometry_change_thresholds();
	/// @brief Paces the geometry messages as ISO 11783-10 6.8 b) and c) ask: the next request or measurement command
	/// goes to a client only after it answered the previous one. A client answers within 200 ms; one without an answer
	/// after T3 (1.25 s, ISO 11783-3 5.12.2) is asked again, three times in all. A measurement command is not
	/// repeated: version 3 clients acknowledge only refusals, so silence there means it was taken.
	/// @param[in] nowMs The current time
	/// @returns The message to send now, if any, and the one given up on
	GeometryStep next_geometry_command(std::uint32_t nowMs);
	/// @brief Counts an answer for (DDI, element): a value, or a PDACK (a refusal, or a measurement command taken).
	/// It frees the way for the next geometry message when it answers the one in flight.
	/// @returns True when (DDI, element) was a request still waiting for its answer
	bool on_geometry_answer(std::uint16_t ddi, std::uint16_t element);
	/// @returns The number of geometry requests not answered yet, queued or in flight
	std::size_t get_unanswered_geometry_requests() const;
	/// @brief Stores a geometry value (DDI 67-70, 134-136, 157) the implement answered or reported
	/// @returns The value it had before, if any
	std::optional<std::int32_t> set_geometry_value(std::uint16_t ddi, std::uint16_t element, std::int32_t value);
	std::optional<std::int32_t> get_geometry_value(std::uint16_t ddi, std::uint16_t element) const;

	/// @brief Whether the geometry values asked after connect have all come, or have had 2 seconds to come
	/// @param[in] nowMs The current time
	/// @returns True when the widths known now are the ones to report
	bool is_geometry_settled(std::uint32_t nowMs) const;
	/// @brief Sets a section's width from its requested DDI 67, unless the DDOP gave it one
	void apply_requested_section_width(std::uint8_t section, std::int32_t widthMm);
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
	/// @brief Each element's parent element, built at activation (element_hierarchy::any_in_chain walks it)
	const element_hierarchy::ParentMap &get_element_parents() const;
	// Element work state management these act like master / override for actual sections
	void set_element_work_state(std::uint16_t elementNumber, bool isWorking);
	bool try_get_element_work_state(std::uint16_t elementNumber, bool &isWorking) const;
	void clear_rate_elements();
	const std::vector<RateElement> &get_rate_elements() const;
	std::vector<RateElement> &get_rate_elements_mutable();
	/// @brief The implement's DDI 158 groups by the element that has the 158 (cleared with the rate elements)
	std::map<std::uint16_t, RxGroup> &get_rx_groups();
	/// @brief The implement's DDI 287 groups by the element that has the 287 (cleared with the rate elements)
	std::map<std::uint16_t, SourceGroup> &get_source_groups();
	/// @brief Subscriptions found with the rate elements, waiting for RateController: none are sent without it (cleared with the rate elements).
	/// The measurements stay after sending, to be sent again; the one-time requests are removed.
	std::vector<RateSubscription> &get_rate_subscriptions();
	/// @brief The section and track control measurements sent to the implement, sent again when the task totals active bit changes
	std::vector<RateSubscription> &get_measurement_subscriptions();
	/// @brief Stored rate source choices (JSON text) for elements the pool doesn't have now: written back with every save, so
	/// a tank removed and added later comes back with its choice, not Auto (cleared with the rate elements)
	std::vector<std::string> storedAbsentAssignments;
	/// @brief The rate elements' subscriptions have been sent (RateController was heard)
	bool rateSubscribed = false;
	/// @brief Every rate element's match was reported to AOG once RateController's channels were known
	bool rateReported = false;
	/// @brief Stores an actual rate or total the implement reported for one of the rate elements
	void store_rate_value(std::uint16_t elementNumber, std::uint16_t ddi, std::int32_t value, std::uint32_t nowMs);
	/// @brief A section's width from the DDOP, mm (for the width fallback)
	void set_section_width_mm(std::uint8_t section, std::int32_t widthMm);
	/// @brief The width of the sections reporting on, from the DDOP widths: the width when the implement has no DDI 67
	std::int32_t get_active_section_width_mm() const;
	/// @returns The section's width in mm from the DDOP or a request, 0 = not known
	std::int32_t get_section_width_mm(std::uint8_t section) const;
	/// @brief Adds width x speed x time to the implement's own area count (used when it has no DDI 116)
	void add_fallback_area(std::int32_t widthMm, std::int32_t speedMmPerSecond, std::uint32_t nowMs);
	/// @brief The area counted by add_fallback_area since the implement connected, m2
	std::int32_t get_fallback_area_m2() const;

	/// @brief Advances the DDI 507 sequence number if the track or reference line differs from the
	/// last one announced to this client, and remembers the new values.
	/// @returns The sequence number to announce.
	std::uint32_t update_guidance_track_sequence(std::int32_t trackNumber, std::uint32_t referenceLineId);

	// Track control level negotiation. The implement reports the levels it supports in DDI 505,
	// the TC answers by writing the level it wants to use to DDI 506, and the implement's echo of
	// that completes the negotiation.
	int get_supported_track_control_levels() const;
	void set_supported_track_control_levels(int levels);
	/// @brief The level last written to DDI 506, none before the first write.
	std::optional<std::int32_t> get_written_track_control_level() const;
	void set_written_track_control_level(std::int32_t level);
	bool are_track_control_ddis_mapped() const;
	void mark_track_control_ddis_mapped();
	bool is_track_negotiation_complete() const;
	void set_track_negotiation_complete(bool complete);

	/// @brief Elements carrying the condensed setpoint/actual DDIs, one per boom. Two or more means each boom
	/// numbers its own sections and gets its own setpoint and DDI 160; zero or one keeps the single-element path.
	void set_condensed_owners(std::vector<section_layout::CondensedOwner> owners, std::uint16_t setpointBaseDdi);
	const std::vector<section_layout::CondensedOwner> &get_condensed_owners() const;
	bool has_multiple_condensed_owners() const;
	std::uint16_t get_condensed_setpoint_base_ddi() const; ///< DDI 290, or DDI 161 for the settable-actual method
	/// @brief Elements whose DDI 161+ reports cover the sections. They can differ from the ones that take the setpoint:
	/// an implement may take it per boom and report all sections on its device element. Empty: the setpoint owners report
	void set_condensed_reporters(std::vector<section_layout::CondensedOwner> reporters);
	/// @brief Maps a reporting element's local condensed section to the flat section index. False if unknown.
	bool try_get_reported_section(std::uint16_t reportingElement, std::uint8_t localSection, std::uint8_t &section) const;
	/// @brief Records one element's DDI 160 report; with several owners, automatic while any element is automatic
	void set_element_section_control_state(std::uint16_t elementNumber, bool enabled);
	/// @brief Elements that declare DDI 160 (Section Control State)
	void add_section_control_state_element(std::uint16_t elementNumber);
	const std::vector<std::uint16_t> &get_section_control_state_elements() const;

	/// @brief Section element numbers in flat section order, as found in the DDOP geometry
	void set_section_elements(const std::vector<std::uint16_t> &elements);
	const std::vector<std::uint16_t> &get_section_elements() const;
	/// @brief Stores a Y offset or width that a section reported (DDI 135 / 67 / 70 / 68). True if it changed.
	bool set_section_geometry_value(std::uint16_t elementNumber, std::uint16_t ddi, std::int32_t value);
	const std::vector<section_layout::SectionGeometry> &get_section_geometry() const;
	/// @brief The geometry the DDOP gives as fixed values; answers to requests only fill in what it leaves out
	void set_section_geometry(std::vector<section_layout::SectionGeometry> geometry);
	/// @brief Sets which AOG section drives each implement section (identity until geometry says otherwise)
	void set_aog_section_map(const section_layout::AogSectionMap &map);
	const section_layout::AogSectionMap &get_aog_section_map() const;
	/// @brief The grouping the geometry gives, whether or not it is applied (for the log)
	void set_proposed_aog_section_map(const section_layout::AogSectionMap &map);
	const section_layout::AogSectionMap &get_proposed_aog_section_map() const;
	std::uint8_t get_aog_section_for_section(std::uint8_t section) const;
	std::uint8_t get_number_of_aog_sections() const;
	/// @brief Whether any implement section in this AOG section is on
	bool is_aog_section_on(std::uint8_t aogSection) const;
	/// @brief Whether AOG's demand asks for this implement section: any AOG section it follows is demanded
	bool is_section_demanded(std::uint8_t section, const std::vector<bool> &demand) const;
	/// @brief Every AOG section this implement's sections follow
	std::vector<std::uint8_t> get_aog_sections() const;

private:
	isobus::DeviceDescriptorObjectPool pool; ///< The device descriptor object pool (DDOP) for the TC
	bool areMeasurementCommandsSent = false; ///< Whether or not the measurement commands have been sent
	std::set<std::pair<std::uint16_t, std::uint16_t>> unansweredGeometryRequests; ///< (DDI, element) requests queued or in flight
	std::deque<GeometryCommand> geometryQueue; ///< Geometry messages still to send, one at a time
	std::vector<GeometryCommand> geometryChangeThresholds; ///< Every change threshold asked for, see requeue_geometry_change_thresholds()
	std::optional<GeometryCommand> geometryInFlight; ///< The geometry message waiting for its answer
	std::uint32_t geometrySentMs = 0; ///< When the message in flight was last sent
	std::uint8_t geometryTries = 0; ///< How often the message in flight was sent
	std::map<std::pair<std::uint16_t, std::uint16_t>, std::int32_t> geometryValues; ///< (DDI, element) -> the implement's last answer or report
	std::set<std::uint8_t> sectionsWithRequestedWidth; ///< Sections whose width came from a request rather than the DDOP
	std::uint32_t geometryFirstAskedMs = 0; ///< When the first geometry message went out: a new implement's connect message waits at most 2 s from here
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
	std::optional<std::int32_t> writtenTrackControlLevel; ///< The level last written to DDI 506; written again when the answer to DDI 505 changes
	bool trackNegotiationComplete = false; ///< Whether the implement confirmed the level written to DDI 506
	bool trackControlDdisMapped = false; ///< Whether DDI 505/506/515 were mapped and subscribed to; independent of sections
	std::vector<section_layout::CondensedOwner> condensedOwners; ///< One per boom with its own condensed DDIs
	std::vector<section_layout::CondensedOwner> condensedReporters; ///< See set_condensed_reporters()
	std::uint16_t condensedSetpointBaseDdi = 0; ///< First DDI of the condensed setpoint range the owners use
	std::map<std::uint16_t, bool> elementSectionControlStates; ///< DDI 160 as reported per element
	std::map<std::uint16_t, bool> ownerSetpointWorkStates; ///< DDI 289 as last sent to each boom that has its own
	std::vector<std::uint16_t> sectionControlStateElements; ///< Elements declaring DDI 160
	std::vector<std::uint16_t> sectionElements; ///< Flat section index -> section element number (from the geometry)
	std::vector<section_layout::SectionGeometry> sectionGeometry; ///< Lateral position per section, filled from the DDOP and requests
	std::vector<section_layout::SectionGeometry> fixedSectionGeometry; ///< The values of sectionGeometry the DDOP gives as fixed values; requests don't override them
	section_layout::AogSectionMap aogSectionMap; ///< Implement section -> AOG section
	section_layout::AogSectionMap proposedAogSectionMap; ///< What the geometry gives; logged when it changes
	std::vector<RateElement> rateElements; ///< Elements with a settable rate DDI (an element may appear more than once)
	std::map<std::uint16_t, RxGroup> rxGroups; ///< DDI 158 groups, by the element that has the 158
	std::map<std::uint16_t, SourceGroup> sourceGroups; ///< DDI 287 groups, by the element that has the 287
	std::vector<RateSubscription> rateSubscriptions; ///< See get_rate_subscriptions()
	std::vector<RateSubscription> measurementSubscriptions; ///< See get_measurement_subscriptions()
	std::vector<std::int32_t> sectionWidthsMm; ///< Each section's DDOP width, mm, 0 = not given
	double fallbackAreaM2 = 0.0; ///< Width x speed x time since the implement connected (no DDI 116)
	std::uint32_t fallbackAreaMs = 0; ///< When the fallback area was last counted, 0 = never
};

// Create the task controller server object, this will handle all the ISOBUS communication for us
/// @brief Reads a geometry value as the implement meant it. Some send a negative offset (DDI 134-136) as 16 bits
/// without the sign: the Kverneland plough gives -2000 mm as 63536. No part of an implement is 32.8 to 65.5 m away
/// from its reference point, so offsets in that range are read as 16-bit values.
/// @param[in] ddi The geometry DDI
/// @param[in] value The value as received
/// @returns The value to use
std::int32_t read_geometry_value(std::uint16_t ddi, std::int32_t value);

/// @brief The boom a section belongs to: the top-level element under the device, or the device itself when the
/// section hangs on it directly (the PSD, the Kverneland plough)
/// @returns nullptr when the section's parents don't lead to a device
std::shared_ptr<isobus::task_controller_object::DeviceElementObject> boom_of_section(isobus::DeviceDescriptorObjectPool &pool,
                                                                                     std::shared_ptr<isobus::task_controller_object::DeviceElementObject> section);

class MyTCServer : public isobus::TaskControllerServer
{
public:
	/// @param tcGeo Announce TC-GEO without position-based control (version reply option bit 1): the TC sends rate setpoints
	MyTCServer(std::shared_ptr<isobus::InternalControlFunction> internalControlFunction,
	           isobus::TaskControllerServer::TaskControllerVersion version = isobus::TaskControllerServer::TaskControllerVersion::SecondEditionDraft,
	           bool tcGeo = false);
	/// @brief Use instead of initialize(), whose Language Command interface takes unchecked bytes from the bus
	void initialize_without_language_interface();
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
	/// @brief Queues a request for each geometry DDI (67-70, 134-136) in the client's DDOP, and a change threshold
	/// measurement command for those that report on change
	void request_geometry_values(std::shared_ptr<isobus::ControlFunction> client, ClientState &state);
	/// @brief Sends the client's next geometry message once the previous one is answered, see ClientState::next_geometry_command()
	void send_geometry_values(std::shared_ptr<isobus::ControlFunction> client, ClientState &state);
	void update_section_states(std::vector<bool> &sectionStates);
	void update_section_control_enabled(bool enabled);

	/// @brief Whether sections that cover the same strip (same Y offset and width) share one AOG section (settings: groupOverlappingSections)
	void set_group_overlapping_sections(bool enabled);
	/// @brief The number of AOG sections when all implements share one set of strips (#136), else empty: each
	/// implement then reports its own sections to AOG
	std::optional<std::uint8_t> get_shared_aog_sections() const;

	/// @brief Commands every section off on every client in automatic. Clients in manual are left alone.
	/// @details AOG's next section demand turns sections on again.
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

	static constexpr std::uint8_t MAX_RATE_CHANNELS = 5; ///< RateController's rate products

	/// @brief True for the rate setpoint DDIs a rate channel can carry: 1 (volume), 6 (mass), 11 (count) per area
	static bool is_rate_setpoint_ddi(std::uint16_t ddi);

	/// @brief Stores a rate setpoint from RateController (PGN 0xF2) and sends it to the channel's elements when it changed
	/// @param channel Rate channel 1 to MAX_RATE_CHANNELS (RateController's product + 1); others are ignored
	/// @param ddi The rate setpoint DDI (see is_rate_setpoint_ddi), in that DDI's ISO unit
	/// @param value The setpoint; negative values are sent as 0
	void update_rate_setpoint(std::uint8_t channel, std::uint16_t ddi, std::int32_t value);

	/// @brief Call every update: resends each channel's setpoint every RATE_RESEND_MS, and sends 0 once
	/// when a channel has had no setpoint for RATE_TIMEOUT_MS (lose the rate source, stop applying)
	void update_rate_setpoints();

	/// @brief RateController's prescription request for a channel (PGN 0xF2 with DDI 158): 0 = VR off, hand the channel's
	/// elements back to their own rate; 1 = "Ask again", a fresh request for elements that refused or didn't reply;
	/// 2 = OffMap (an RC command value, not ISO 158 = 2): the elements keep prescription control (158 = 1) on their
	/// default rate with 287 = 2 (DEFAULT)
	void update_rate_rx_request(std::uint8_t channel, std::int32_t value);

	/// @brief Returns (and clears) rate alarms since the last call (refused, no reply, fallback), for AOG's hardware message
	std::vector<std::string> take_rate_alerts();

	/// @brief Stores a channel's type and name from RateController (PGN 0xF4) and re-matches the rate elements when the type changed
	/// @param channel Rate channel 1 to MAX_RATE_CHANNELS; others are ignored
	/// @param ddi The channel's rate DDI (see is_rate_setpoint_ddi), 0 = channel not in use
	/// @param name RateController's product name, for the log
	void update_rate_channel_info(std::uint8_t channel, std::uint16_t ddi, const std::string &name);

	/// @brief RateController has restarted (its messages come from a new port): its channels are learned again before an Auto
	/// element gets a source. A restart after RATE_TIMEOUT_MS of silence is seen without this.
	void on_rate_controller_restarted();

	/// @brief Returns (and clears) the element-to-channel changes since the last call, for AOG's hardware message
	std::vector<std::string> take_rate_messages();

	/// @brief Each channel's actual rate and total from its elements, for PGN 0xF5. Includes, once, a channel
	/// that just lost its elements (elements 0, flags 0). Call about once a second; also requests totals that
	/// the implement only sends on request.
	std::vector<RateChannelActuals> get_rate_channel_actuals();

	/// @brief The rate sources and every implement's rate elements, for a rate source page and RateController's list
	/// @param vtUnits The VT's Language Command byte 4 (mass bits 0-1, volume 2-3, area 4-5) for the rates in the
	/// rows' texts; 0xFF = metric
	RateAssignmentSnapshot get_rate_assignments(std::uint8_t vtUnits = 0xFF);

	/// @brief The operator's rate source choice for one element. A change is refused while the implement is applying.
	/// Saved to the implement's rate_assignments.json and re-matched at once.
	RateAssignResult set_rate_assignment(std::uint64_t clientName, std::uint16_t elementNumber, std::uint16_t ddi, RateAssignMode mode, std::uint8_t source);

	/// @brief The operator's words for a result of set_rate_assignment; empty for Done and Unchanged
	static std::string rate_assign_result_text(RateAssignResult result);

	/// @brief A fresh request for prescription control (158 = 1) for one element that refused or didn't reply, as
	/// RateController's "Ask again" (ISO: an implement may leave prescription control by itself, never come back by
	/// itself). Off the map it goes to its default rate. Returns false when the element can't be asked (see canAskAgain).
	bool ask_again(std::uint64_t clientName, std::uint16_t elementNumber, std::uint16_t ddi);

	/// @brief ask_again for every element that refused or didn't reply. Returns how many were asked.
	std::size_t ask_again_all();

	/// @brief A rate for the operator, e.g. "120 kg/ha" or "12.5 gal/ac", in the VT's units
	/// @param ddi The rate setpoint DDI (1, 6 or 11) the raw value is in (mm3/m2, mg/m2, count/m2)
	/// @param vtUnits As get_rate_assignments
	static std::string format_rate(std::uint16_t ddi, std::int32_t value, std::uint8_t vtUnits);

	/// @brief The tractor's ground speed from AOG (PGN 242 DDI 397), mm/s, for the area of implements without DDI 116
	void set_ground_speed_mm_s(std::int32_t speedMmPerSecond);

	/// @brief Loads the stored tasks from this directory and saves them there; without it tasks stay in memory
	void load_tasks(const std::filesystem::path &directory);

	/// @brief The field AOG has open (PGN 0xF3), empty when closed: starts, resumes or pauses its task
	void set_open_field(const std::string &name);

	/// @brief Keeps the task totals active bit on while no field is open, for developer mode
	void set_totals_active_without_task(bool on);

	/// @brief Sends what the task needs and sets the task totals active bit. Call right after update(), never while quiet.
	/// request_measurement_commands() must run every update too: it sees when the changed bit has gone out.
	void update_task_totals();

	/// @brief The clients that didn't take a stored total back; also clears the list
	std::vector<std::uint64_t> take_refused_restores();

	/// @brief Whether an implement started to connect (answered our version request or asked for its stored pool) since the last call; also clears it
	bool take_client_connected();

	/// @brief Returns a copy, so the result stays valid after clientsMutex is released
	TaskStore get_task_store() const;

	/// @brief See TaskTotals::shown_task()
	std::optional<ShownTask> shown_task() const;
	/// @brief See TaskTotals::interrupted_field()
	std::optional<std::string> interrupted_field() const;
	/// @brief See TaskTotals::set_task_finished()
	bool set_task_finished(std::size_t index, bool finished);
	/// @brief See TaskTotals::set_office_folder()
	void set_office_folder(const std::string &folder);
	/// @brief See TaskTotals::current_visit()
	std::optional<Visit> current_visit() const;
	/// @brief See TaskTotals::move_visit()
	bool move_visit(const Visit &visit, const std::optional<OfficeLink> &to);
	/// @brief See TaskTotals::read_times()
	std::map<std::size_t, std::string> read_times() const;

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

	struct RateChannel
	{
		std::uint16_t ddi = 0; ///< DDI of the last setpoint, 0 = never received
		std::int32_t value = 0; ///< Last setpoint
		std::uint32_t lastReceivedMs = 0; ///< When the last setpoint arrived
		std::uint32_t lastSentMs = 0; ///< When it was last sent to the elements
		bool lost = false; ///< Nothing from RC for RATE_TIMEOUT_MS: elements in fallback; waits for RC
		bool vrOn = false; ///< RC sends setpoints (VR on); false after its DDI 158 = 0 (VR off)
		bool vrOffLogged = false; ///< "VR off" logged once: RC started with VR off sends no setpoint, only 158 = 0 every second
		bool offMap = false; ///< RC's last word was OffMap (0xF2 [158][2]); it repeats every second, only the first acts
		std::uint32_t lastRcMs = 0; ///< When RC last sent anything for the channel (setpoint or DDI 158), 0 = never
		bool infoReceived = false; ///< Channel info (PGN 0xF4) has arrived at least once
		std::uint16_t infoDdi = 0; ///< The channel's type from its info, 0 = not in use
		std::string name; ///< RateController's product name from the channel info
		bool infoFresh = false; ///< Channel info has arrived since RC was heard or came back (see rcSettling)
	};

	/// @brief The channel's type for matching: from its info once that has arrived, else from its setpoints (older senders)
	std::uint16_t rate_channel_ddi(std::uint8_t channel) const;

	/// @brief Matches every rate element of every client to the channel of the same type, sends 0 to elements that
	/// lose their channel and logs each change. Two or more channels of one type match nothing. Caller must hold clientsMutex.
	void match_rate_elements();
	/// @param reportAll Log every element's result, not only changes (when the implement connects)
	void match_rate_elements(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, bool reportAll);
	static constexpr std::uint32_t RATE_RESEND_MS = 1000;
	static constexpr std::uint32_t RATE_TIMEOUT_MS = 3000; ///< Nothing from RC this long: FALLBACK
	static constexpr std::uint32_t RX_CONFIRM_MS = 1250; ///< 158 unconfirmed this long after a command: request it; again: resend (ISO 11783-3 5.12.2 / 6.8)
	static constexpr std::uint8_t RX_TRIES = 3; ///< Commands without a reply before "no reply"

	/// @brief Sends the setpoint to every element on the channel that uses the given DDI and takes RC's rate
	/// (STARTING or ACTIVE). Caller must hold clientsMutex.
	void send_rate_to_elements(std::uint8_t channel, std::uint16_t ddi, std::int32_t value);

	/// @brief The element wants RC's rate: 287 = 1 and 158 = 1 through its groups, then the setpoint. ACTIVE at once when
	/// it has no 158 or its group already has 158 = 1 confirmed, else STARTING. freshRequest ("Ask again", VR back on)
	/// resends 158 = 1 even when it was the last command, unless the implement reports it on. Caller must hold clientsMutex.
	void start_rate_element(std::shared_ptr<isobus::ControlFunction> client, RateElement &element, const RateChannel &rate, bool freshRequest = true);
	/// @brief The element wants the implement's own rate: its 158 group sends 158 = 0 once no member wants RC's rate,
	/// else the element is BLOCKED; no 0 setpoint. Without 158, release_without_158 (never 0). Caller must hold clientsMutex.
	void hand_back_rate_element(std::shared_ptr<isobus::ControlFunction> client, RateElement &element, RxState newState);
	/// @brief RC's OffMap (newState DEFAULT) or RC lost (FALLBACK): the element's default rate with 287 = 2 (158 stays 1;
	/// re-sent when the implement reports a new default, on_rx_value); without a default rate handed back (158 = 0, or
	/// BLOCKED while another member holds the 158), without 158 either release_without_158 (never 0). Returns what was done, for the log. Caller must hold clientsMutex.
	std::string rate_element_to_default(std::shared_ptr<isobus::ControlFunction> client, RateElement &element, RxState newState);
	/// @brief Hands back an element without 158 (ISO 11783-10 F.3.4.4 / 6.8.5: a 0 setpoint is a command to apply nothing,
	/// not a hand-back): no setpoint, its default rate once if it has one, else it keeps the last rate (no158Last, logged,
	/// and one AOG alert per element when alert is set). Returns what was done, for the log. Caller must hold clientsMutex.
	std::string release_without_158(std::shared_ptr<isobus::ControlFunction> client, RateElement &element, bool alert);
	/// @brief Sends the element's own rate value: the channel's setpoint (STARTING / ACTIVE) or its default rate (DEFAULT,
	/// FALLBACK, BLOCKED / NOT_RELEASED with a default); nothing else
	void send_element_rate(std::shared_ptr<isobus::ControlFunction> client, const RateElement &element);
	/// @brief Asks the implement for an element's live default rate (DDI 3 / 8 / 13) and notes when, so update_default_requests
	/// asks again until it arrives (an implement may not answer just after its pool is activated). Caller must hold clientsMutex.
	void ask_default_rate(std::shared_ptr<isobus::ControlFunction> client, RateElement &element);
	/// @brief Asks again, every 1 s for DEFAULT_ASK_FAST_MS and then every 10 s, for each live default asked for and not yet
	/// arrived, while RC is heard. Caller must hold clientsMutex.
	void update_default_requests(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint32_t now);
	static constexpr std::uint32_t DEFAULT_ASK_FAST_MS = 10000; ///< Live default asked for every 1 s this long, then every 10 s (logged once)
	/// @brief The 158 group of an element's 158: 158 = 1 while any member wants RC's rate (not REFUSED), 0 once none does,
	/// sent only on a change (or freshRequest) and then confirmed. Members that want the implement's own rate while it stays
	/// 1 are BLOCKED (their default rate, else the last rate); when it goes 0 they are OFF. Caller must hold clientsMutex.
	void update_rx_group(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t groupElement, bool freshRequest = false);
	/// @brief The 287 group of an element's 287: 1 while any member under RC's control is on RC's rate (STARTING / ACTIVE),
	/// 2 while all of them are on their default rate; sent only on a change, or always with force (a resend)
	void update_source_group(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t groupElement, bool force = false);
	/// @brief Confirms a 158 group's command: request after RX_CONFIRM_MS, resend after another, "no reply" after RX_TRIES
	void update_rx_confirm(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t groupElement, std::uint32_t now);
	/// @brief The 158 group's answer or unsolicited change, judged once for all its members
	void on_rx_group_value(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t groupElement, std::int32_t value);
	/// @brief The implement reported 158 or 288 for an element: state changes, logs and alarms; a REFUSED element whose
	/// implement turns 158 back on goes ACTIVE and gets the channel's setpoint. Caller must hold clientsMutex.
	void on_rx_value(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, std::uint16_t ddi, std::uint16_t elementNumber, std::int32_t value);
	/// @brief Finds 158, 287, 288 and the default rate on the element or a parent, and asks for 158 / 288 on change
	void find_rx_ddis(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, RateElement &element);
	static std::string rate_element_text(const RateElement &element);

	/// @brief The source an element follows under its assignment: Auto = the only in-use source of its type, while no
	/// other element of its type on any connected implement is on Auto or has chosen that source; Source = the chosen
	/// one while in use and of its type; None = 0. owner = the element's implement (to skip the element itself);
	/// block and blocker (the other element's label) say why an Auto element has none. While its implement is applying, an
	/// Auto element keeps the channel it is on (block then says why it will lose it), unless another element has chosen
	/// that channel. Caller must hold clientsMutex.
	std::uint8_t resolve_rate_source(const ClientState &owner, const RateElement &element, std::uint8_t &autoCandidates, std::string &sameType, AutoBlock &block, std::string &blocker) const;
	/// @brief An element's label as the rate page shows it: the designator, with "(n)" for its implement when more than
	/// one is connected (n by NAME order). Caller must hold clientsMutex.
	std::string rate_element_label(const ClientState &owner, const RateElement &element) const;
	/// @brief Every implement's elements matched again, after an implement came or went (the Auto rule looks at all of them)
	void match_rate_elements_after_client_change();
	/// @brief Reads <NAME>/rate_assignments.json into the client's rate elements. A stored choice whose element is gone
	/// or whose rate DDI changed is dropped (back to Auto), logged, and the file rewritten. Caller must hold clientsMutex.
	void load_rate_assignments(std::uint64_t clientName, ClientState &state);
	/// @brief Writes the client's non-Auto choices to <NAME>/rate_assignments.json. Caller must hold clientsMutex.
	void save_rate_assignments(std::uint64_t clientName, const ClientState &state);
	/// @brief Whether ask_again can act on the element: refused or no reply, its channel's VR on and a rate to ask for
	bool can_ask_again(ClientState &state, const RateElement &element) const;
	/// @brief ask_again for one element; see can_ask_again. Caller must hold clientsMutex.
	bool ask_again_element(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, RateElement &element);
	/// @brief A row's "Now" and hint texts. Caller must hold clientsMutex.
	void rate_row_texts(ClientState &state, const RateElement &element, RateAssignmentRow &row, std::uint8_t vtUnits);

	/// @brief Sends every condensed setpoint block and DDI 289, even when unchanged (ISO 11783-10 F.3.5.3 b)
	void send_all_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client);
	/// @brief Maps DDI 505/506/515 to their elements and subscribes to them. Caller must hold clientsMutex.
	void map_track_control_ddis(std::shared_ptr<isobus::ControlFunction> client, ClientState &state);
	void send_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client, std::uint8_t ddiOffset, bool forceWorkState = false);
	/// @brief Sends each condensed owner its own setpoint, sections numbered within that owner
	void send_owner_section_setpoint_states(std::shared_ptr<isobus::ControlFunction> client, bool forceWorkState = false);
	/// @brief Recomputes which AOG sections drive each implement section from the known geometry of all implements
	/// (cut into strips at every section edge), and logs a change
	void update_aog_section_maps();
	void send_section_control_state(std::shared_ptr<isobus::ControlFunction> client, bool enabled);
	/// @brief Sets the local auto/manual flag and commands DDI 160 if the client supports it, and DDI 515 through
	/// apply_track_control_state(). Caller must hold clientsMutex.
	void apply_section_control_state(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, bool enabled);
	/// @brief Writes the track control state (DDI 515) when the client agreed on a track control level and declares
	/// that DDI. It follows section control: AOG's Auto drives both. Caller must hold clientsMutex.
	void apply_track_control_state(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, bool enabled);
	/// @brief Whether AOG's last section demand is newer than SECTION_DEMAND_TIMEOUT_MS. Caller must hold clientsMutex.
	bool is_section_demand_current() const;
	/// @brief Sends the sections that differ from demand (missing entries count as off). Caller must hold clientsMutex.
	void send_changed_setpoints(const std::vector<bool> &demand);
	bool is_ddi_settable(std::shared_ptr<isobus::ControlFunction> client, std::uint16_t ddi);

	std::map<std::shared_ptr<isobus::ControlFunction>, ClientState> clients;
	std::map<std::shared_ptr<isobus::ControlFunction>, std::deque<std::vector<std::uint8_t>>> uploadedPools;
	bool groupOverlappingSections = false; ///< Guarded by clientsMutex
	std::optional<std::uint8_t> sharedAogSections; ///< See get_shared_aog_sections(). Guarded by clientsMutex
	std::string lastStripLayoutText; ///< The strip layout last logged. Guarded by clientsMutex
	bool quiet = false; ///< See set_quiet(). Guarded by clientsMutex
	bool lastTaskTotalsActive = false; ///< The task totals active bit last seen. Guarded by clientsMutex
	std::optional<std::uint32_t> statusSentBeforeTotalsChange; ///< The stack's last TC Status time when the bit changed; once a newer one went out, the implements have seen the change. Guarded by clientsMutex
	std::optional<std::uint32_t> totalsBitStatusSent_ms; ///< When the first TC Status with the changed bit went out: later ones (busy, periodic) don't restart the wait. Guarded by clientsMutex
	TaskTotals taskTotals; ///< Guarded by clientsMutex
	bool rcHeard = false; ///< RateController has sent something (0xF2 / 0xF4): rate subscriptions and messages start
	std::uint32_t rcHeardMs = 0; ///< When it was first heard
	static constexpr std::uint32_t RC_INFO_SETTLE_MS = 2500; ///< RC sends every channel's info within 2 s: then each element's match is reported
	std::uint32_t rcLastHeardMs = 0; ///< When RateController last sent anything
	bool rcSettling = false; ///< RC was just heard or came back: until every channel's info has come (or RC_INFO_SETTLE_MS), an Auto element gets no new source. Guarded by clientsMutex
	std::uint32_t rcSettlingMs = 0; ///< When rcSettling started
	bool desiredSectionControlEnabled = false; ///< Applied to implements when they connect; follows AOG's ISOBUS SC button. Also drives track control (DDI 515). Guarded by clientsMutex
	bool sectionControlOnConnect = false; ///< Whether desiredSectionControlEnabled is applied on connect at all. Guarded by clientsMutex

	static constexpr std::uint32_t SECTION_DEMAND_TIMEOUT_MS = 2000; ///< AOG sends PGN 229 every frame while a field is open
	std::vector<bool> aogSectionDemand; ///< Last section states from AOG (PGN 229). Guarded by clientsMutex
	std::uint32_t lastSectionDemandMs = 0; ///< When AOG's section demand was last received, 0 = never. Guarded by clientsMutex
	std::array<RateChannel, MAX_RATE_CHANNELS> rateChannels; ///< Rate setpoints from RateController, index = channel - 1. Guarded by clientsMutex
	std::vector<std::string> pendingRateMessages; ///< Element-to-channel changes for AOG's hardware message. Guarded by clientsMutex
	std::vector<std::string> pendingRateAlerts; ///< Refused / no reply / fallback, for AOG's alarm hardware message. Guarded by clientsMutex
	std::array<bool, MAX_RATE_CHANNELS> actualsReported{}; ///< Channel had elements at the last get_rate_channel_actuals. Guarded by clientsMutex
	static constexpr std::uint32_t RATE_ACTUAL_FRESH_MS = 3000; ///< An element's actual or total older than this isn't used (not one reported on change only)
	std::int32_t groundSpeedMmPerSecond = 0; ///< From AOG (set_ground_speed_mm_s). Guarded by clientsMutex
	std::array<std::uint8_t, MAX_RATE_CHANNELS> widthAreaLoggedFlags{}; ///< Flags bits 6-7 at the last width / area log line
	std::array<std::int32_t, MAX_RATE_CHANNELS> widthLoggedMm{}; ///< Width at the last width / area log line
	std::array<std::int32_t, MAX_RATE_CHANNELS> areaLoggedM2{}; ///< Area at the last width / area log line
	std::array<std::uint32_t, MAX_RATE_CHANNELS> widthAreaLoggedMs{}; ///< When the last width / area log line was written
	std::uint32_t assignmentGeneration = 0; ///< See RateAssignmentSnapshot::generation. Guarded by clientsMutex
	std::map<std::uint8_t, std::string> assignmentSignatures; ///< The last snapshot's content for each vtUnits, to see a change. Guarded by clientsMutex

	/// @brief Notes that RateController is there (call from each of its messages, quiet or not). Caller must hold clientsMutex.
	void note_rc_heard();
	/// @brief RC was just heard or came back: what is known of its channels may be old. Caller must hold clientsMutex.
	void start_rc_settling();
	/// @brief RC's channels are known: forgets those it no longer announces and matches again. Caller must hold clientsMutex.
	void finish_rc_settling();
	/// @brief Sends every client its measurement commands again once a TC Status with a changed task totals active bit
	/// went out: clients stop all measurements then (ISO 11783-10 6.8 d). update_task_totals() waits for that status too.
	/// Caller must hold clientsMutex.
	void resend_measurements_after_totals_change();
	/// @brief Sends one subscription the way its kind says
	void send_subscription(std::shared_ptr<isobus::ControlFunction> client, const RateSubscription &subscription);
	/// @brief Once RateController is heard: sends a client's rate subscriptions, and reports every element's match once RC's
	/// channels are known. Called at activation and every update. Caller must hold clientsMutex.
	void update_rate_subscriptions(std::shared_ptr<isobus::ControlFunction> client, ClientState &state);
	/// @brief Finds the element's actual rate DDI and a total, and asks the implement to send them. Caller must hold clientsMutex.
	void subscribe_rate_actuals(std::shared_ptr<isobus::ControlFunction> client, ClientState &state, RateElement &element);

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
	bool clientConnected = false; ///< See take_client_connected()
};
