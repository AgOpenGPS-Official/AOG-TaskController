/**
 * @file ui_status.hpp
 * @brief Turns what AOG-TC knows into the texts and colours of the VT screens. Has no stack or VT dependencies.
 *
 * Strings are ISO 8859-1 bytes in a std::string unless a field says UTF-8.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

inline constexpr std::uint8_t MAX_UI_SECTIONS = 64;
inline constexpr std::uint32_t AOG_CONNECTED_MS = 3000;

enum class UiColour : std::uint8_t
{
	Green,
	Grey,
	Red,
	Amber
};

// Order matters: the VT glyph arrays are indexed by this enum
enum class SectionView : std::uint8_t
{
	On,
	Off,
	ShouldBeOn,
	ShouldBeOff,
	Manual
};

struct UiRow
{
	std::string text;
	UiColour colour = UiColour::Grey;
};

struct UiInputs
{
	std::optional<std::uint32_t> aogSilentMs; ///< nullopt: never seen
	bool aogSendsFieldName = false;
	std::string fieldName; ///< UTF-8, empty: none open
	bool taskRunning = false;
	bool workingWithoutTask = false; ///< an implement has been working with no task to record it
	std::string interruptedField; ///< UTF-8, field of the task that was running when the TC last stopped, empty: none
	std::size_t officeTasks = 0; ///< Office tasks for the open field the operator hasn't answered yet
	bool sectionDemandArriving = false;
	bool anySectionAsked = false; ///< a section setpoint is on
	std::optional<std::int32_t> xteRaw; ///< DDI 513 as received
	bool implementPresent = false;
	std::string implementName; ///< UTF-8
	std::uint8_t sectionCount = 0;
	std::vector<SectionView> sections; ///< from SectionMismatchTracker, at most 64 are used
	std::uint8_t reportedOnBeyondBars = 0; ///< sections past MAX_UI_SECTIONS that report on; they have no bar
	bool sectionControlOn = false;
	std::uint32_t otherSectionsOn = 0; ///< sections that report on at the implements not shown, those with section control on
	bool workingWithoutDemand = false;
	bool tcAddressOk = true; ///< we have an address; it needn't be 247, another TC may hold that
	bool tecuClaimFailed = false;
	bool developerMode = false; ///< AOG is ignored on purpose
	std::string aogSubnet; ///< first three octets, e.g. "192.168.5"
	bool pcOnAogSubnet = true;
	std::string pcAddress; ///< this PC's address, empty: it has none
	std::string aogIgnoredSender; ///< last sender dropped for being outside the subnet, empty: none
};

struct UiStatus
{
	UiRow aog, implement, sectionControl, field, task, guidance, sectionsOn, header;
	std::string problem; ///< empty: no problem box
	std::string homeHint;
	std::string sectionsHint;
	std::uint8_t sectionsReportedOn = 0;
	bool alarm = false; ///< the alarm condition of any implement, before the once-per-loss rule
	std::string alarmText; ///< empty: no alarm
};

/// @brief Works out every text and colour of the VT screens from the inputs.
UiStatus compute_ui_status(const UiInputs &in);

/// @brief The page of the implement shown, by its NAME: the page numbers move when an implement comes or goes
/// @param names of the implements with sections, in page order
/// @returns its index, 0 when it is not there
std::size_t implement_page(const std::vector<std::uint64_t> &names, std::uint64_t shown);
/// @brief The implement to show. The picked one, also when it was away for a moment (e.g. it sent its DDOP again).
/// @param names of the implements with sections, in page order
/// @param picked the one the operator turned to, or the first one that connected
/// @param shown the one shown last: it stays while the picked one is away, also when another one connects
/// @returns its NAME, shown when there are no pages
std::uint64_t implement_to_show(const std::vector<std::uint64_t> &names, std::uint64_t picked, std::uint64_t shown);
/// @returns the NAME on the page after the shown one, wrapping around; shown when there are no pages
std::uint64_t next_implement(const std::vector<std::uint64_t> &names, std::uint64_t shown);

/// @brief Flags sections whose reported state has differed from the setpoint for HOLD_MS.
class SectionMismatchTracker
{
public:
	static constexpr std::uint32_t HOLD_MS = 3000;

	/// @brief Compares setpoint and actual per section. The result has one entry per actual state.
	/// @param checking false resets every timer and returns the plain actual states
	/// @param sectionControlOn false: a section that reports on is Manual
	std::vector<SectionView> update(const std::vector<bool> &setpointOn, const std::vector<bool> &actualOn, bool checking, std::uint32_t nowMs, bool sectionControlOn = true);

private:
	struct Pair
	{
		bool setpoint = false;
		bool actual = false;
		std::uint32_t sinceMs = 0;
	};
	std::vector<Pair> pairs_;
};

/// All x are relative to the left edge of the bar.
struct BarLayout
{
	std::uint16_t width = 0;
	std::uint16_t gap = 0;
	std::vector<std::int16_t> x;
	std::vector<bool> labelBelow;
	bool numbersInside = false;
};

/// @brief Places the section boxes and their numbers across the bar.
BarLayout layout_bar(std::uint8_t sections, std::uint16_t barWidth = 445);

inline constexpr std::uint16_t TAP_BUTTON_HEIGHT = 48; ///< The 40 px bar plus the border
inline constexpr std::uint16_t TAP_BUTTON_BORDER = 8; ///< How much smaller the face of a button is than the button (ISO 11783-6 B.6)

/// @brief How developer mode's tap buttons and the section bar share the Sections page.
/// The buttons are opaque, as transparent ones need VT version 4.
struct TapLayout
{
	std::int16_t layerY = 186; ///< Top of the row of buttons
	std::uint16_t barWidth = 0; ///< Width of a section in the bar
	std::int16_t numberX = 0; ///< Place of the section number in the button
	std::int16_t numberY = TAP_BUTTON_HEIGHT; ///< At the button's height or below it is not visible
	bool largeNumbers = false; ///< Whether two digits of the large font fit in the button
};

/// @brief Wide sections are drawn inside their buttons, over the bar. Narrow ones leave no room for that, so their
/// buttons go above the bar.
TapLayout layout_taps(const BarLayout &bar);

inline constexpr std::size_t MAX_BOOM_ROWS = 6; ///< The most booms drawn
inline constexpr std::size_t MAX_BOOM_ROW_LINES = 3; ///< The most rows: more leave no room for the names over the cells
inline constexpr std::uint16_t BOOM_LABEL_CHAR_WIDTH = 6; ///< The small font of the boom labels
inline constexpr std::size_t BOOM_LABEL_LENGTH = 24; ///< Characters a boom label holds

/// @brief One boom (the element its sections hang on) of the shown implement
struct BoomInput
{
	std::string label; ///< UTF-8
	std::vector<std::uint8_t> sections; ///< Indexes in the implement's flat section list, left to right
	std::optional<std::int32_t> xOffset_mm; ///< Fore+/aft- of the boom, for the gaps between the rows
};

/// @brief Lateral position of one section, left-/right+, as far as it is known
struct CellGeometry
{
	std::optional<std::int32_t> yOffset_mm;
	std::optional<std::int32_t> width_mm;
};

struct BoomCell
{
	std::uint8_t section = 0; ///< Index in the implement's flat section list
	std::int16_t x = 0; ///< Relative to the left edge of the cells
	std::int16_t y = 0; ///< Relative to the top of the first row
	std::uint16_t width = 0;
};

/// @brief A boom's name and its section numbers, over the left end of its cells
struct BoomLabel
{
	std::string text; ///< Already cut to the room it has
	std::int16_t x = 0; ///< Relative to the left edge of the cells
	std::int16_t y = 0;
};

/// @brief A thin bar between two booms that sit side by side in one row
struct BoomSeparator
{
	std::int16_t x = 0; ///< Relative to the left edge of the cells
	std::int16_t y = 0;
	std::uint16_t height = 0;
};

/// @brief The fore/aft distance between two rows, in the band left of the cells
struct BoomGap
{
	std::string text; ///< Empty when not known
	std::int16_t y = 0;
};

struct BoomRowsLayout
{
	std::size_t booms = 0; ///< Drawn booms, at most MAX_BOOM_ROWS
	std::vector<std::int16_t> rowY; ///< Top of each row's cells
	std::uint16_t height = 0; ///< Of every cell
	std::vector<BoomCell> cells;
	std::vector<BoomLabel> labels; ///< One per boom above its cells; none when the rows are too low for them
	std::vector<BoomSeparator> separators;
	std::vector<BoomGap> gaps; ///< Between row i and i + 1
	bool toScale = false; ///< true when the cells follow the sections' widths and offsets
	bool unequalWidths = false; ///< toScale, and the sections are not all as wide: worth drawing even for one boom
	std::size_t hiddenSections = 0; ///< Of the booms given, the sections that did not fit
};

/// @returns the warning at the bottom of the Sections page, empty when nothing is hidden
std::string hidden_sections_text(std::size_t hidden, std::size_t total);

/// @brief Places the booms in rows, at most MAX_BOOM_ROW_LINES rows, MAX_BOOM_ROWS booms and MAX_UI_SECTIONS cells.
/// @details Booms one after the other with the same fore/aft offset share a row, side by side (a spreader's left and
/// right half), with a separator between them; the others get a row each. Each boom's name and section numbers go
/// above its cells while the rows are high enough. When every section's offset and width are known the cells are
/// drawn to scale over the span of the whole implement, so a 4.5 m fertiliser bar lines up with the seed rows under
/// it; otherwise each row is split evenly. A name that is too long is shortened before its section numbers; without room
/// for a readable name and the numbers, only the name is left.
BoomRowsLayout layout_boom_rows(const std::vector<BoomInput> &booms, const std::vector<CellGeometry> &geometry, std::uint16_t barWidth, std::uint16_t areaHeight);

/// @brief Whether the Sections page shows the boom rows; otherwise it shows the single bar
/// @details Rows are for more than one boom, or one boom whose sections differ in width (a reversible plough). The bar
/// stays when the rows would leave out sections, and in developer mode, whose tap buttons lie over the bar.
bool shows_boom_rows(const BoomRowsLayout &layout, bool developerMode);

/// @brief How the implement hangs on the tractor, from its connector (DDI 157) and where its booms are
enum class MountKind : std::uint8_t
{
	Rear,
	Front,
	Trailed
};

/// @param connectorType DDI 157 of the connector element, when there is one
/// @param hitchToBoomMm fore+/aft- from the connector (or the reference point) to the nearest boom
MountKind mount_kind(std::optional<std::int32_t> connectorType, std::optional<std::int32_t> hitchToBoomMm);

/// @brief The mount diagram of the Sections page: the tractor seen from above with its front to the left,
/// the implement as a box, a small square for a drawbar hitch, a circle for the wheel and the distances over the lines. All x are relative to the
/// diagram, which is MOUNT_DIAGRAM_WIDTH wide.
struct MountLayout
{
	std::int16_t tractorX = 0;
	std::int16_t boxX = 0;
	std::optional<std::int16_t> hitchX; ///< Only for a trailed implement
	std::optional<std::int16_t> wheelX; ///< Only for a trailed implement whose reference point is between hitch and booms
	std::int16_t line1X = 0;
	std::uint16_t line1Width = 0;
	std::int16_t line2X = 0;
	std::uint16_t line2Width = 0; ///< 0 when there is no second line
	std::int16_t line3X = 0;
	std::uint16_t line3Width = 0; ///< 0 when there is no wheel
	std::string text1;
	std::string text2;
	std::string text3;
};

inline constexpr std::uint16_t MOUNT_DIAGRAM_WIDTH = 264;
inline constexpr std::uint16_t MOUNT_TEXT_WIDTH = 56;
inline constexpr std::uint16_t MOUNT_WHEEL_WIDTH = 12;
inline constexpr std::uint16_t MOUNT_HITCH_WIDTH = 6;

/// @param hitchToBoomMm distance from the hitch to the nearest boom; the tractor's own drawbar length is not in
/// the DDOP, so a trailed implement's first line has no text
/// @param hitchToWheelMm a trailed implement's hitch to its reference point (usually the axle), when the reference
/// point lies between hitch and booms: the distance is then shown in two parts, hitch to wheel and wheel to booms
MountLayout layout_mount(MountKind kind, std::optional<std::int32_t> hitchToBoomMm, std::optional<std::int32_t> hitchToWheelMm = std::nullopt);

/// @returns how far to move the tractor down in the mount diagram for an implement shifted sideways (right+):
/// 1 px per 10 cm, at least 3 px so a shift of 5 cm or more shows, at most 8 px
std::int16_t mount_side_offset(std::int32_t sideShiftMm);

struct UiEvent
{
	std::string time, title, detail;
	UiColour colour = UiColour::Grey;
	std::string activeKey;
	bool active = false;
};

class EventList
{
public:
	static constexpr std::size_t CAPACITY = 8;

	/// @brief Newest first, keeps CAPACITY rows.
	void add(UiEvent event);
	void resolve(const std::string &key);
	const std::deque<UiEvent> &rows() const;

private:
	std::deque<UiEvent> rows_;
};

/// @returns the UiEvent::activeKey of an event about one implement
std::string implement_event_key(const std::string &kind, std::uint64_t name);

/// @brief Converts UTF-8 to ISO 8859-1.
/// @returns ISO 8859-1 bytes, '?' for a code point above 0xFF or an invalid byte
std::string to_latin1(std::string_view utf8);
/// @returns text, or its first capacity - 2 characters and ".." when it is longer than capacity
std::string shorten(std::string text, std::size_t capacity);
/// @returns e.g. "Rev 3.0 km/h" for a negative speed
std::string format_speed(std::int32_t mmPerS);
std::string format_metres(std::int32_t mm);
/// @brief "Working width 2.51 m, default 2.40 m"; either part is left out when it is not known (0); empty when neither is
std::string working_width_text(std::int32_t widthMm, std::int32_t defaultWidthMm);
/// @brief The section widths, equal neighbours grouped: "7 x 0.13, 2 x 2.10, 7 x 0.13 m"; empty when any width is not known
std::string section_widths_text(const std::vector<std::int32_t> &widthsMm);
/// @brief "Working width 2.51 m: 7 x 0.13, 2 x 2.10, 7 x 0.13 m", or just the working width when the sections don't fit maxLength
std::string sections_width_text(std::int32_t widthMm, const std::vector<std::int32_t> &widthsMm, std::size_t maxLength);
/// @brief Names a device class.
/// @returns the isobus.net device class short name, "Implement" for an unknown class
const char *device_class_name(std::uint8_t deviceClass);

/// @brief A name for an implement whose DDOP designators are empty: its software's name (the DDOP software
/// version up to the first comma) with the device class, e.g. "PWRW_II_ISO_SIM (primary tillage)"; the device class
/// alone when there is no software version either
std::string implement_name_without_designator(const std::string &softwareVersion, std::uint8_t deviceClass);

inline constexpr std::size_t DEVICE_ROWS_PER_PAGE = 6;
inline constexpr std::uint8_t PRIMARY_TECU_ADDRESS = 240; ///< the primary Tractor ECU's address; a secondary claims another one

enum class DevicePicture : std::uint8_t
{
	TaskController,
	Tractor,
	Terminal,
	Seeder,
	Sprayer,
	Spreader,
	Cultivator,
	Implement
};

/// @brief A control function of another ECU on the bus, from its address claim
struct BusDevice
{
	std::uint8_t address = 0;
	std::uint8_t functionCode = 0;
	std::uint8_t functionInstance = 0;
	std::uint8_t deviceClass = 0;
	std::uint16_t manufacturer = 0;
	std::uint8_t industryGroup = 2; ///< function codes above 127 mean something else in each industry group and device class
};

/// @brief An implement connected to this task controller
struct ImplementEntry
{
	std::uint8_t address = 0;
	std::string name; ///< UTF-8
	std::uint8_t deviceClass = 0;
	std::uint8_t sections = 0;
	std::string software; ///< UTF-8, empty: not given
	std::string fault; ///< UTF-8, empty: working
};

enum class OwnTecu : std::uint8_t
{
	Running,
	TurnedOff,
	ClaimFailed,
	LostAddress, ///< it had address 240, then another Tractor ECU took it
	Claiming, ///< claiming an address, at start-up or after stepping down to a secondary
	Secondary ///< the tractor has its own Tractor ECU; ours only sends what that one lacks (ISO 11783-9 4.4.2.1)
};

struct DevicesInputs
{
	std::optional<std::uint8_t> tcAddress; ///< ours, nullopt: no address claimed
	std::uint8_t tcFunctionInstance = 0; ///< ours; 0 is the primary task controller (ISO 11783-10)
	std::uint8_t tcVersion = 4;
	OwnTecu tecu = OwnTecu::Running;
	std::uint8_t tecuAddress = PRIMARY_TECU_ADDRESS; ///< ours, used when it is a secondary
	std::string speedText; ///< what our Tractor ECU sends
	std::optional<std::uint8_t> vtAddress; ///< the VT we use
	std::string vtVersion;
	std::string vtScreen;
	std::vector<ImplementEntry> implements;
	std::vector<BusDevice> others; ///< every other ECU's control function, implements and our VT included
};

struct DeviceRow
{
	DevicePicture picture = DevicePicture::Implement;
	UiColour colour = UiColour::Grey;
	std::string name, lineA, lineB; ///< UTF-8
	std::optional<std::uint8_t> address = std::nullopt; ///< nullopt: not on the bus
};

/// @returns the maker with this ISOBUS manufacturer code, empty when we have not seen one of its devices
std::string manufacturer_name(std::uint16_t manufacturer);

/// @brief One row per device: this task controller, its Tractor ECU, the implements and the VT first, then the
/// other task controllers, Tractor ECUs, VTs and ECUs on the bus. The primary task controller and Tractor ECU
/// are the ones with function instance 0. When another task controller is number 1 as well, our row is red.
std::vector<DeviceRow> device_rows(const DevicesInputs &in);
/// @returns at least 1
std::size_t device_page_count(std::size_t rows);
/// @returns "Devices", or "Devices 1/2" when there is more than one page
std::string devices_title(std::size_t page, std::size_t pages);

/// @brief The line under the number list on the Settings page
/// @param setting The number set now, 0 for automatic
/// @param settingAtStart The number set when the task controller started
/// @param inUse The number it has on the bus (1-32)
std::string bus_number_text(std::uint8_t setting, std::uint8_t settingAtStart, std::uint8_t inUse);

/// @brief The line under the Tractor ECU settings
/// @param changed Its number or checkbox was changed since the task controller started
/// @param number The number our Tractor ECU has on the bus (1-32), nullopt when it has none
std::string tecu_setting_text(bool changed, std::optional<std::uint8_t> number);
/// @param automaticNext The number the automatic setting uses first at the next start
std::string bus_number_text(std::uint8_t setting, std::uint8_t settingAtStart, std::uint8_t inUse, std::uint8_t automaticNext);
