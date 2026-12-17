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
	bool sectionDemandArriving = false;
	bool anySectionAsked = false; ///< a section setpoint is on
	std::optional<std::int32_t> xteRaw; ///< DDI 513 as received
	bool implementPresent = false;
	std::string implementName; ///< UTF-8
	std::uint8_t sectionCount = 0;
	std::vector<SectionView> sections; ///< from SectionMismatchTracker, at most 64 are used
	std::uint8_t reportedOnBeyondBars = 0; ///< sections past MAX_UI_SECTIONS that report on; they have no bar
	bool sectionControlOn = false;
	bool workingWithoutDemand = false;
	bool tcAddressOk = true;
	bool tecuClaimFailed = false;
	bool developerMode = false; ///< AOG is ignored on purpose
	std::string aogSubnet; ///< first three octets, e.g. "192.168.5"
	bool pcOnAogSubnet = true;
	std::string pcAddress; ///< this PC's address, empty: it has none
	std::string aogIgnoredSender; ///< last sender dropped for being outside the subnet, empty: none
};

struct UiStatus
{
	UiRow aog, implement, sectionControl, field, guidance, sectionsOn, header;
	std::string problem; ///< empty: no problem box
	std::string homeHint;
	std::string sectionsHint;
	std::uint8_t sectionsReportedOn = 0;
	bool alarm = false; ///< the alarm condition, before the once-per-loss rule
};

/// @brief Works out every text and colour of the VT screens from the inputs.
UiStatus compute_ui_status(const UiInputs &in);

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
/// @brief All inputs in mm. X is along the implement, positive Y is right; connectorX gives the hitch as reference.
std::string offset_text(std::optional<std::int32_t> boomX, std::optional<std::int32_t> boomY, std::optional<std::int32_t> connectorX);
/// @brief Names a device class.
/// @returns the isobus.net device class short name, "Implement" for an unknown class
const char *device_class_name(std::uint8_t deviceClass);
