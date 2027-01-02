#include "ui_status.hpp"

#include "AOG_TC.iop.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <utility>

namespace
{
	constexpr std::int32_t XTE_NO_LINE = 3'200'000;
	constexpr std::int32_t XTE_AUTOSTEER_OFF = 3'202'000;

	std::string no_data_text(std::uint32_t silentMs)
	{
		const std::uint32_t seconds = silentMs / 1000;
		return "No data for " + (seconds > 99 ? std::string("99+") : std::to_string(seconds)) + " s";
	}

	std::string guidance_text(std::int32_t raw)
	{
		const std::int32_t cm = std::abs(static_cast<std::int64_t>(raw)) / 1000;
		if (0 == cm)
		{
			return "On the line";
		}
		return std::to_string(cm) + " cm " + (raw > 0 ? "left" : "right") + " of line";
	}

	std::string mismatch_problem(const std::vector<SectionView> &sections, bool developerMode)
	{
		std::optional<SectionView> kind;
		std::vector<std::size_t> numbers;
		for (std::size_t i = 0; i < sections.size() && i < MAX_UI_SECTIONS; ++i)
		{
			if (SectionView::ShouldBeOn != sections[i] && SectionView::ShouldBeOff != sections[i])
			{
				continue;
			}
			kind = kind.value_or(sections[i]);
			if (*kind == sections[i])
			{
				numbers.push_back(i + 1);
			}
		}

		const bool shouldBeOn = SectionView::ShouldBeOn == kind;
		std::string line1;
		if (1 == numbers.size())
		{
			line1 = "Section " + std::to_string(numbers[0]) + (shouldBeOn ? " reports off, but" : " reports on, but");
		}
		else if (2 == numbers.size())
		{
			line1 = "Sections " + std::to_string(numbers[0]) + ", " + std::to_string(numbers[1]) + (shouldBeOn ? " report off, but" : " report on, but");
		}
		else
		{
			line1 = std::to_string(numbers.size()) + (shouldBeOn ? " sections report off, but" : " sections report on, but");
		}
		const std::string target = std::string(1 == numbers.size() ? "it" : "them") + (shouldBeOn ? " on" : " off");
		if (developerMode)
		{
			return line1 + "\nthe task controller asks for\n" + target + ". Check the implement's\nsection switches.\nSee the Devices page.";
		}
		return line1 + "\nAgOpenGPS asks for " + target + ". Check\nthe implement's section switches.\nSee the Devices page.";
	}
} // namespace

UiStatus compute_ui_status(const UiInputs &in)
{
	UiStatus out;
	const bool connected = in.aogSilentMs && *in.aogSilentMs < AOG_CONNECTED_MS;
	const bool lost = in.aogSilentMs && !connected;
	const bool ignored = !connected && !in.aogIgnoredSender.empty();
	// Developer mode ignores AOG, so losing it is no fault
	const bool lostAlarm = !in.developerMode && lost;

	std::size_t mismatched = 0;
	std::optional<std::size_t> firstMismatch;
	std::size_t reportedOn = 0;
	for (std::size_t i = 0; i < in.sections.size() && i < MAX_UI_SECTIONS; ++i)
	{
		const SectionView view = in.sections[i];
		if (SectionView::ShouldBeOn == view || SectionView::ShouldBeOff == view)
		{
			++mismatched;
			firstMismatch = firstMismatch.value_or(i);
		}
		if (SectionView::On == view || SectionView::ShouldBeOff == view || SectionView::Manual == view)
		{
			++reportedOn;
		}
	}
	reportedOn += in.reportedOnBeyondBars;
	out.sectionsReportedOn = static_cast<std::uint8_t>(reportedOn);
	const std::size_t reportedOnAnywhere = reportedOn + in.otherSectionsOn;
	out.alarm = lostAlarm && ((in.sectionControlOn && reportedOn > 0) || in.otherSectionsOn > 0);
	if (out.alarm)
	{
		const std::string who = in.otherSectionsOn > 0 ? "The implements report\n" + std::to_string(reportedOnAnywhere) : "The implement reports\n" + std::to_string(reportedOn) + " of " + std::to_string(in.sectionCount);
		out.alarmText = who + " sections on.\n\nCheck AgIO and the network cable,\nor press All off.";
	}

	if (connected)
	{
		out.aog = { "Connected", UiColour::Green };
	}
	else if (ignored)
	{
		out.aog = { "Wrong subnet", UiColour::Red };
	}
	else if (lost)
	{
		out.aog = { no_data_text(*in.aogSilentMs), UiColour::Red };
	}
	else
	{
		out.aog = { "No data yet", UiColour::Grey };
	}

	if (in.implementPresent)
	{
		std::string name = to_latin1(in.implementName);
		out.implement = { name.empty() ? "Implement" : std::move(name), UiColour::Green };
	}
	else
	{
		out.implement = { "None connected", UiColour::Grey };
	}

	if (!in.implementPresent)
	{
		out.sectionControl = { "None connected", UiColour::Grey };
	}
	else if (0 == in.sectionCount)
	{
		out.sectionControl = { "No sections", UiColour::Grey };
	}
	else if (mismatched > 0)
	{
		out.sectionControl = { 1 == mismatched ? "Section " + std::to_string(*firstMismatch + 1) + " not following" : std::to_string(mismatched) + " sections not following", UiColour::Red };
	}
	else if (!in.sectionControlOn)
	{
		out.sectionControl = { "Off", UiColour::Grey };
	}
	else if (in.developerMode)
	{
		out.sectionControl = { "On", UiColour::Green };
	}
	else if (!connected && reportedOn > 0)
	{
		out.sectionControl = { "On, last state held", UiColour::Amber };
	}
	else if (!connected)
	{
		out.sectionControl = { "On, waiting for AgOpenGPS", UiColour::Grey };
	}
	else if (!in.sectionDemandArriving)
	{
		out.sectionControl = { "On, waiting for a field", UiColour::Grey };
	}
	else
	{
		out.sectionControl = { "On", UiColour::Green };
	}

	if (!connected)
	{
		out.field = { "Unknown", UiColour::Grey };
	}
	else if (!in.fieldName.empty())
	{
		out.field = { to_latin1(in.fieldName), UiColour::Green };
	}
	else if (in.sectionDemandArriving && !in.aogSendsFieldName)
	{
		out.field = { "Open", UiColour::Green };
	}
	else
	{
		out.field = { "None open", UiColour::Grey };
	}

	if (in.workingWithoutTask)
	{
		out.task = { "None, work not recorded", UiColour::Amber };
	}
	else if (in.taskRunning)
	{
		out.task = { "Running", UiColour::Green };
	}
	else if (in.sectionDemandArriving && !in.aogSendsFieldName)
	{
		out.task = { "Not recorded", UiColour::Grey };
	}
	else
	{
		out.task = { "None running", UiColour::Grey };
	}

	if (!connected || !in.xteRaw)
	{
		out.guidance = { "Unknown", UiColour::Grey };
	}
	else if (XTE_NO_LINE == *in.xteRaw)
	{
		out.guidance = { "No guidance line", UiColour::Grey };
	}
	else if (XTE_AUTOSTEER_OFF == *in.xteRaw)
	{
		out.guidance = { "Autosteer off", UiColour::Grey };
	}
	else
	{
		out.guidance = { guidance_text(*in.xteRaw), UiColour::Green };
	}

	if (!in.implementPresent)
	{
		out.sectionsOn = { "None connected", UiColour::Grey };
	}
	else
	{
		out.sectionsOn.text = std::to_string(reportedOn) + " of " + std::to_string(in.sectionCount);
		out.sectionsOn.colour = mismatched > 0 ? UiColour::Red : (reportedOn > 0 ? UiColour::Green : UiColour::Grey);
	}

	const bool anyRed = (!in.developerMode && UiColour::Red == out.aog.colour) || UiColour::Red == out.sectionControl.colour || UiColour::Red == out.sectionsOn.colour;
	const bool fault = anyRed || in.workingWithoutDemand || !in.tcAddressOk || in.tecuClaimFailed;
	if (in.developerMode)
	{
		// Named even on a fault: on a 16-colour VT the navy bar can look like the normal dark one
		out.header = { "Developer", fault ? UiColour::Red : UiColour::Amber };
	}
	else if (fault)
	{
		out.header = { "Problem", UiColour::Red };
	}
	else if (in.workingWithoutTask)
	{
		out.header = { "No task", UiColour::Amber };
	}
	else if (in.sectionControlOn && connected && reportedOn > 0)
	{
		out.header = { "Working", UiColour::Green };
	}
	else if (connected && in.implementPresent)
	{
		out.header = { "Ready", UiColour::Green };
	}
	else
	{
		out.header = { "Waiting", UiColour::Grey };
	}

	if (!in.tcAddressOk)
	{
		out.problem = "This task controller could not\nclaim an address. Implements\ncannot connect to it.\nSee the Devices page.";
	}
	else if (lostAlarm && reportedOnAnywhere > 0)
	{
		out.problem = std::string("AgOpenGPS stopped sending.\n") + (in.otherSectionsOn > 0 ? "Implements report " : "Implement reports ") + std::to_string(reportedOnAnywhere) + (1 == reportedOnAnywhere ? " section on." : " sections on.") + "\nCheck AgIO and the cable.";
	}
	else if (mismatched > 0)
	{
		out.problem = mismatch_problem(in.sections, in.developerMode);
	}
	else if (in.workingWithoutDemand && connected && !in.sectionDemandArriving)
	{
		out.problem = "The implement is working, but\nno field is open in AgOpenGPS.\nThe work is not recorded.";
	}
	else if (in.workingWithoutDemand)
	{
		out.problem = "The implement is working, but\nAgOpenGPS asks for no sections.\nIs section Auto on in AgOpenGPS?";
	}
	else if (!in.developerMode && ignored)
	{
		out.problem = "AgOpenGPS is on another subnet.\nSent from: " + in.aogIgnoredSender + "\nListening on: " + in.aogSubnet + ".x\nSet the subnet in AgIO.";
	}
	else if (lostAlarm && !in.pcOnAogSubnet)
	{
		out.problem = in.pcAddress.empty() ? "AgOpenGPS stopped sending.\nThis PC has no network address.\nCheck the cable and the subnet\nin AgIO." : "AgOpenGPS stopped sending.\nThis PC is " + in.pcAddress + ", not\non " + in.aogSubnet + ".x. Check the\ncable and the subnet in AgIO.";
	}
	else if (lostAlarm)
	{
		out.problem = "AgOpenGPS stopped sending.\nCheck AgIO and the network cable.";
	}
	else if (in.tecuClaimFailed)
	{
		out.problem = "The Tractor ECU could not claim\naddress 240. Implements get no\nspeed from this task controller.\nSee the Devices page.";
	}

	if (out.problem.empty())
	{
		if (in.developerMode && in.implementPresent && !in.sectionControlOn)
		{
			out.homeHint = "Developer mode: section control is off,\nthe implement's own switches decide.";
		}
		else if (in.developerMode && in.implementPresent && !in.anySectionAsked)
		{
			out.homeHint = "Developer mode: the task controller asks\nfor no sections. Tap one on the Sections page.";
		}
		else if (in.developerMode)
		{
			out.homeHint = "Developer mode: AgOpenGPS sections\nand speed are ignored.";
			out.sectionsHint = "Developer mode: tap a section to switch it.";
		}
		else if (!connected)
		{
			if (in.pcOnAogSubnet)
			{
				out.homeHint = "Waiting for AgOpenGPS on " + in.aogSubnet + ".x.\nCheck that AgIO is running.";
			}
			else
			{
				out.homeHint = in.pcAddress.empty() ? "This PC has no network address.\nCheck the network cable and the subnet in AgIO." : "This PC is " + in.pcAddress + ", not on " + in.aogSubnet + ".x.\nCheck the network cable and the subnet in AgIO.";
			}
		}
		else if (in.implementPresent && in.workingWithoutTask)
		{
			out.homeHint = "The implement is working, but no task is running.\nOpen a field in AgOpenGPS to record the work.";
		}
		else if (!in.interruptedField.empty())
		{
			out.homeHint = "Task \"" + shorten(to_latin1(in.interruptedField), 32) + "\" was interrupted.\nOpen it in AgOpenGPS, or finish it on the Task page.";
		}
		else if (!in.implementPresent)
		{
			out.homeHint = "Waiting for an implement to connect.";
		}
		else if (0 == in.sectionCount)
		{
			out.homeHint = "It has no sections to control.";
		}
		else if (!in.sectionControlOn)
		{
			out.homeHint = "Section control is off: the implement's own\nswitches decide. Turn it on in AgOpenGPS.";
		}
		else if (!in.sectionDemandArriving)
		{
			out.homeHint = "Open a field in AgOpenGPS to start.";
		}
		else
		{
			if (!in.anySectionAsked && 0 == reportedOn)
			{
				out.homeHint = "Sections are off: AgOpenGPS asks for none\n(slow, reversing or already covered).";
				out.sectionsHint = out.homeHint;
			}
			else
			{
				out.homeHint = "Sections follow AgOpenGPS.";
				out.sectionsHint = "Filled is on, empty is off, as the implement reports.";
			}
			if (in.officeTasks > 0)
			{
				out.homeHint = "Office tasks for this field: " + std::to_string(in.officeTasks) + ".\nPick one under Task, Task list.";
			}
		}
		if (out.sectionsHint.empty())
		{
			out.sectionsHint = out.homeHint;
		}
	}
	return out;
}

std::vector<SectionView> SectionMismatchTracker::update(const std::vector<bool> &setpointOn, const std::vector<bool> &actualOn, bool checking, std::uint32_t nowMs, bool sectionControlOn)
{
	std::vector<SectionView> views(actualOn.size());
	if (!checking)
	{
		pairs_.clear();
		for (std::size_t i = 0; i < actualOn.size(); ++i)
		{
			views[i] = actualOn[i] ? (sectionControlOn ? SectionView::On : SectionView::Manual) : SectionView::Off;
		}
		return views;
	}

	pairs_.resize(actualOn.size(), Pair{ false, false, nowMs });
	for (std::size_t i = 0; i < actualOn.size(); ++i)
	{
		const bool setpoint = i < setpointOn.size() && setpointOn[i];
		const bool actual = actualOn[i];
		Pair &pair = pairs_[i];
		if (pair.setpoint != setpoint || pair.actual != actual)
		{
			pair = { setpoint, actual, nowMs };
		}
		const bool held = nowMs - pair.sinceMs >= HOLD_MS;
		if (setpoint == actual)
		{
			views[i] = actual ? SectionView::On : SectionView::Off;
		}
		else if (setpoint)
		{
			views[i] = held ? SectionView::ShouldBeOn : SectionView::Off;
		}
		else
		{
			views[i] = held ? SectionView::ShouldBeOff : SectionView::On;
		}
	}
	return views;
}

BarLayout layout_bar(std::uint8_t sections, std::uint16_t barWidth)
{
	BarLayout layout;
	const std::uint16_t n = std::min<std::uint16_t>(sections, MAX_UI_SECTIONS);
	if (0 == n)
	{
		return layout;
	}
	layout.gap = n <= 8 ? 5 : (n <= 16 ? 4 : (n <= 32 ? 2 : 1));
	layout.width = static_cast<std::uint16_t>((barWidth - layout.gap * (n - 1)) / n);
	const int x0 = (barWidth - (n * layout.width + (n - 1) * layout.gap)) / 2;
	layout.numbersInside = layout.width >= 24;
	const int labelStep = n <= 32 ? 4 : 8;
	for (int i = 0; i < n; ++i)
	{
		layout.x.push_back(static_cast<std::int16_t>(x0 + i * (layout.width + layout.gap)));
		const int number = i + 1;
		const bool labelled = 1 == number || n == number || (0 == number % labelStep && n - number > 2);
		layout.labelBelow.push_back(!layout.numbersInside && labelled);
	}
	return layout;
}

TapLayout layout_taps(const BarLayout &bar)
{
	static constexpr std::int16_t NUMBER_WIDTH = 24;
	TapLayout layout;
	layout.barWidth = bar.width;
	if (bar.numbersInside)
	{
		layout.barWidth = static_cast<std::uint16_t>(bar.width - TAP_BUTTON_BORDER);
		layout.numberX = static_cast<std::int16_t>((layout.barWidth - NUMBER_WIDTH) / 2);
		layout.numberY = 12;
		layout.largeNumbers = layout.barWidth >= NUMBER_WIDTH;
	}
	else
	{
		layout.layerY = 134;
	}
	return layout;
}

std::size_t implement_page(const std::vector<std::uint64_t> &names, std::uint64_t shown)
{
	const auto found = std::find(names.begin(), names.end(), shown);
	return found == names.end() ? 0 : static_cast<std::size_t>(found - names.begin());
}

std::uint64_t implement_to_show(const std::vector<std::uint64_t> &names, std::uint64_t picked, std::uint64_t shown)
{
	if (std::find(names.begin(), names.end(), picked) != names.end())
	{
		return picked;
	}
	return names.empty() ? shown : names[implement_page(names, shown)];
}

std::uint64_t next_implement(const std::vector<std::uint64_t> &names, std::uint64_t shown)
{
	return names.empty() ? shown : names[(implement_page(names, shown) + 1) % names.size()];
}

void EventList::add(UiEvent event)
{
	rows_.push_front(std::move(event));
	if (rows_.size() > CAPACITY)
	{
		rows_.pop_back();
	}
}

void EventList::resolve(const std::string &key)
{
	for (UiEvent &event : rows_)
	{
		if (event.activeKey == key)
		{
			event.active = false;
		}
	}
}

const std::deque<UiEvent> &EventList::rows() const
{
	return rows_;
}

std::string implement_event_key(const std::string &kind, std::uint64_t name)
{
	return kind + ":" + std::to_string(name);
}

std::string to_latin1(std::string_view utf8)
{
	std::string out;
	std::size_t i = 0;
	const auto isContinuation = [&](std::size_t at) { return at < utf8.size() && (static_cast<unsigned char>(utf8[at]) & 0xC0) == 0x80; };
	while (i < utf8.size())
	{
		const auto lead = static_cast<unsigned char>(utf8[i]);
		if (lead < 0x80)
		{
			out += static_cast<char>(lead);
			++i;
		}
		else if (lead >= 0xC2 && lead <= 0xDF && isContinuation(i + 1))
		{
			const unsigned codePoint = ((lead & 0x1Fu) << 6) | (static_cast<unsigned char>(utf8[i + 1]) & 0x3Fu);
			out += codePoint <= 0xFF ? static_cast<char>(codePoint) : '?';
			i += 2;
		}
		else
		{
			const std::size_t length = lead >= 0xF0 && lead <= 0xF4 ? 4 : (lead >= 0xE0 && lead <= 0xEF ? 3 : 0);
			bool valid = length > 0;
			for (std::size_t k = 1; k < length; ++k)
			{
				valid = valid && isContinuation(i + k);
			}
			out += '?';
			i += valid ? length : 1;
		}
	}
	return out;
}

std::string shorten(std::string text, std::size_t capacity)
{
	if (text.size() > capacity)
	{
		const std::size_t dots = std::min<std::size_t>(capacity, 2);
		text.resize(capacity - dots);
		text.append(dots, '.');
	}
	return text;
}

std::string format_speed(std::int32_t mmPerS)
{
	const long long absolute = std::abs(static_cast<long long>(mmPerS));
	const long long tenths = (absolute * 36 + 500) / 1000;
	return std::string(mmPerS < 0 && tenths > 0 ? "Rev " : "") + std::to_string(tenths / 10) + "." + std::to_string(tenths % 10) + " km/h";
}

std::string format_metres(std::int32_t mm)
{
	const long long absolute = std::abs(static_cast<long long>(mm));
	const long long cm = (absolute + 5) / 10;
	char text[32];
	std::snprintf(text, sizeof(text), "%s%lld.%02lld m", mm < 0 && cm > 0 ? "-" : "", cm / 100, cm % 100);
	return text;
}

std::string working_width_text(std::int32_t widthMm, std::int32_t defaultWidthMm)
{
	if (widthMm > 0)
	{
		return "Working width " + format_metres(widthMm) + (defaultWidthMm > 0 ? ", default " + format_metres(defaultWidthMm) : "");
	}
	return defaultWidthMm > 0 ? "Default width " + format_metres(defaultWidthMm) : "";
}

std::string section_widths_text(const std::vector<std::int32_t> &widthsMm)
{
	if (widthsMm.empty() || std::any_of(widthsMm.begin(), widthsMm.end(), [](std::int32_t width) { return width <= 0; }))
	{
		return "";
	}
	auto number = [](std::int32_t mm) {
		std::string text = format_metres(mm);
		return text.substr(0, text.size() - 2); // without " m"
	};
	std::string text;
	for (std::size_t i = 0; i < widthsMm.size();)
	{
		std::size_t count = 1;
		while (i + count < widthsMm.size() && widthsMm[i + count] == widthsMm[i])
		{
			count++;
		}
		text += (text.empty() ? "" : ", ") + (count > 1 ? std::to_string(count) + " x " : std::string()) + number(widthsMm[i]);
		i += count;
	}
	return text + " m";
}

std::string sections_width_text(std::int32_t widthMm, const std::vector<std::int32_t> &widthsMm, std::size_t maxLength)
{
	const std::string total = working_width_text(widthMm, 0);
	const std::string each = section_widths_text(widthsMm);
	if (each.empty())
	{
		return total;
	}
	const std::string combined = total.empty() ? "Sections " + each : total + ": " + each;
	return combined.size() <= maxLength ? combined : total;
}

std::string implement_name_without_designator(const std::string &softwareVersion, std::uint8_t deviceClass)
{
	std::string software = softwareVersion.substr(0, softwareVersion.find(','));
	const auto first = software.find_first_not_of(' ');
	const auto last = software.find_last_not_of(' ');
	software = (std::string::npos == first) ? "" : software.substr(first, last - first + 1);
	std::string deviceClassName = device_class_name(deviceClass);
	if (software.empty())
	{
		return deviceClassName;
	}
	std::transform(deviceClassName.begin(), deviceClassName.end(), deviceClassName.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return software + " (" + deviceClassName + ")";
}

const char *device_class_name(std::uint8_t deviceClass)
{
	static constexpr std::array<const char *, 28> NAMES = { "Implement", "Tractor", "Primary tillage", "Secondary tillage", "Seeder", "Spreader", "Sprayer", "Harvester", "Root harvester", "Forage harvester", "Irrigation", "Trailer", "Farmyard", "Auxiliary unit", "Special crops", "Municipal", "Skidder", "Sensor system", "Implement", "Timber harvester", "Forwarder", "Timber loader", "Timber processor", "Mulcher", "Utility vehicle", "Slurry applicator", "Feeder mixer", "Weeder" };
	return deviceClass < NAMES.size() ? NAMES[deviceClass] : NAMES[0];
}

namespace
{
	// NAME function codes (ISO 11783-1 Annex B). Codes up to 127 mean the same everywhere;
	// codes above 127 depend on the industry group and device class: 130 and 134 are only
	// TC and Tractor ECU in industry group 2 (agriculture), device class 0 (non-specific).
	constexpr std::uint8_t FUNCTION_VT = 29;
	constexpr std::uint8_t FUNCTION_TC = 130;
	constexpr std::uint8_t FUNCTION_TECU = 134;
	constexpr std::uint8_t INDUSTRY_GROUP_AGRICULTURE = 2;
	constexpr std::uint8_t DEVICE_CLASS_NON_SPECIFIC = 0;

	bool has_class_0_function(const BusDevice &device, std::uint8_t functionCode)
	{
		return functionCode == device.functionCode && INDUSTRY_GROUP_AGRICULTURE == device.industryGroup && DEVICE_CLASS_NON_SPECIFIC == device.deviceClass;
	}

	bool is_task_controller(const BusDevice &device)
	{
		return has_class_0_function(device, FUNCTION_TC);
	}

	bool is_tractor_ecu(const BusDevice &device)
	{
		return has_class_0_function(device, FUNCTION_TECU);
	}

	/// The primary TC (ISO 11783-10) and the primary Tractor ECU (ISO 11783-9) have function instance 0
	bool is_primary(const BusDevice &device)
	{
		return 0 == device.functionInstance;
	}

	DevicePicture class_picture(std::uint8_t deviceClass)
	{
		switch (deviceClass)
		{
			case 1:
				return DevicePicture::Tractor;
			case 2:
			case 3:
				return DevicePicture::Cultivator;
			case 4:
				return DevicePicture::Seeder;
			case 5:
				return DevicePicture::Spreader;
			case 6:
				return DevicePicture::Sprayer;
			default:
				return DevicePicture::Implement;
		}
	}

	std::string maker_text(std::uint16_t manufacturer)
	{
		const std::string name = manufacturer_name(manufacturer);
		return name.empty() ? "maker " + std::to_string(manufacturer) : name;
	}

	std::string address_text(const BusDevice &device)
	{
		return "Address " + std::to_string(device.address) + " · " + maker_text(device.manufacturer);
	}

	template<typename Is>
	const BusDevice *primary_of(const std::vector<BusDevice> &devices, Is is)
	{
		const auto found = std::find_if(devices.begin(), devices.end(), [&](const BusDevice &device) { return is(device) && is_primary(device); });
		return found == devices.end() ? nullptr : &*found;
	}
} // namespace

std::string manufacturer_name(std::uint16_t manufacturer)
{
	switch (manufacturer)
	{
		case 33:
			return "John Deere";
		case 89:
			return "Kverneland";
		case 104:
			return "Claas";
		case 348:
			return "Amazone";
		default:
			return "";
	}
}

std::vector<DeviceRow> device_rows(const DevicesInputs &in)
{
	std::vector<DeviceRow> rows;
	std::vector<BusDevice> others = in.others;
	std::sort(others.begin(), others.end(), [](const BusDevice &a, const BusDevice &b) { return a.address < b.address; });

	DeviceRow tc{ DevicePicture::TaskController, UiColour::Green, "Task controller", "", "", in.tcAddress };
	tc.lineA = in.tcAddress ? "This program · address " + std::to_string(*in.tcAddress) + " · TC version " + std::to_string(in.tcVersion) : "This program · could not claim an address";
	const BusDevice *primaryTc = primary_of(others, is_task_controller);
	if (!in.tcAddress)
	{
		tc.colour = UiColour::Red;
		tc.lineB = "Not primary";
	}
	else if (0 == in.tcFunctionInstance)
	{
		if (primaryTc)
		{
			// Our TC is always number 1, and other TCs come as number 1 from the factory too
			tc.colour = UiColour::Red;
			tc.lineB = "TC number 1 is also used by " + maker_text(primaryTc->manufacturer) + " at " + std::to_string(primaryTc->address);
		}
		else
		{
			tc.lineB = "Primary task controller";
		}
	}
	else
	{
		tc.colour = UiColour::Red;
		tc.lineB = primaryTc ? "Not primary: TC number 1 is " + maker_text(primaryTc->manufacturer) + " at " + std::to_string(primaryTc->address) : "Not primary: it is TC number " + std::to_string(in.tcFunctionInstance + 1);
	}
	rows.push_back(tc);

	DeviceRow tecu{ DevicePicture::Tractor, UiColour::Green, "Tractor ECU", "", "" };
	const BusDevice *primaryTecu = primary_of(others, is_tractor_ecu);
	switch (in.tecu)
	{
		case OwnTecu::Running:
			tecu.lineA = "This program · address " + std::to_string(PRIMARY_TECU_ADDRESS);
			tecu.address = PRIMARY_TECU_ADDRESS;
			break;
		case OwnTecu::TurnedOff:
			tecu.colour = UiColour::Grey;
			tecu.lineA = "This program: turned off in Settings";
			break;
		case OwnTecu::ClaimFailed:
			tecu.colour = UiColour::Red;
			tecu.lineA = "This program: could not claim an address";
			break;
		case OwnTecu::LostAddress:
			tecu.colour = UiColour::Red;
			tecu.lineA = "This program: lost address " + std::to_string(PRIMARY_TECU_ADDRESS) + " to another ECU";
			break;
		case OwnTecu::Claiming:
			tecu.colour = UiColour::Grey;
			tecu.lineA = "This program: claiming an address";
			break;
		case OwnTecu::Secondary:
			tecu.lineA = "This program · address " + std::to_string(in.tecuAddress) + " · fills in gaps";
			tecu.address = in.tecuAddress;
			break;
	}
	if (OwnTecu::Running == in.tecu)
	{
		tecu.lineB = "Primary Tractor ECU · sends " + in.speedText;
	}
	else if (primaryTecu)
	{
		tecu.lineB = "Primary: " + maker_text(primaryTecu->manufacturer) + " at address " + std::to_string(primaryTecu->address);
	}
	else
	{
		tecu.lineB = "No primary Tractor ECU on the bus";
	}
	rows.push_back(tecu);

	std::vector<ImplementEntry> implements = in.implements;
	std::sort(implements.begin(), implements.end(), [](const ImplementEntry &a, const ImplementEntry &b) { return a.address < b.address; });
	for (const auto &implement : implements)
	{
		// The tractor itself can connect too, to report its own values; its NAME says device class 0
		const bool isTractor = std::any_of(others.begin(), others.end(), [&](const BusDevice &device) { return device.address == implement.address && is_tractor_ecu(device); });
		DeviceRow row{ isTractor ? DevicePicture::Tractor : class_picture(implement.deviceClass), implement.fault.empty() ? UiColour::Green : UiColour::Red, implement.name, "", "", implement.address };
		row.lineA = (implement.fault.empty() ? std::string("Connected to this task controller") : implement.fault) + " · address " + std::to_string(implement.address);
		row.lineB = (isTractor ? std::string("Tractor") : device_class_name(implement.deviceClass)) + " · " + std::to_string(implement.sections) + (1 == implement.sections ? " section" : " sections") + (implement.software.empty() ? "" : " · software " + implement.software);
		rows.push_back(row);
	}

	if (in.vtAddress)
	{
		rows.push_back({ DevicePicture::Terminal, UiColour::Green, "Virtual terminal", "Address " + std::to_string(*in.vtAddress) + " · VT version " + in.vtVersion, in.vtScreen, in.vtAddress });
	}

	const auto isImplement = [&](std::uint8_t address) {
		return std::any_of(implements.begin(), implements.end(), [&](const ImplementEntry &implement) { return implement.address == address; });
	};
	for (const auto &device : others)
	{
		if (is_task_controller(device))
		{
			const bool primary = is_primary(device);
			rows.push_back({ DevicePicture::TaskController, primary ? UiColour::Amber : UiColour::Grey, "Other task controller", address_text(device) + " · TC number " + std::to_string(device.functionInstance + 1), primary ? "Primary task controller" : "Not primary", device.address });
		}
	}
	for (const auto &device : others)
	{
		if (is_tractor_ecu(device))
		{
			rows.push_back({ DevicePicture::Tractor, UiColour::Grey, "Other Tractor ECU", address_text(device) + " · instance " + std::to_string(device.functionInstance), is_primary(device) ? "Primary Tractor ECU" : "Not primary", device.address });
		}
	}
	for (const auto &device : others)
	{
		if (FUNCTION_VT == device.functionCode && in.vtAddress != device.address)
		{
			rows.push_back({ DevicePicture::Terminal, UiColour::Grey, "Other virtual terminal", address_text(device) + " · VT number " + std::to_string(device.functionInstance + 1), "Not used by this task controller", device.address });
		}
	}
	for (const auto &device : others)
	{
		if (!is_task_controller(device) && !is_tractor_ecu(device) && FUNCTION_VT != device.functionCode && !isImplement(device.address))
		{
			rows.push_back({ class_picture(device.deviceClass), UiColour::Grey, device_class_name(device.deviceClass), address_text(device) + " · function " + std::to_string(device.functionCode), "Not connected to this task controller", device.address });
		}
	}
	return rows;
}

std::size_t device_page_count(std::size_t rows)
{
	return std::max<std::size_t>(1, (rows + DEVICE_ROWS_PER_PAGE - 1) / DEVICE_ROWS_PER_PAGE);
}

std::string bus_number_text(std::uint8_t setting, std::uint8_t settingAtStart, std::uint8_t inUse, std::uint8_t automaticNext)
{
	const std::string number = std::to_string(inUse);
	if (setting != settingAtStart)
	{
		return "Number " + number + " is used until a restart";
	}
	if (0 == setting && automaticNext != inUse)
	{
		return "Number " + number + " is taken, restart for " + std::to_string(automaticNext);
	}
	return 0 == setting ? "Picked number " + number : "In use";
}

std::string tecu_setting_text(bool changed, std::optional<std::uint8_t> number)
{
	if (changed)
	{
		return "Applies after a restart";
	}
	if (!number)
	{
		return "Not running";
	}
	return "Number " + std::to_string(*number) + (1 == *number ? ": the primary" : ": adds what is missing");
}

std::string devices_title(std::size_t page, std::size_t pages)
{
	return pages > 1 ? "Devices " + std::to_string(page + 1) + "/" + std::to_string(pages) : "Devices";
}

namespace
{
	std::string section_range(const std::vector<std::uint8_t> &sections)
	{
		if (sections.empty())
		{
			return "";
		}
		const auto [low, high] = std::minmax_element(sections.begin(), sections.end());
		return (*low == *high) ? std::to_string(*low + 1) : std::to_string(*low + 1) + "-" + std::to_string(*high + 1);
	}

	std::string boom_label_text(const BoomInput &boom, std::size_t capacity)
	{
		constexpr std::size_t READABLE_NAME = 8;
		const std::string name = to_latin1(boom.label);
		const std::string numbers = " " + section_range(boom.sections);
		if (name.size() + numbers.size() <= capacity)
		{
			return name + numbers;
		}
		if (capacity >= READABLE_NAME + numbers.size())
		{
			return shorten(name, capacity - numbers.size()) + numbers;
		}
		return name.substr(0, capacity);
	}
} // namespace

BoomRowsLayout layout_boom_rows(const std::vector<BoomInput> &booms, const std::vector<CellGeometry> &geometry, std::uint16_t barWidth, std::uint16_t areaHeight)
{
	BoomRowsLayout layout;
	layout.booms = (std::min)(booms.size(), MAX_BOOM_ROWS);
	if (0 == layout.booms)
	{
		return layout;
	}

	// To scale when every shown section has an offset and a width
	std::int64_t left = 0;
	std::int64_t right = 0;
	bool toScale = true;
	bool first = true;
	std::optional<std::int32_t> firstWidth;
	for (std::size_t b = 0; b < layout.booms && toScale; ++b)
	{
		for (const std::uint8_t i : booms[b].sections)
		{
			if (i >= geometry.size() || !geometry[i].yOffset_mm || !geometry[i].width_mm || *geometry[i].width_mm <= 0)
			{
				toScale = false;
				break;
			}
			const std::int64_t l = static_cast<std::int64_t>(*geometry[i].yOffset_mm) * 2 - *geometry[i].width_mm;
			const std::int64_t r = static_cast<std::int64_t>(*geometry[i].yOffset_mm) * 2 + *geometry[i].width_mm;
			left = first ? l : (std::min)(left, l);
			right = first ? r : (std::max)(right, r);
			first = false;
			layout.unequalWidths = layout.unequalWidths || (firstWidth && *firstWidth != *geometry[i].width_mm);
			firstWidth = firstWidth ? firstWidth : geometry[i].width_mm;
		}
	}
	toScale = toScale && !first && right > left;
	layout.toScale = toScale;
	layout.unequalWidths = toScale && layout.unequalWidths;

	// Booms in a row: one after the other at the same known fore/aft offset, side by side without overlapping (a
	// spreader's halves). Dispensers over one strip share an offset too, but overlap, so they keep a row each.
	const auto spanOf = [&](std::size_t b) {
		std::pair<std::int64_t, std::int64_t> span{ 0, 0 };
		bool any = false;
		for (const std::uint8_t i : booms[b].sections)
		{
			const std::int64_t l = static_cast<std::int64_t>(*geometry[i].yOffset_mm) * 2 - *geometry[i].width_mm;
			const std::int64_t r = static_cast<std::int64_t>(*geometry[i].yOffset_mm) * 2 + *geometry[i].width_mm;
			span = any ? std::make_pair((std::min)(span.first, l), (std::max)(span.second, r)) : std::make_pair(l, r);
			any = true;
		}
		return span;
	};
	std::vector<std::vector<std::size_t>> rows;
	for (std::size_t b = 0; b < layout.booms; ++b)
	{
		const auto &x = booms[b].xOffset_mm;
		bool joins = toScale && !rows.empty() && x && booms[rows.back().back()].xOffset_mm == x && !booms[b].sections.empty();
		for (std::size_t k = 0; joins && k < rows.back().size(); ++k)
		{
			const auto a = spanOf(rows.back()[k]);
			const auto c = spanOf(b);
			joins = (c.second <= a.first) || (c.first >= a.second);
		}
		if (joins)
		{
			rows.back().push_back(b);
		}
		else
		{
			rows.push_back({ b });
		}
	}

	// What does not fit is left out, and counted for the warning
	if (rows.size() > MAX_BOOM_ROW_LINES)
	{
		rows.resize(MAX_BOOM_ROW_LINES);
	}
	layout.booms = 0;
	for (const auto &row : rows)
	{
		layout.booms += row.size();
	}

	constexpr int LABEL = 15;
	constexpr int SPACING = 4;
	const int pitch = (std::min)(48, areaHeight / static_cast<int>(rows.size()));
	const bool labelled = pitch >= 30;
	layout.height = static_cast<std::uint16_t>((std::max)(pitch - (labelled ? LABEL : 0) - SPACING, 2));

	for (std::size_t row = 0; row < rows.size(); ++row)
	{
		const auto top = static_cast<std::int16_t>(row * pitch);
		const auto cellsY = static_cast<std::int16_t>(top + (labelled ? LABEL : 0));
		layout.rowY.push_back(cellsY);
		std::size_t rowSections = 0;
		for (const std::size_t b : rows[row])
		{
			rowSections += booms[b].sections.size();
		}
		const std::int64_t gap = rowSections > 16 ? 1 : 3;

		struct Span
		{
			std::size_t boom;
			std::int64_t from;
			std::int64_t to;
		};
		std::vector<Span> spans;
		std::size_t n = 0;
		for (const std::size_t b : rows[row])
		{
			Span span{ b, barWidth, 0 };
			for (const std::uint8_t section : booms[b].sections)
			{
				if (layout.cells.size() >= MAX_UI_SECTIONS)
				{
					break;
				}
				std::int64_t x0;
				std::int64_t x1;
				if (toScale)
				{
					// Doubled millimetres keep the half widths exact
					const std::int64_t l = static_cast<std::int64_t>(*geometry[section].yOffset_mm) * 2 - *geometry[section].width_mm;
					const std::int64_t r = static_cast<std::int64_t>(*geometry[section].yOffset_mm) * 2 + *geometry[section].width_mm;
					x0 = ((l - left) * barWidth + (right - left) / 2) / (right - left);
					x1 = ((r - left) * barWidth + (right - left) / 2) / (right - left);
				}
				else
				{
					x0 = static_cast<std::int64_t>(n) * barWidth / static_cast<std::int64_t>(rowSections);
					x1 = static_cast<std::int64_t>(n + 1) * barWidth / static_cast<std::int64_t>(rowSections);
				}
				++n;
				BoomCell cell;
				cell.section = section;
				cell.x = static_cast<std::int16_t>(x0 + (gap > 1 ? 1 : 0));
				cell.y = cellsY;
				cell.width = static_cast<std::uint16_t>((std::max)(x1 - x0 - gap, static_cast<std::int64_t>(2)));
				layout.cells.push_back(cell);
				span.from = (std::min)(span.from, static_cast<std::int64_t>(cell.x));
				span.to = (std::max)(span.to, static_cast<std::int64_t>(cell.x + cell.width));
			}
			if (span.to > span.from)
			{
				spans.push_back(span);
			}
		}
		// Left to right, whatever order the DDOP lists them in
		std::sort(spans.begin(), spans.end(), [](const Span &a, const Span &b) { return a.from < b.from; });
		for (std::size_t k = 0; k < spans.size(); ++k)
		{
			if (labelled)
			{
				// The label may run on over the gap to the next boom
				const std::int64_t room = ((k + 1 < spans.size()) ? spans[k + 1].from - 4 : static_cast<std::int64_t>(barWidth)) - spans[k].from;
				const auto chars = (std::min)(static_cast<std::size_t>((std::max)(room, static_cast<std::int64_t>(0)) / BOOM_LABEL_CHAR_WIDTH), BOOM_LABEL_LENGTH);
				layout.labels.push_back({ boom_label_text(booms[spans[k].boom], chars), static_cast<std::int16_t>(spans[k].from), top });
			}
			if (k > 0)
			{
				const auto x = static_cast<std::int16_t>((spans[k - 1].to + spans[k].from) / 2 - 1);
				layout.separators.push_back({ x, top, static_cast<std::uint16_t>(cellsY - top + layout.height) });
			}
		}
	}

	std::size_t total = 0;
	for (const auto &boom : booms)
	{
		total += boom.sections.size();
	}
	layout.hiddenSections = total - (std::min)(total, layout.cells.size());

	for (std::size_t row = 0; row + 1 < rows.size(); ++row)
	{
		const auto &a = booms[rows[row].front()].xOffset_mm;
		const auto &b = booms[rows[row + 1].front()].xOffset_mm;
		BoomGap gapText;
		gapText.text = (a && b && *a != *b) ? format_metres(std::abs(*a - *b)) : "";
		// Between this row's cells and the next row's
		gapText.y = static_cast<std::int16_t>((layout.rowY[row] + layout.height + layout.rowY[row + 1]) / 2 - 7);
		layout.gaps.push_back(gapText);
	}
	return layout;
}

bool shows_boom_rows(const BoomRowsLayout &layout, bool developerMode)
{
	return !developerMode && 0 == layout.hiddenSections && (layout.booms > 1 || layout.unequalWidths);
}

std::string hidden_sections_text(std::size_t hidden, std::size_t total)
{
	if (0 == hidden)
	{
		return "";
	}
	return "Some sections are hidden: " + std::to_string(total - (std::min)(hidden, total)) + " of " + std::to_string(total) + " shown";
}

std::int16_t mount_side_offset(std::int32_t sideShiftMm)
{
	constexpr std::int32_t MAX = 8;
	constexpr std::int32_t MIN = 3;
	if (std::abs(sideShiftMm) < 50)
	{
		return 0;
	}
	const std::int32_t px = (std::clamp)(std::abs(sideShiftMm) / 100, MIN, MAX);
	return static_cast<std::int16_t>(sideShiftMm > 0 ? px : -px);
}

MountKind mount_kind(std::optional<std::int32_t> connectorType, std::optional<std::int32_t> hitchToBoomMm)
{
	// DDI 157: 1 drawbar, 2 three-point semi-mounted (runs on its own wheels), 4 hitch hook, 5 clevis,
	// 6 piton, 7 CUNA, 8 ball, 10 pivot wagon hitch are towed; 3 is three-point mounted, 0 unknown,
	// 9 self-propelled
	if (connectorType)
	{
		switch (*connectorType)
		{
			case 1:
			case 2:
			case 4:
			case 5:
			case 6:
			case 7:
			case 8:
			case 10:
				return MountKind::Trailed;
			default:
				break;
		}
	}
	return (hitchToBoomMm && *hitchToBoomMm > 0) ? MountKind::Front : MountKind::Rear;
}

MountLayout layout_mount(MountKind kind, std::optional<std::int32_t> hitchToBoomMm, std::optional<std::int32_t> hitchToWheelMm)
{
	constexpr std::int16_t TRACTOR = 56;
	constexpr std::int16_t BOX = 36;
	constexpr auto HITCH = static_cast<std::int16_t>(MOUNT_HITCH_WIDTH);
	constexpr std::int16_t GAP = 4;
	constexpr auto WIDTH = static_cast<std::int16_t>(MOUNT_DIAGRAM_WIDTH);
	const std::string distance = hitchToBoomMm ? format_metres(std::abs(*hitchToBoomMm)) : "";
	MountLayout layout;
	switch (kind)
	{
		case MountKind::Front:
			layout.boxX = 0;
			layout.tractorX = WIDTH - TRACTOR;
			layout.line1X = BOX + GAP;
			layout.line1Width = static_cast<std::uint16_t>(layout.tractorX - GAP - layout.line1X);
			layout.text1 = distance;
			break;
		case MountKind::Rear:
			layout.tractorX = 0;
			layout.boxX = WIDTH - BOX;
			layout.line1X = TRACTOR + GAP;
			layout.line1Width = static_cast<std::uint16_t>(layout.boxX - GAP - layout.line1X);
			layout.text1 = distance;
			break;
		case MountKind::Trailed:
		{
			layout.tractorX = 0;
			layout.boxX = WIDTH - BOX;
			layout.line1X = TRACTOR + GAP;
			const bool wheel = hitchToBoomMm && hitchToWheelMm && std::abs(*hitchToWheelMm) < std::abs(*hitchToBoomMm);
			// With a wheel the first line is short, so the two distances after the hitch each get a text's width
			const auto hitchX = static_cast<std::int16_t>(layout.line1X + (wheel ? 20 : 60));
			layout.hitchX = hitchX;
			layout.line1Width = static_cast<std::uint16_t>(hitchX - GAP - layout.line1X);
			layout.line2X = static_cast<std::int16_t>(hitchX + HITCH + GAP);
			if (!wheel)
			{
				layout.line2Width = static_cast<std::uint16_t>(layout.boxX - GAP - layout.line2X);
				layout.text2 = distance;
				break;
			}
			constexpr auto WHEEL = static_cast<std::int16_t>(MOUNT_WHEEL_WIDTH);
			const auto room = static_cast<std::int16_t>(layout.boxX - GAP - layout.line2X - 2 * GAP - WHEEL);
			layout.line2Width = static_cast<std::uint16_t>(room / 2);
			layout.wheelX = static_cast<std::int16_t>(layout.line2X + layout.line2Width + GAP);
			layout.line3X = static_cast<std::int16_t>(*layout.wheelX + WHEEL + GAP);
			layout.line3Width = static_cast<std::uint16_t>(layout.boxX - GAP - layout.line3X);
			layout.text2 = format_metres(std::abs(*hitchToWheelMm));
			layout.text3 = format_metres(std::abs(*hitchToBoomMm) - std::abs(*hitchToWheelMm));
			break;
		}
	}
	return layout;
}
