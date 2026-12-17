#include "ui_status.hpp"

#include "AOG_TC.iop.h"

#include <algorithm>
#include <array>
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
	out.alarm = lostAlarm && in.sectionControlOn && reportedOn > 0;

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
		out.problem = "This task controller could not\nclaim address 247. Another device\nmay use it.\nSee the Devices page.";
	}
	else if (lostAlarm && reportedOn > 0)
	{
		out.problem = "AgOpenGPS stopped sending.\nImplement reports " + std::to_string(reportedOn) + (1 == reportedOn ? " section on." : " sections on.") + "\nCheck AgIO and the cable.";
	}
	else if (mismatched > 0)
	{
		out.problem = mismatch_problem(in.sections, in.developerMode);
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
		else if (!in.implementPresent)
		{
			out.homeHint = "Waiting for an implement to connect.";
		}
		else if (!in.sectionControlOn)
		{
			out.homeHint = "Section control is off: the implement's own\nswitches decide. Turn it on in AgOpenGPS.";
		}
		else if (!in.sectionDemandArriving)
		{
			out.homeHint = "Open a field in AgOpenGPS to start.";
		}
		else if (!in.anySectionAsked && 0 == reportedOn)
		{
			out.homeHint = "Sections are off: AgOpenGPS asks for none\n(slow, reversing or already covered).";
		}
		else
		{
			out.homeHint = "Sections follow AgOpenGPS.";
			out.sectionsHint = "Filled is on, empty is off, as the implement reports.";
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

std::string offset_text(std::optional<std::int32_t> boomX, std::optional<std::int32_t> boomY, std::optional<std::int32_t> connectorX)
{
	if (!boomX)
	{
		return "Offset not given";
	}
	const std::int32_t x = *boomX - connectorX.value_or(0);
	const char *reference = connectorX ? "hitch" : "reference point";
	std::string text;
	if (0 == x)
	{
		text = std::string("At ") + reference;
	}
	else
	{
		text = format_metres(std::abs(x)) + (x < 0 ? " behind " : " ahead of ") + reference;
	}
	if (boomY)
	{
		text += "\n" + (0 == *boomY ? std::string("centred") : format_metres(std::abs(*boomY)) + (*boomY > 0 ? " right" : " left"));
	}
	return text;
}

const char *device_class_name(std::uint8_t deviceClass)
{
	static constexpr std::array<const char *, 28> NAMES = { "Implement", "Tractor", "Primary tillage", "Secondary tillage", "Seeder", "Spreader", "Sprayer", "Harvester", "Root harvester", "Forage harvester", "Irrigation", "Trailer", "Farmyard", "Auxiliary unit", "Special crops", "Municipal", "Skidder", "Sensor system", "Implement", "Timber harvester", "Forwarder", "Timber loader", "Timber processor", "Mulcher", "Utility vehicle", "Slurry applicator", "Feeder mixer", "Weeder" };
	return deviceClass < NAMES.size() ? NAMES[deviceClass] : NAMES[0];
}
