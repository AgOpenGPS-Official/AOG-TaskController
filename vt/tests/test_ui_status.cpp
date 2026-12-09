/**
 * @brief Unit tests for the VT status logic: rows, header, problems, section mismatch, bar layout, events and text helpers.
 *
 * Returns 0 when every assertion passes, 1 otherwise.
 */

#include "AOG_TC.iop.h"
#include "ui_status.hpp"

#include <cstdio>
#include <sstream>

static int failures = 0;

static void check(bool condition, const char *label)
{
	if (!condition)
	{
		std::fprintf(stderr, "  FAIL: %s\n", label);
		++failures;
	}
}

static void check_text(const std::string &actual, const std::string &expected, const char *label)
{
	if (actual != expected)
	{
		std::fprintf(stderr, "  FAIL: %s: got \"%s\", expected \"%s\"\n", label, actual.c_str(), expected.c_str());
		++failures;
	}
}

static void check_row(const UiRow &row, const std::string &text, UiColour colour, const char *label)
{
	check_text(row.text, text, label);
	check(colour == row.colour, label);
}

static UiInputs working_inputs()
{
	UiInputs in;
	in.aogSilentMs = 100;
	in.aogSendsFieldName = true;
	in.fieldName = "North";
	in.sectionDemandArriving = true;
	in.xteRaw = 3000;
	in.implementPresent = true;
	in.implementName = "Planter";
	in.sectionCount = 6;
	in.sections.assign(6, SectionView::Off);
	in.sectionControlOn = true;
	return in;
}

static void test_aog_row()
{
	std::printf("test_aog_row\n");

	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).aog, "Connected", UiColour::Green, "connected");
	in.aogSilentMs.reset();
	check_row(compute_ui_status(in).aog, "No data yet", UiColour::Grey, "never seen");
	in.aogSilentMs = 8000;
	check_row(compute_ui_status(in).aog, "No data for 8 s", UiColour::Red, "silent 8 s");
	in.aogSilentMs = 150'000;
	check_row(compute_ui_status(in).aog, "No data for 99+ s", UiColour::Red, "silent over 99 s");
	in.aogSilentMs = 2999;
	check_row(compute_ui_status(in).aog, "Connected", UiColour::Green, "2999 ms is still connected");
}

static void test_implement_row()
{
	std::printf("test_implement_row\n");

	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).implement, "Planter", UiColour::Green, "implement name");
	in.implementName = "\xE6\x92\xAD\xE7\xA7\x8D\xE6\x9C\xBA";
	check_row(compute_ui_status(in).implement, "???", UiColour::Green, "implement name goes through to_latin1");
	in.implementName.clear();
	check_row(compute_ui_status(in).implement, "Implement", UiColour::Green, "empty name");
	in.implementPresent = false;
	check_row(compute_ui_status(in).implement, "None connected", UiColour::Grey, "no implement");
}

static void test_section_control_row()
{
	std::printf("test_section_control_row\n");

	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).sectionControl, "On", UiColour::Green, "on");

	in.sectionDemandArriving = false;
	check_row(compute_ui_status(in).sectionControl, "On, waiting for a field", UiColour::Grey, "no PGN 229");
	in.sectionDemandArriving = true;

	in.aogSilentMs = 8000;
	check_row(compute_ui_status(in).sectionControl, "On, waiting for AgOpenGPS", UiColour::Grey, "lost, none on");
	in.aogSilentMs.reset();
	check_row(compute_ui_status(in).sectionControl, "On, waiting for AgOpenGPS", UiColour::Grey, "never seen, none on");
	in.aogSilentMs = 8000;
	in.sections[1] = SectionView::On;
	check_row(compute_ui_status(in).sectionControl, "On, last state held", UiColour::Amber, "lost, one on");
	in.aogSilentMs = 100;

	in.sectionControlOn = false;
	check_row(compute_ui_status(in).sectionControl, "Off", UiColour::Grey, "off");
	in.sectionControlOn = true;

	in.sections[2] = SectionView::ShouldBeOn;
	check_row(compute_ui_status(in).sectionControl, "Section 3 not following", UiColour::Red, "one mismatch");
	in.sectionControlOn = false;
	check_row(compute_ui_status(in).sectionControl, "Section 3 not following", UiColour::Red, "mismatch beats off");
	in.sectionControlOn = true;
	in.sections[4] = SectionView::ShouldBeOff;
	check_row(compute_ui_status(in).sectionControl, "2 sections not following", UiColour::Red, "both kinds are counted");

	in.sectionCount = 0;
	check_row(compute_ui_status(in).sectionControl, "No sections", UiColour::Grey, "no sections");
	in.implementPresent = false;
	check_row(compute_ui_status(in).sectionControl, "None connected", UiColour::Grey, "no implement");
}

static void test_field_row()
{
	std::printf("test_field_row\n");

	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).field, "North", UiColour::Green, "name");
	in.fieldName.clear();
	in.aogSendsFieldName = false;
	check_row(compute_ui_status(in).field, "Open", UiColour::Green, "older AgOpenGPS with a field open");
	in.sectionDemandArriving = false;
	check_row(compute_ui_status(in).field, "None open", UiColour::Grey, "none open");
	in.aogSilentMs = 8000;
	in.fieldName = "North";
	check_row(compute_ui_status(in).field, "Unknown", UiColour::Grey, "lost");
	in.aogSilentMs.reset();
	check_row(compute_ui_status(in).field, "Unknown", UiColour::Grey, "never seen");
}

static void test_guidance_row()
{
	std::printf("test_guidance_row\n");

	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).guidance, "3 cm left of line", UiColour::Green, "left");
	in.xteRaw = -3000;
	check_row(compute_ui_status(in).guidance, "3 cm right of line", UiColour::Green, "right");
	in.xteRaw = 900;
	check_row(compute_ui_status(in).guidance, "On the line", UiColour::Green, "on the line");
	in.xteRaw = -900;
	check_row(compute_ui_status(in).guidance, "On the line", UiColour::Green, "on the line, negative");
	in.xteRaw = 3'200'000;
	check_row(compute_ui_status(in).guidance, "No guidance line", UiColour::Grey, "no line");
	in.xteRaw = 3'202'000;
	check_row(compute_ui_status(in).guidance, "Autosteer off", UiColour::Grey, "autosteer off");
	in.xteRaw.reset();
	check_row(compute_ui_status(in).guidance, "Unknown", UiColour::Grey, "none received");
	in.xteRaw = 3000;
	in.aogSilentMs = 8000;
	check_row(compute_ui_status(in).guidance, "Unknown", UiColour::Grey, "lost");
}

static void test_sections_on_row()
{
	std::printf("test_sections_on_row\n");

	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).sectionsOn, "0 of 6", UiColour::Grey, "none on");
	in.sections[0] = SectionView::On;
	in.sections[1] = SectionView::ShouldBeOff;
	check_row(compute_ui_status(in).sectionsOn, "2 of 6", UiColour::Red, "mismatch is red");
	in.sections[1] = SectionView::On;
	in.sections[3] = SectionView::On;
	check_row(compute_ui_status(in).sectionsOn, "3 of 6", UiColour::Green, "some on");
	check(3 == compute_ui_status(in).sectionsReportedOn, "reported on");
	in.sectionCount = 100;
	check_text(compute_ui_status(in).sectionsOn.text, "3 of 100", "count past 64 is shown");
	in.implementPresent = false;
	check_row(compute_ui_status(in).sectionsOn, "None connected", UiColour::Grey, "no implement");
}

static void test_header()
{
	std::printf("test_header\n");

	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).header, "Ready", UiColour::Green, "ready");
	in.sections[0] = SectionView::On;
	check_row(compute_ui_status(in).header, "Working", UiColour::Green, "working");
	in.testSpeedMmPerS = 2500;
	check_row(compute_ui_status(in).header, "Test speed", UiColour::Amber, "test speed beats working");
	in.aogSilentMs = 8000;
	check_row(compute_ui_status(in).header, "Problem", UiColour::Red, "problem beats test speed");

	in = working_inputs();
	in.sectionControlOn = false;
	in.sections[0] = SectionView::On;
	check_row(compute_ui_status(in).header, "Ready", UiColour::Green, "section control off is ready");
	in.aogSilentMs.reset();
	check_row(compute_ui_status(in).header, "Waiting", UiColour::Grey, "never seen is waiting");
	in = working_inputs();
	in.implementPresent = false;
	check_row(compute_ui_status(in).header, "Waiting", UiColour::Grey, "no implement is waiting");

	in = working_inputs();
	in.tecuClaimFailed = true;
	check_row(compute_ui_status(in).header, "Problem", UiColour::Red, "TECU claim failure alone");
	in = working_inputs();
	in.tcAddressOk = false;
	check_row(compute_ui_status(in).header, "Problem", UiColour::Red, "TC address failure alone");
	in = working_inputs();
	in.sections[0] = SectionView::On;
	in.workingWithoutDemand = true;
	check_row(compute_ui_status(in).header, "Problem", UiColour::Red, "working without demand alone");
}

static void test_problem_order()
{
	std::printf("test_problem_order\n");

	UiInputs in = working_inputs();
	check_text(compute_ui_status(in).problem, "", "no problem");

	in.tecuClaimFailed = true;
	check_text(compute_ui_status(in).problem, "The Tractor ECU could not claim\naddress 240. Implements get no\nspeed from this task controller.", "TECU");
	in.aogSilentMs = 8000;
	check_text(compute_ui_status(in).problem, "AgOpenGPS stopped sending.\nCheck AgIO and the network cable.", "lost beats TECU");
	in.workingWithoutDemand = true;
	check_text(compute_ui_status(in).problem, "The implement is working, but\nAgOpenGPS asks for no sections.\nIs section Auto on in AgOpenGPS?", "working without demand beats lost");
	in.sections[2] = SectionView::ShouldBeOn;
	check_text(compute_ui_status(in).problem, "Section 3 reports off, but\nAgOpenGPS asks for it on. Check\nthe implement's section switches.", "mismatch beats working without demand");
	in.sections[0] = SectionView::On;
	check_text(compute_ui_status(in).problem, "AgOpenGPS stopped sending.\nImplement reports 1 section on.\nCheck AgIO and the cable.", "lost with a section on beats mismatch");
	in.sections[1] = SectionView::On;
	check_text(compute_ui_status(in).problem, "AgOpenGPS stopped sending.\nImplement reports 2 sections on.\nCheck AgIO and the cable.", "lost with two sections on");
	in.tcAddressOk = false;
	check_text(compute_ui_status(in).problem, "This task controller could not\nclaim address 247. Another device\nmay use it.", "TC address beats everything");

	in = working_inputs();
	in.aogSilentMs.reset();
	check_text(compute_ui_status(in).problem, "", "never seen is not a problem");
}

static void test_mismatch_text()
{
	std::printf("test_mismatch_text\n");

	UiInputs in = working_inputs();
	in.sections[2] = SectionView::ShouldBeOn;
	check_text(compute_ui_status(in).problem, "Section 3 reports off, but\nAgOpenGPS asks for it on. Check\nthe implement's section switches.", "one section, should be on");

	in.sections[4] = SectionView::ShouldBeOn;
	check_text(compute_ui_status(in).problem, "Sections 3, 5 report off, but\nAgOpenGPS asks for them on. Check\nthe implement's section switches.", "two sections");

	in.sections[0] = SectionView::ShouldBeOn;
	in.sections[5] = SectionView::ShouldBeOn;
	check_text(compute_ui_status(in).problem, "4 sections report off, but\nAgOpenGPS asks for them on. Check\nthe implement's section switches.", "four sections");

	in = working_inputs();
	in.sections[0] = SectionView::ShouldBeOn;
	in.sections[2] = SectionView::ShouldBeOn;
	in.sections[4] = SectionView::ShouldBeOn;
	check_text(compute_ui_status(in).problem, "3 sections report off, but\nAgOpenGPS asks for them on. Check\nthe implement's section switches.", "exactly three sections");

	in = working_inputs();
	in.sections[2] = SectionView::ShouldBeOff;
	in.sections[4] = SectionView::ShouldBeOff;
	check_text(compute_ui_status(in).problem, "Sections 3, 5 report on, but\nAgOpenGPS asks for them off. Check\nthe implement's section switches.", "two sections, should be off");

	in = working_inputs();
	in.sections[1] = SectionView::ShouldBeOff;
	check_text(compute_ui_status(in).problem, "Section 2 reports on, but\nAgOpenGPS asks for it off. Check\nthe implement's section switches.", "one section, should be off");
	in.sections[0] = SectionView::ShouldBeOn;
	check_text(compute_ui_status(in).problem, "Section 1 reports off, but\nAgOpenGPS asks for it on. Check\nthe implement's section switches.", "the lowest section picks the kind");
}

static void test_hint()
{
	std::printf("test_hint\n");

	UiInputs in = working_inputs();
	check_text(compute_ui_status(in).homeHint, "Sections follow AgOpenGPS.", "following");
	in.sectionDemandArriving = false;
	check_text(compute_ui_status(in).homeHint, "Open a field in AgOpenGPS to start.", "no PGN 229");
	in.sectionControlOn = false;
	check_text(compute_ui_status(in).homeHint, "Turn section control on in AgOpenGPS.", "section control off");
	in.implementPresent = false;
	check_text(compute_ui_status(in).homeHint, "Waiting for an implement to connect.", "no implement");
	in.aogSilentMs.reset();
	check_text(compute_ui_status(in).homeHint, "Waiting for AgOpenGPS. Check that\nAgIO is running.", "never seen");
	in.aogSilentMs = 8000;
	check_text(compute_ui_status(in).homeHint, "", "no hint while a problem shows");
}

static void test_sections_hint()
{
	std::printf("test_sections_hint\n");

	check_text(sections_hint(false, 0, 6), "Filled is on, empty is off, as the implement reports.", "not simulating");
	check_text(sections_hint(false, 0xFF, 6), "Filled is on, empty is off, as the implement reports.", "forced bits are not shown when not simulating");
	check_text(sections_hint(true, 0, 6), "Simulation: tap a section to force it off.", "nothing forced");
	check_text(sections_hint(true, 0b101000, 6), "Simulation: 4, 6 forced off. Tap again to release.", "two forced");
	check_text(sections_hint(true, 0b100, 6), "Simulation: 3 forced off. Tap again to release.", "one forced");
	check_text(sections_hint(true, 0b1000000, 6), "Simulation: tap a section to force it off.", "bits above the section count are ignored");
	check_text(sections_hint(true, 0b1001000, 6), "Simulation: 4 forced off. Tap again to release.", "only the bits below the section count are listed");
	check_text(sections_hint(true, ~0ULL, 64), "Simulation: 64 sections forced off. Tap again to release.", "all 64 forced gives the count");
	check_text(sections_hint(true, ~0ULL, 40), "Simulation: 40 sections forced off. Tap again to release.", "40 forced gives the count");
	check_text(sections_hint(true, 0b101, 0), "Simulation: tap a section to force it off.", "no sections");
	check(sections_hint(true, ~0ULL, 64).size() <= SectionsHint_LEN, "the count form fits");
}

static void test_alarm()
{
	std::printf("test_alarm\n");

	UiInputs in = working_inputs();
	in.aogSilentMs = 8000;
	check(!compute_ui_status(in).alarm, "lost with none on is no alarm");
	in.sections[0] = SectionView::On;
	check(compute_ui_status(in).alarm, "lost with a section on");
	in.sectionControlOn = false;
	check(!compute_ui_status(in).alarm, "section control off");
	in.sectionControlOn = true;
	in.aogSilentMs.reset();
	check(!compute_ui_status(in).alarm, "never seen is no alarm");
	in.aogSilentMs = 100;
	check(!compute_ui_status(in).alarm, "connected is no alarm");

	in = working_inputs();
	in.sectionCount = 65;
	in.sections.assign(64, SectionView::Off);
	in.reportedOnBeyondBars = 1;
	in.aogSilentMs = 4000;
	const UiStatus beyond = compute_ui_status(in);
	check(beyond.alarm, "a section past the bars on is an alarm");
	check(1 == beyond.sectionsReportedOn, "a section past the bars counts as on");
}

static void test_tracker()
{
	std::printf("test_tracker\n");

	SectionMismatchTracker tracker;
	const std::vector<bool> on{ true };
	const std::vector<bool> off{ false };

	check(SectionView::Off == tracker.update(on, off, true, 0)[0], "setpoint on, actual off at 0 ms");
	check(SectionView::Off == tracker.update(on, off, true, 2999)[0], "still Off at 2999 ms");
	check(SectionView::ShouldBeOn == tracker.update(on, off, true, 3000)[0], "ShouldBeOn at 3000 ms");
	check(SectionView::On == tracker.update(on, on, true, 3001)[0], "agreeing on");
	check(SectionView::Off == tracker.update(off, off, true, 3002)[0], "agreeing off");

	check(SectionView::On == tracker.update(off, on, true, 4000)[0], "setpoint off, actual on at 4000 ms");
	check(SectionView::ShouldBeOff == tracker.update(off, on, true, 7000)[0], "ShouldBeOff at 3000 ms");

	SectionMismatchTracker restart;
	restart.update(on, off, true, 0);
	check(SectionView::On == restart.update(on, on, true, 2000)[0], "actual flips at 2000 ms");
	check(SectionView::Off == restart.update(on, off, true, 2500)[0], "actual flips back, timer restarts");
	check(SectionView::Off == restart.update(on, off, true, 5499)[0], "3 s after the restart minus 1 ms");
	check(SectionView::ShouldBeOn == restart.update(on, off, true, 5500)[0], "3 s after the restart");

	SectionMismatchTracker unchecked;
	unchecked.update(on, off, true, 0);
	check(SectionView::Off == unchecked.update(on, off, false, 4000)[0], "not checking gives plain Off");
	check(SectionView::On == unchecked.update(off, on, false, 4001)[0], "not checking gives plain On");
	check(SectionView::Off == unchecked.update(on, off, true, 4002)[0], "the timer was reset");
	check(SectionView::Off == unchecked.update(on, off, true, 7001)[0], "3 s minus 1 ms after the reset");
	check(SectionView::ShouldBeOn == unchecked.update(on, off, true, 7002)[0], "3 s after the reset");

	SectionMismatchTracker shortSetpoint;
	const auto views = shortSetpoint.update({}, { true, false }, true, 0);
	check(2 == views.size() && SectionView::On == views[0] && SectionView::Off == views[1], "a missing setpoint counts as off");
}

static std::vector<int> label_numbers(const BarLayout &layout)
{
	std::vector<int> numbers;
	for (std::size_t i = 0; i < layout.labelBelow.size(); ++i)
	{
		if (layout.labelBelow[i])
		{
			numbers.push_back(static_cast<int>(i) + 1);
		}
	}
	return numbers;
}

static void test_layout_bar()
{
	std::printf("test_layout_bar\n");

	BarLayout layout = layout_bar(1);
	check(445 == layout.width && 5 == layout.gap && 1 == layout.x.size() && 0 == layout.x[0], "1 section");

	layout = layout_bar(6);
	check(70 == layout.width && 5 == layout.gap && 0 == layout.x[0] && 75 == layout.x[1], "6 sections");
	check(layout.numbersInside && label_numbers(layout).empty(), "6 sections number inside");

	layout = layout_bar(17);
	check(24 == layout.width && 2 == layout.gap && 2 == layout.x[0], "17 sections");
	check(layout.numbersInside && label_numbers(layout).empty(), "17 sections number inside");

	layout = layout_bar(24);
	check(16 == layout.width && 2 == layout.gap && 7 == layout.x[0] && !layout.numbersInside, "24 sections");
	check((label_numbers(layout) == std::vector<int>{ 1, 4, 8, 12, 16, 20, 24 }), "24 sections labels");

	layout = layout_bar(12);
	check(33 == layout.width && 4 == layout.gap && layout.numbersInside, "12 sections");

	layout = layout_bar(18);
	check(22 == layout.width && 2 == layout.gap && !layout.numbersInside, "18 sections");
	check((label_numbers(layout) == std::vector<int>{ 1, 4, 8, 12, 18 }), "18 sections skip 16, within two of the last");

	layout = layout_bar(33);
	check(1 == layout.gap && !layout.numbersInside, "33 sections");
	check((label_numbers(layout) == std::vector<int>{ 1, 8, 16, 24, 33 }), "33 sections skip 32, within two of the last");

	layout = layout_bar(22);
	check((label_numbers(layout) == std::vector<int>{ 1, 4, 8, 12, 16, 22 }), "22 sections skip the label near the last");

	layout = layout_bar(64);
	check(5 == layout.width && 1 == layout.gap && 31 == layout.x[0] && !layout.numbersInside, "64 sections");
	check((label_numbers(layout) == std::vector<int>{ 1, 8, 16, 24, 32, 40, 48, 56, 64 }), "64 sections labels");
	check(64 == layout.x.size() && 64 == layout.labelBelow.size(), "64 sections sizes");

	layout = layout_bar(0);
	check(0 == layout.width && 0 == layout.gap && layout.x.empty() && !layout.numbersInside, "0 sections");
}

static void test_event_list()
{
	std::printf("test_event_list\n");

	EventList list;
	for (int i = 0; i < 9; ++i)
	{
		UiEvent event;
		event.title = std::to_string(i);
		event.activeKey = 0 == i % 2 ? "aog" : "implement";
		event.active = true;
		list.add(event);
	}
	check(8 == list.rows().size(), "keeps 8");
	check("8" == list.rows().front().title && "1" == list.rows().back().title, "newest first, oldest dropped");

	list.resolve("aog");
	bool onlyAog = true;
	for (const UiEvent &event : list.rows())
	{
		onlyAog = onlyAog && (event.active == ("implement" == event.activeKey));
	}
	check(onlyAog, "resolve clears only that key");
}

static void test_text_helpers()
{
	std::printf("test_text_helpers\n");

	check_text(to_latin1("D\xC3\xBCngerstreuer"), "D\xFCngerstreuer", "u with diaeresis becomes 0xFC");
	check_text(to_latin1("\xE6\x92\xAD\xE7\xA7\x8D\xE6\x9C\xBA"), "???", "CJK becomes ???");
	check_text(to_latin1("\xC3"), "?", "lone lead byte");
	check_text(to_latin1("a\xC3z"), "a?z", "lead byte before ASCII");
	check_text(to_latin1("\xC4\x80"), "?", "code point above 0xFF");
	check_text(to_latin1("\xF0\x9F\x98\x80x"), "?x", "four-byte sequence");
	check_text(to_latin1("\x80"), "?", "stray continuation byte");
	check_text(to_latin1("\xE6\x92"), "??", "truncated three-byte sequence");

	check_text(format_speed(2500), "9.0 km/h", "9.0 km/h");
	check_text(format_speed(-833), "Rev 3.0 km/h", "reverse");
	check_text(format_speed(0), "0.0 km/h", "stopped");
	check_text(format_speed(-10), "0.0 km/h", "reverse rounding to zero has no prefix");
	check_text(format_speed(14), "0.1 km/h", "rounds to the nearest tenth");
	check_text(format_speed(49), "0.2 km/h", "rounds up");
	check_text(format_metres(9144), "9.14 m", "9.14 m");
	check_text(format_metres(5), "0.01 m", "rounds to the nearest centimetre");

	check_text(offset_text(-1500, 0, -300), "1.20 m behind hitch\ncentred", "behind the hitch");
	check_text(offset_text(400, 300, std::nullopt), "0.40 m ahead of reference point\n0.30 m right", "ahead of the reference point");
	check_text(offset_text(400, -300, 100), "0.30 m ahead of hitch\n0.30 m left", "left of the hitch");
	check_text(offset_text(-300, std::nullopt, -300), "At hitch", "at the hitch, no Y");
	check_text(offset_text(0, std::nullopt, std::nullopt), "At reference point", "at the reference point");
	check_text(offset_text(std::nullopt, 300, -300), "Offset not given", "no X");

	check_text(device_class_name(0), "Implement", "class 0");
	check_text(device_class_name(4), "Seeder", "class 4");
	check_text(device_class_name(6), "Sprayer", "class 6");
	check_text(device_class_name(17), "Sensor system", "class 17");
	check_text(device_class_name(18), "Implement", "class 18 is not assigned");
	check_text(device_class_name(19), "Timber harvester", "class 19");
	check_text(device_class_name(27), "Weeder", "class 27");
	check_text(device_class_name(28), "Implement", "class 28");
	check_text(device_class_name(255), "Implement", "class 255");
}

static bool lines_fit(const std::string &text, std::size_t columns)
{
	std::istringstream stream(text);
	std::string line;
	while (std::getline(stream, line))
	{
		if (line.size() > columns)
		{
			std::fprintf(stderr, "  line too long (%zu > %zu): \"%s\"\n", line.size(), columns, line.c_str());
			return false;
		}
	}
	return true;
}

static void test_capacity()
{
	std::printf("test_capacity\n");

	UiInputs in = working_inputs();
	in.sectionCount = 64;
	in.sections.assign(64, SectionView::Off);

	auto fits = [](const UiRow &row, std::size_t capacity) { return row.text.size() <= capacity; };
	auto check_rows = [&](const UiInputs &inputs, const char *label) {
		const UiStatus status = compute_ui_status(inputs);
		check(fits(status.aog, RowAogValue_LEN), label);
		check(fits(status.sectionControl, RowSectionControlValue_LEN), label);
		check(fits(status.field, RowFieldValue_LEN), label);
		check(fits(status.guidance, RowGuidanceValue_LEN), label);
		check(fits(status.sectionsOn, RowSectionsOnValue_LEN), label);
		check(status.header.text.size() <= HeaderStatus_LEN, label);
		check(lines_fit(status.problem, ProblemText_COLS) && status.problem.size() <= ProblemText_LEN, label);
		check(lines_fit(status.homeHint, HomeHint_COLS) && status.homeHint.size() <= HomeHint_LEN, label);
	};

	check_rows(in, "baseline");

	in.fieldName.clear();
	in.aogSilentMs = 150'000;
	check_rows(in, "lost 99+");
	in.sections[0] = SectionView::On;
	check_rows(in, "lost with a section on");
	in.sections.assign(64, SectionView::On);
	check_rows(in, "lost with 64 sections on");
	in.aogSilentMs = 100;

	in.sections.assign(64, SectionView::Off);
	in.sections[62] = SectionView::ShouldBeOn;
	in.sections[63] = SectionView::ShouldBeOn;
	check_rows(in, "sections 63 and 64 should be on");
	in.sections[62] = SectionView::ShouldBeOff;
	in.sections[63] = SectionView::ShouldBeOff;
	check_rows(in, "sections 63 and 64 should be off");
	in.sections.assign(64, SectionView::ShouldBeOff);
	check_rows(in, "64 sections should be off");
	in.sections.assign(64, SectionView::ShouldBeOn);
	check_rows(in, "64 sections should be on");
	in.sections.assign(64, SectionView::Off);
	in.sections[62] = SectionView::ShouldBeOn;
	check_rows(in, "one section 63 should be on");

	in.sections.assign(64, SectionView::Off);
	in.workingWithoutDemand = true;
	check_rows(in, "working without demand");
	in.workingWithoutDemand = false;
	in.tecuClaimFailed = true;
	check_rows(in, "TECU");
	in.tcAddressOk = false;
	check_rows(in, "TC address");
	in.tcAddressOk = true;
	in.tecuClaimFailed = false;
	in.testSpeedMmPerS = 1;
	check_rows(in, "test speed");
	in.testSpeedMmPerS = 0;

	in.sectionDemandArriving = false;
	check_rows(in, "waiting for a field");
	in.sectionControlOn = false;
	check_rows(in, "section control off");
	in.implementPresent = false;
	check_rows(in, "no implement");
	in.aogSilentMs.reset();
	check_rows(in, "never seen");
	in.aogSilentMs = 8000;
	check_rows(in, "lost with no sections on");
}

int main()
{
	test_aog_row();
	test_implement_row();
	test_section_control_row();
	test_field_row();
	test_guidance_row();
	test_sections_on_row();
	test_header();
	test_problem_order();
	test_mismatch_text();
	test_hint();
	test_sections_hint();
	test_alarm();
	test_tracker();
	test_layout_bar();
	test_event_list();
	test_text_helpers();
	test_capacity();

	if (0 != failures)
	{
		std::fprintf(stderr, "%d assertion(s) failed\n", failures);
		return 1;
	}
	std::printf("All tests passed\n");
	return 0;
}
