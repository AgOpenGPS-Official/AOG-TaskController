/**
 * @brief Unit tests for the VT status logic: rows, header, problems, section mismatch, bar layout, events and text helpers.
 */

#include "AOG_TC.iop.h"
#include "ui_status.hpp"

#include <gtest/gtest.h>

#include <sstream>

using namespace testing;

class UiStatusTest : public testing::Test
{
protected:
	UiInputs working_inputs()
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
		in.anySectionAsked = true;
		in.aogSubnet = "192.168.5";
		return in;
	}

	void check_row(const UiRow &row, const std::string &text, UiColour colour, const char *label)
	{
		EXPECT_EQ(text, row.text) << label;
		EXPECT_EQ(colour, row.colour) << label;
	}

	std::vector<int> label_numbers(const BarLayout &layout)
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

	AssertionResult lines_fit(const std::string &text, std::size_t columns)
	{
		std::istringstream stream(text);
		std::string line;
		while (std::getline(stream, line))
		{
			if (line.size() > columns)
			{
				return AssertionFailure() << "line too long (" << line.size() << " > " << columns << "): \"" << line << "\"";
			}
		}
		return AssertionSuccess();
	}

	void expect_office_tasks_not_hinted(UiInputs in, const char *label)
	{
		const UiStatus without = compute_ui_status(in);
		in.officeTasks = 2;
		const UiStatus with = compute_ui_status(in);
		EXPECT_EQ(without.homeHint, with.homeHint) << label;
		EXPECT_EQ(without.sectionsHint, with.sectionsHint) << label;
	}

	void expect_texts_fit(const UiInputs &inputs, const char *label)
	{
		const UiStatus status = compute_ui_status(inputs);
		EXPECT_TRUE(status.aog.text.size() <= RowAogValue_LEN) << label;
		EXPECT_TRUE(status.sectionControl.text.size() <= RowSectionControlValue_LEN) << label;
		EXPECT_TRUE(status.field.text.size() <= RowFieldValue_LEN) << label;
		EXPECT_TRUE(status.task.text.size() <= RowTaskValue_LEN) << label;
		EXPECT_TRUE(status.guidance.text.size() <= RowGuidanceValue_LEN) << label;
		EXPECT_TRUE(status.sectionsOn.text.size() <= RowSectionsOnValue_LEN) << label;
		EXPECT_TRUE(status.header.text.size() <= HeaderStatus_LEN) << label;
		EXPECT_TRUE(lines_fit(status.problem, ProblemText_COLS)) << label;
		EXPECT_TRUE(status.problem.size() <= ProblemText_LEN) << label;
		EXPECT_TRUE(lines_fit(status.homeHint, HomeHint_COLS)) << label;
		EXPECT_TRUE(status.homeHint.size() <= HomeHint_LEN) << label;
		EXPECT_TRUE(lines_fit(status.sectionsHint, SectionsHint_COLS)) << label;
		EXPECT_TRUE(status.sectionsHint.size() <= SectionsHint_LEN) << label;
	}
};

TEST_F(UiStatusTest, AogRow)
{
	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).aog, "Connected", UiColour::Green, "connected");
	in.aogSilentMs.reset();
	check_row(compute_ui_status(in).aog, "No data yet", UiColour::Grey, "never seen");
	in.aogSilentMs = 8000;
	check_row(compute_ui_status(in).aog, "No data for 8 s", UiColour::Red, "silent 8 s");
	in.aogSilentMs = 150'000;
	check_row(compute_ui_status(in).aog, "No data for 99+ s", UiColour::Red, "silent over 99 s");
	in.aogSilentMs = AOG_CONNECTED_MS - 1;
	check_row(compute_ui_status(in).aog, "Connected", UiColour::Green, "2999 ms is still connected");
	in.aogSilentMs = AOG_CONNECTED_MS;
	check_row(compute_ui_status(in).aog, "No data for 3 s", UiColour::Red, "lost at the timeout");
}

TEST_F(UiStatusTest, ImplementRow)
{
	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).implement, "Planter", UiColour::Green, "implement name");
	in.implementName = "\xE6\x92\xAD\xE7\xA7\x8D\xE6\x9C\xBA";
	check_row(compute_ui_status(in).implement, "???", UiColour::Green, "implement name goes through to_latin1");
	in.implementName.clear();
	check_row(compute_ui_status(in).implement, "Implement", UiColour::Green, "empty name");
	in.implementPresent = false;
	check_row(compute_ui_status(in).implement, "None connected", UiColour::Grey, "no implement");
}

TEST_F(UiStatusTest, SectionControlRow)
{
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

TEST_F(UiStatusTest, FieldRow)
{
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

TEST_F(UiStatusTest, TaskRow)
{
	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).task, "None running", UiColour::Grey, "none");
	in.taskRunning = true;
	check_row(compute_ui_status(in).task, "Running", UiColour::Green, "running");
	in.workingWithoutTask = true;
	check_row(compute_ui_status(in).task, "None, work not recorded", UiColour::Amber, "unrecorded beats running");

	in = working_inputs();
	in.aogSendsFieldName = false;
	check_row(compute_ui_status(in).task, "Not recorded", UiColour::Grey, "older AgOpenGPS");
	in.taskRunning = true;
	check_row(compute_ui_status(in).task, "Running", UiColour::Green, "older AgOpenGPS with a task running");
	expect_texts_fit(in, "task row");

	in = working_inputs();
	in.workingWithoutTask = true;
	expect_texts_fit(in, "unrecorded");
}

TEST_F(UiStatusTest, GuidanceRow)
{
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

TEST_F(UiStatusTest, SectionsOnRow)
{
	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).sectionsOn, "0 of 6", UiColour::Grey, "none on");
	in.sections[0] = SectionView::On;
	in.sections[1] = SectionView::ShouldBeOff;
	check_row(compute_ui_status(in).sectionsOn, "2 of 6", UiColour::Red, "mismatch is red");
	in.sections[1] = SectionView::On;
	in.sections[3] = SectionView::On;
	check_row(compute_ui_status(in).sectionsOn, "3 of 6", UiColour::Green, "some on");
	EXPECT_EQ(3, compute_ui_status(in).sectionsReportedOn) << "reported on";
	in.sectionCount = 100;
	EXPECT_EQ("3 of 100", compute_ui_status(in).sectionsOn.text) << "count past 64 is shown";
	in.implementPresent = false;
	check_row(compute_ui_status(in).sectionsOn, "None connected", UiColour::Grey, "no implement");
}

TEST_F(UiStatusTest, ManualSections)
{
	UiInputs in = working_inputs();
	in.sectionControlOn = false;
	in.aogSilentMs = 8000;
	in.sections[0] = SectionView::Manual;
	in.sections[1] = SectionView::Manual;
	const UiStatus status = compute_ui_status(in);
	EXPECT_EQ(2, status.sectionsReportedOn) << "manual sections count as on";
	check_row(status.sectionsOn, "2 of 6", UiColour::Green, "manual sections are counted");
	EXPECT_FALSE(status.alarm) << "no alarm with section control off";
}

TEST_F(UiStatusTest, Header)
{
	UiInputs in = working_inputs();
	check_row(compute_ui_status(in).header, "Ready", UiColour::Green, "ready");
	in.sections[0] = SectionView::On;
	check_row(compute_ui_status(in).header, "Working", UiColour::Green, "working");
	in.developerMode = true;
	check_row(compute_ui_status(in).header, "Developer", UiColour::Amber, "developer beats working");
	in.aogSilentMs = 8000;
	check_row(compute_ui_status(in).header, "Developer", UiColour::Amber, "AOG lost is no problem in developer mode");
	in.tecuClaimFailed = true;
	check_row(compute_ui_status(in).header, "Developer", UiColour::Red, "developer stays named on a problem");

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

	in = working_inputs();
	in.sections[0] = SectionView::On;
	in.workingWithoutTask = true;
	check_row(compute_ui_status(in).header, "No task", UiColour::Amber, "unrecorded alone");
	in.tecuClaimFailed = true;
	check_row(compute_ui_status(in).header, "Problem", UiColour::Red, "a fault beats unrecorded");
}

TEST_F(UiStatusTest, ProblemOrder)
{
	UiInputs in = working_inputs();
	EXPECT_EQ("", compute_ui_status(in).problem) << "no problem";

	in.tecuClaimFailed = true;
	EXPECT_EQ("The Tractor ECU could not claim\naddress 240. Implements get no\nspeed from this task controller.\nSee the Devices page.", compute_ui_status(in).problem) << "TECU";
	in.aogSilentMs = 8000;
	EXPECT_EQ("AgOpenGPS stopped sending.\nCheck AgIO and the network cable.", compute_ui_status(in).problem) << "lost beats TECU";
	in.workingWithoutDemand = true;
	EXPECT_EQ("The implement is working, but\nAgOpenGPS asks for no sections.\nIs section Auto on in AgOpenGPS?", compute_ui_status(in).problem) << "working without demand beats lost";
	in.sections[2] = SectionView::ShouldBeOn;
	EXPECT_EQ("Section 3 reports off, but\nAgOpenGPS asks for it on. Check\nthe implement's section switches.\nSee the Devices page.", compute_ui_status(in).problem) << "mismatch beats working without demand";
	in.sections[0] = SectionView::On;
	EXPECT_EQ("AgOpenGPS stopped sending.\nImplement reports 1 section on.\nCheck AgIO and the cable.", compute_ui_status(in).problem) << "lost with a section on beats mismatch";
	in.sections[1] = SectionView::On;
	EXPECT_EQ("AgOpenGPS stopped sending.\nImplement reports 2 sections on.\nCheck AgIO and the cable.", compute_ui_status(in).problem) << "lost with two sections on";
	in.tcAddressOk = false;
	EXPECT_EQ("This task controller could not\nclaim an address. Implements\ncannot connect to it.\nSee the Devices page.", compute_ui_status(in).problem) << "TC address beats everything";

	in = working_inputs();
	in.aogSilentMs.reset();
	EXPECT_EQ("", compute_ui_status(in).problem) << "never seen is not a problem";
}

TEST_F(UiStatusTest, WorkingWithoutDemandText)
{
	UiInputs in = working_inputs();
	in.workingWithoutDemand = true;
	EXPECT_EQ("The implement is working, but\nAgOpenGPS asks for no sections.\nIs section Auto on in AgOpenGPS?", compute_ui_status(in).problem) << "field open";
	expect_texts_fit(in, "field open");

	in.sectionDemandArriving = false;
	in.fieldName.clear();
	EXPECT_EQ("The implement is working, but\nno field is open in AgOpenGPS.\nThe work is not recorded.", compute_ui_status(in).problem) << "no field open";
	expect_texts_fit(in, "no field open");
}

TEST_F(UiStatusTest, MismatchText)
{
	UiInputs in = working_inputs();
	in.sections[2] = SectionView::ShouldBeOn;
	EXPECT_EQ("Section 3 reports off, but\nAgOpenGPS asks for it on. Check\nthe implement's section switches.\nSee the Devices page.", compute_ui_status(in).problem) << "one section, should be on";

	in.sections[4] = SectionView::ShouldBeOn;
	EXPECT_EQ("Sections 3, 5 report off, but\nAgOpenGPS asks for them on. Check\nthe implement's section switches.\nSee the Devices page.", compute_ui_status(in).problem) << "two sections";

	in.sections[0] = SectionView::ShouldBeOn;
	in.sections[5] = SectionView::ShouldBeOn;
	EXPECT_EQ("4 sections report off, but\nAgOpenGPS asks for them on. Check\nthe implement's section switches.\nSee the Devices page.", compute_ui_status(in).problem) << "four sections";

	in = working_inputs();
	in.sections[0] = SectionView::ShouldBeOn;
	in.sections[2] = SectionView::ShouldBeOn;
	in.sections[4] = SectionView::ShouldBeOn;
	EXPECT_EQ("3 sections report off, but\nAgOpenGPS asks for them on. Check\nthe implement's section switches.\nSee the Devices page.", compute_ui_status(in).problem) << "exactly three sections";

	in = working_inputs();
	in.sections[2] = SectionView::ShouldBeOff;
	in.sections[4] = SectionView::ShouldBeOff;
	EXPECT_EQ("Sections 3, 5 report on, but\nAgOpenGPS asks for them off. Check\nthe implement's section switches.\nSee the Devices page.", compute_ui_status(in).problem) << "two sections, should be off";

	in = working_inputs();
	in.sections[1] = SectionView::ShouldBeOff;
	EXPECT_EQ("Section 2 reports on, but\nAgOpenGPS asks for it off. Check\nthe implement's section switches.\nSee the Devices page.", compute_ui_status(in).problem) << "one section, should be off";
	in.sections[0] = SectionView::ShouldBeOn;
	EXPECT_EQ("Section 1 reports off, but\nAgOpenGPS asks for it on. Check\nthe implement's section switches.\nSee the Devices page.", compute_ui_status(in).problem) << "the lowest section picks the kind";
}

TEST_F(UiStatusTest, DeveloperMode)
{
	UiInputs in = working_inputs();
	in.developerMode = true;
	in.aogSilentMs = 8000;
	in.sections[0] = SectionView::On;
	const UiStatus status = compute_ui_status(in);
	EXPECT_FALSE(status.alarm);
	EXPECT_EQ("", status.problem);
	check_row(status.aog, "No data for 8 s", UiColour::Red, "AOG row is unchanged");
	check_row(status.sectionControl, "On", UiColour::Green, "section control row");
	EXPECT_EQ("Developer mode: AgOpenGPS sections\nand speed are ignored.", status.homeHint);
	expect_texts_fit(in, "developer hint");

	in.sections[2] = SectionView::ShouldBeOn;
	EXPECT_EQ("Section 3 reports off, but\nthe task controller asks for\nit on. Check the implement's\nsection switches.\nSee the Devices page.", compute_ui_status(in).problem);
	in.sections[4] = SectionView::ShouldBeOn;
	EXPECT_EQ("Sections 3, 5 report off, but\nthe task controller asks for\nthem on. Check the implement's\nsection switches.\nSee the Devices page.", compute_ui_status(in).problem);
	expect_texts_fit(in, "developer mismatch");
}

TEST_F(UiStatusTest, Hint)
{
	const std::string none = "Sections are off: AgOpenGPS asks for none\n(slow, reversing or already covered).";
	UiInputs in = working_inputs();
	UiStatus status = compute_ui_status(in);
	EXPECT_EQ("Sections follow AgOpenGPS.", status.homeHint) << "following, home";
	EXPECT_EQ("Filled is on, empty is off, as the implement reports.", status.sectionsHint) << "following, sections";

	in.anySectionAsked = false;
	status = compute_ui_status(in);
	EXPECT_EQ(none, status.homeHint) << "none asked, home";
	EXPECT_EQ(none, status.sectionsHint) << "none asked, sections";
	in.sections[2] = SectionView::On;
	status = compute_ui_status(in);
	EXPECT_EQ("Sections follow AgOpenGPS.", status.homeHint) << "none asked while one still reports on, home";
	EXPECT_EQ("Filled is on, empty is off, as the implement reports.", status.sectionsHint) << "none asked while one still reports on, sections";
	in.sections[2] = SectionView::Off;
	in.anySectionAsked = true;

	const std::string noField = "Open a field in AgOpenGPS to start.";
	in.sectionDemandArriving = false;
	status = compute_ui_status(in);
	EXPECT_EQ(noField, status.homeHint) << "no PGN 229, home";
	EXPECT_EQ(noField, status.sectionsHint) << "no PGN 229, sections";

	const std::string off = "Section control is off: the implement's own\nswitches decide. Turn it on in AgOpenGPS.";
	in.sectionControlOn = false;
	status = compute_ui_status(in);
	EXPECT_EQ(off, status.homeHint) << "section control off, home";
	EXPECT_EQ(off, status.sectionsHint) << "section control off, sections";

	in.sectionCount = 0;
	EXPECT_EQ("It has no sections to control.", compute_ui_status(in).homeHint) << "a tractor, home";
	in.sectionCount = 6;

	const std::string noImplement = "Waiting for an implement to connect.";
	in.implementPresent = false;
	status = compute_ui_status(in);
	EXPECT_EQ(noImplement, status.homeHint) << "no implement, home";
	EXPECT_EQ(noImplement, status.sectionsHint) << "no implement, sections";

	const std::string interrupted = "Task \"North\" was interrupted.\nOpen it in AgOpenGPS, or finish it on the Task page.";
	in.interruptedField = "North";
	EXPECT_EQ(interrupted, compute_ui_status(in).homeHint) << "interrupted task, no implement";
	in.implementPresent = true;
	EXPECT_EQ(interrupted, compute_ui_status(in).homeHint) << "interrupted task";
	in.interruptedField = std::string(60, 'N');
	expect_texts_fit(in, "interrupted task with a long field name");

	const std::string waiting = "Waiting for AgOpenGPS on 192.168.5.x.\nCheck that AgIO is running.";
	in.aogSilentMs.reset();
	status = compute_ui_status(in);
	EXPECT_EQ(waiting, status.homeHint) << "never seen, home";
	EXPECT_EQ(waiting, status.sectionsHint) << "never seen, sections";

	in.aogSilentMs = 8000;
	status = compute_ui_status(in);
	EXPECT_EQ("", status.homeHint) << "no home hint while a problem shows";
	EXPECT_EQ("", status.sectionsHint) << "no sections hint while a problem shows";
}

TEST_F(UiStatusTest, UnrecordedHint)
{
	UiInputs in = working_inputs();
	in.workingWithoutTask = true;
	const std::string unrecorded = "The implement is working, but no task is running.\nOpen a field in AgOpenGPS to record the work.";
	EXPECT_EQ(unrecorded, compute_ui_status(in).homeHint);
	expect_texts_fit(in, "unrecorded hint");

	in.interruptedField = "North";
	EXPECT_EQ(unrecorded, compute_ui_status(in).homeHint) << "comes before an interrupted task";

	in.interruptedField.clear();
	in.implementPresent = false;
	EXPECT_EQ("Waiting for an implement to connect.", compute_ui_status(in).homeHint) << "no implement comes first";
}

TEST_F(UiStatusTest, OfficeTasksAreHinted)
{
	const std::string hint = "Office tasks for this field: 2.\nPick one under Task, Task list.";
	UiInputs in = working_inputs();
	in.officeTasks = 2;
	UiStatus status = compute_ui_status(in);
	EXPECT_EQ(hint, status.homeHint) << "following";
	EXPECT_EQ("Filled is on, empty is off, as the implement reports.", status.sectionsHint) << "following, sections";
	expect_texts_fit(in, "office tasks");
	in.anySectionAsked = false;
	status = compute_ui_status(in);
	EXPECT_EQ(hint, status.homeHint) << "none asked";
	EXPECT_EQ("Sections are off: AgOpenGPS asks for none\n(slow, reversing or already covered).", status.sectionsHint) << "none asked, sections";

	in = working_inputs();
	in.sectionDemandArriving = false;
	expect_office_tasks_not_hinted(in, "no field demand");
	in = working_inputs();
	in.sectionControlOn = false;
	expect_office_tasks_not_hinted(in, "section control off");
	in = working_inputs();
	in.implementPresent = false;
	expect_office_tasks_not_hinted(in, "no implement");
	in = working_inputs();
	in.interruptedField = "North";
	expect_office_tasks_not_hinted(in, "interrupted field");
	in = working_inputs();
	in.workingWithoutTask = true;
	expect_office_tasks_not_hinted(in, "working without a task");
	in = working_inputs();
	in.developerMode = true;
	expect_office_tasks_not_hinted(in, "developer mode");
	in = working_inputs();
	in.aogSilentMs = 8000;
	expect_office_tasks_not_hinted(in, "AOG lost");
	in.aogSilentMs.reset();
	expect_office_tasks_not_hinted(in, "AOG never seen");
}

TEST_F(UiStatusTest, DeveloperHint)
{
	const std::string off = "Developer mode: section control is off,\nthe implement's own switches decide.";
	const std::string none = "Developer mode: the task controller asks\nfor no sections. Tap one on the Sections page.";
	UiInputs in = working_inputs();
	in.developerMode = true;
	UiStatus status = compute_ui_status(in);
	EXPECT_EQ("Developer mode: AgOpenGPS sections\nand speed are ignored.", status.homeHint) << "ignored, home";
	EXPECT_EQ("Developer mode: tap a section to switch it.", status.sectionsHint) << "tap, sections";

	in.anySectionAsked = false;
	status = compute_ui_status(in);
	EXPECT_EQ(none, status.homeHint) << "none asked, home";
	EXPECT_EQ(none, status.sectionsHint) << "none asked, sections";

	in.sectionControlOn = false;
	status = compute_ui_status(in);
	EXPECT_EQ(off, status.homeHint) << "section control off beats none asked, home";
	EXPECT_EQ(off, status.sectionsHint) << "section control off beats none asked, sections";

	in.implementPresent = false;
	status = compute_ui_status(in);
	EXPECT_EQ("Developer mode: AgOpenGPS sections\nand speed are ignored.", status.homeHint) << "no implement, home";
	EXPECT_EQ("Developer mode: tap a section to switch it.", status.sectionsHint) << "no implement, sections";
}

TEST_F(UiStatusTest, SectionsHint)
{
	UiInputs in = working_inputs();
	in.tecuClaimFailed = true;
	const UiStatus status = compute_ui_status(in);
	EXPECT_EQ("", status.homeHint) << "home hint hidden by a problem";
	EXPECT_EQ("", status.sectionsHint) << "sections hint hidden by a problem";
}

TEST_F(UiStatusTest, Alarm)
{
	UiInputs in = working_inputs();
	in.aogSilentMs = 8000;
	EXPECT_FALSE(compute_ui_status(in).alarm) << "lost with none on is no alarm";
	in.sections[0] = SectionView::On;
	EXPECT_TRUE(compute_ui_status(in).alarm) << "lost with a section on";
	in.sectionControlOn = false;
	EXPECT_FALSE(compute_ui_status(in).alarm) << "section control off";
	in.sectionControlOn = true;
	in.aogSilentMs.reset();
	EXPECT_FALSE(compute_ui_status(in).alarm) << "never seen is no alarm";
	in.aogSilentMs = 100;
	EXPECT_FALSE(compute_ui_status(in).alarm) << "connected is no alarm";

	in = working_inputs();
	in.sectionCount = 65;
	in.sections.assign(64, SectionView::Off);
	in.reportedOnBeyondBars = 1;
	in.aogSilentMs = 4000;
	const UiStatus beyond = compute_ui_status(in);
	EXPECT_TRUE(beyond.alarm) << "a section past the bars on is an alarm";
	EXPECT_EQ(1, beyond.sectionsReportedOn) << "a section past the bars counts as on";
}

// The alarm must not depend on which implement's page was left open
TEST_F(UiStatusTest, AlarmCountsTheImplementsNotShown)
{
	UiInputs in = working_inputs();
	in.aogSilentMs = 8000;
	in.sections[0] = SectionView::On;
	EXPECT_EQ("The implement reports\n1 of 6 sections on.\n\nCheck AgIO and the network cable,\nor press All off.", compute_ui_status(in).alarmText);

	in.sections[0] = SectionView::Off;
	in.otherSectionsOn = 4;
	UiStatus status = compute_ui_status(in);
	EXPECT_TRUE(status.alarm) << "the shown implement is off, another one works";
	EXPECT_EQ("The implements report\n4 sections on.\n\nCheck AgIO and the network cable,\nor press All off.", status.alarmText);
	EXPECT_EQ("AgOpenGPS stopped sending.\nImplements report 4 sections on.\nCheck AgIO and the cable.", status.problem);
	EXPECT_EQ("0 of 6", status.sectionsOn.text) << "the page itself stays about the shown implement";
	EXPECT_EQ(0, status.sectionsReportedOn);

	in.sectionControlOn = false;
	EXPECT_TRUE(compute_ui_status(in).alarm) << "section control off on the shown implement only";
	in.sectionControlOn = true;
	in.sections[0] = SectionView::On;
	EXPECT_EQ(0u, compute_ui_status(in).alarmText.find("The implements report\n5 sections on.")) << "both work";

	in.otherSectionsOn = 999;
	expect_texts_fit(in, "lost with many sections on elsewhere");
	EXPECT_LE(compute_ui_status(in).alarmText.size(), static_cast<std::size_t>(AlarmText_LEN));
	EXPECT_TRUE(lines_fit(compute_ui_status(in).alarmText, AlarmText_COLS));

	in.aogSilentMs = 100;
	EXPECT_FALSE(compute_ui_status(in).alarm) << "connected is no alarm";
	EXPECT_EQ("", compute_ui_status(in).alarmText);
	in.aogSilentMs = 8000;
	in.developerMode = true;
	EXPECT_FALSE(compute_ui_status(in).alarm) << "developer mode ignores AgOpenGPS";
}

TEST(ImplementPages, TheShownImplementKeepsItsPlace)
{
	EXPECT_EQ(7u, next_implement({ 7 }, 7)) << "one implement: pressing again stays on it";
	EXPECT_EQ(1u, implement_page({ 5, 7 }, 7)) << "another one connects at a lower address: still on the same implement";
	EXPECT_EQ(0u, implement_page({ 7, 9 }, 7));
	EXPECT_EQ(5u, next_implement({ 5, 7 }, 7)) << "wraps around";
	EXPECT_EQ(7u, next_implement({ 5, 7 }, 5));
	EXPECT_EQ(0u, implement_page({ 5, 9 }, 7)) << "gone: the first one";
	EXPECT_EQ(0u, implement_page({}, 7));
	EXPECT_EQ(7u, next_implement({}, 7));
}

TEST(ImplementPages, GoesBackToThePickedImplementAfterItWasAway)
{
	EXPECT_EQ(7u, implement_to_show({ 5, 7 }, 7, 7));
	EXPECT_EQ(5u, implement_to_show({ 5 }, 7, 7)) << "away: the first one meanwhile";
	EXPECT_EQ(5u, implement_to_show({ 3, 5 }, 7, 5)) << "another one at a lower address does not take over";
	EXPECT_EQ(7u, implement_to_show({ 3, 5, 7 }, 7, 5)) << "back";
	EXPECT_EQ(7u, implement_to_show({}, 7, 7)) << "none left: remembered";
	EXPECT_EQ(5u, implement_to_show({ 5, 7 }, 0, 0)) << "nothing picked yet";
}

TEST_F(UiStatusTest, Tracker)
{
	SectionMismatchTracker tracker;
	const std::vector<bool> on{ true };
	const std::vector<bool> off{ false };

	EXPECT_EQ(SectionView::Off, tracker.update(on, off, true, 0)[0]) << "setpoint on, actual off at 0 ms";
	EXPECT_EQ(SectionView::Off, tracker.update(on, off, true, 2999)[0]) << "still Off at 2999 ms";
	EXPECT_EQ(SectionView::ShouldBeOn, tracker.update(on, off, true, 3000)[0]) << "ShouldBeOn at 3000 ms";
	EXPECT_EQ(SectionView::On, tracker.update(on, on, true, 3001)[0]) << "agreeing on";
	EXPECT_EQ(SectionView::Off, tracker.update(off, off, true, 3002)[0]) << "agreeing off";

	EXPECT_EQ(SectionView::On, tracker.update(off, on, true, 4000)[0]) << "setpoint off, actual on at 4000 ms";
	EXPECT_EQ(SectionView::On, tracker.update(off, on, true, 6999)[0]) << "still On at 6999 ms";
	EXPECT_EQ(SectionView::ShouldBeOff, tracker.update(off, on, true, 7000)[0]) << "ShouldBeOff at 3000 ms";

	SectionMismatchTracker restart;
	restart.update(on, off, true, 0);
	EXPECT_EQ(SectionView::On, restart.update(on, on, true, 2000)[0]) << "actual flips at 2000 ms";
	EXPECT_EQ(SectionView::Off, restart.update(on, off, true, 2500)[0]) << "actual flips back, timer restarts";
	EXPECT_EQ(SectionView::Off, restart.update(on, off, true, 5499)[0]) << "3 s after the restart minus 1 ms";
	EXPECT_EQ(SectionView::ShouldBeOn, restart.update(on, off, true, 5500)[0]) << "3 s after the restart";

	SectionMismatchTracker unchecked;
	unchecked.update(on, off, true, 0);
	EXPECT_EQ(SectionView::Off, unchecked.update(on, off, false, 4000)[0]) << "not checking gives plain Off";
	EXPECT_EQ(SectionView::On, unchecked.update(off, on, false, 4001)[0]) << "not checking gives plain On";
	EXPECT_EQ(SectionView::Off, unchecked.update(on, off, true, 4002)[0]) << "the timer was reset";
	EXPECT_EQ(SectionView::Off, unchecked.update(on, off, true, 7001)[0]) << "3 s minus 1 ms after the reset";
	EXPECT_EQ(SectionView::ShouldBeOn, unchecked.update(on, off, true, 7002)[0]) << "3 s after the reset";
	EXPECT_EQ(SectionView::Manual, unchecked.update(off, on, false, 8000, false)[0]) << "section control off: on is Manual";
	EXPECT_EQ(SectionView::Off, unchecked.update(off, off, false, 8001, false)[0]) << "section control off: off stays Off";

	SectionMismatchTracker shortSetpoint;
	const auto views = shortSetpoint.update({}, { true, false }, true, 0);
	EXPECT_TRUE(2 == views.size() && SectionView::On == views[0] && SectionView::Off == views[1]) << "a missing setpoint counts as off";
}

TEST_F(UiStatusTest, LayoutTaps)
{
	// Wide sections: the bar and its number fit in the face of the button
	TapLayout taps = layout_taps(layout_bar(6));
	EXPECT_EQ(186, taps.layerY);
	EXPECT_EQ(62, taps.barWidth);
	EXPECT_EQ(19, taps.numberX);
	EXPECT_EQ(12, taps.numberY);
	EXPECT_TRUE(taps.largeNumbers);

	// Just wide enough: two large digits no longer fit
	taps = layout_taps(layout_bar(17));
	EXPECT_EQ(186, taps.layerY);
	EXPECT_EQ(16, taps.barWidth);
	EXPECT_EQ(-4, taps.numberX);
	EXPECT_FALSE(taps.largeNumbers);

	// Narrow sections: the buttons go above the bar, which keeps its width
	for (const std::uint8_t sections : { 18, 64 })
	{
		const BarLayout bar = layout_bar(sections);
		taps = layout_taps(bar);
		EXPECT_LE(taps.layerY + TAP_BUTTON_HEIGHT, 184) << int{ sections };
		EXPECT_EQ(bar.width, taps.barWidth) << int{ sections };
		EXPECT_EQ(TAP_BUTTON_HEIGHT, taps.numberY) << int{ sections };
	}

	EXPECT_EQ(0, layout_taps(layout_bar(0)).barWidth) << "no sections";
}

TEST_F(UiStatusTest, LayoutBar)
{
	BarLayout layout = layout_bar(1);
	EXPECT_TRUE(445 == layout.width && 5 == layout.gap && 1 == layout.x.size() && 0 == layout.x[0]) << "1 section";

	layout = layout_bar(6);
	EXPECT_TRUE(70 == layout.width && 5 == layout.gap && 0 == layout.x[0] && 75 == layout.x[1]) << "6 sections";
	EXPECT_TRUE(layout.numbersInside && label_numbers(layout).empty()) << "6 sections number inside";

	layout = layout_bar(17);
	EXPECT_TRUE(24 == layout.width && 2 == layout.gap && 2 == layout.x[0]) << "17 sections";
	EXPECT_TRUE(layout.numbersInside && label_numbers(layout).empty()) << "17 sections number inside";

	layout = layout_bar(24);
	EXPECT_TRUE(16 == layout.width && 2 == layout.gap && 7 == layout.x[0] && !layout.numbersInside) << "24 sections";
	EXPECT_EQ((std::vector<int>{ 1, 4, 8, 12, 16, 20, 24 }), label_numbers(layout)) << "24 sections labels";

	layout = layout_bar(12);
	EXPECT_TRUE(33 == layout.width && 4 == layout.gap && layout.numbersInside) << "12 sections";

	layout = layout_bar(18);
	EXPECT_TRUE(22 == layout.width && 2 == layout.gap && !layout.numbersInside) << "18 sections";
	EXPECT_EQ((std::vector<int>{ 1, 4, 8, 12, 18 }), label_numbers(layout)) << "18 sections skip 16, within two of the last";

	layout = layout_bar(33);
	EXPECT_TRUE(1 == layout.gap && !layout.numbersInside) << "33 sections";
	EXPECT_EQ((std::vector<int>{ 1, 8, 16, 24, 33 }), label_numbers(layout)) << "33 sections skip 32, within two of the last";

	layout = layout_bar(22);
	EXPECT_EQ((std::vector<int>{ 1, 4, 8, 12, 16, 22 }), label_numbers(layout)) << "22 sections skip the label near the last";

	layout = layout_bar(64);
	EXPECT_TRUE(5 == layout.width && 1 == layout.gap && 31 == layout.x[0] && !layout.numbersInside) << "64 sections";
	EXPECT_EQ((std::vector<int>{ 1, 8, 16, 24, 32, 40, 48, 56, 64 }), label_numbers(layout)) << "64 sections labels";
	EXPECT_TRUE(64 == layout.x.size() && 64 == layout.labelBelow.size()) << "64 sections sizes";

	layout = layout_bar(0);
	EXPECT_TRUE(0 == layout.width && 0 == layout.gap && layout.x.empty() && !layout.numbersInside) << "0 sections";
}

TEST_F(UiStatusTest, EventList)
{
	EventList list;
	for (int i = 0; i < 9; ++i)
	{
		UiEvent event;
		event.title = std::to_string(i);
		event.activeKey = 0 == i % 2 ? "aog" : "implement";
		event.active = true;
		list.add(event);
	}
	EXPECT_EQ(8, list.rows().size()) << "keeps 8";
	EXPECT_TRUE("8" == list.rows().front().title && "1" == list.rows().back().title) << "newest first, oldest dropped";

	list.resolve("aog");
	bool onlyAog = true;
	for (const UiEvent &event : list.rows())
	{
		onlyAog = onlyAog && (event.active == ("implement" == event.activeKey));
	}
	EXPECT_TRUE(onlyAog) << "resolve clears only that key";
}

TEST_F(UiStatusTest, ImplementEventsAreResolvedSeparately)
{
	constexpr std::uint64_t A = 0xA00C840000200FA1;
	constexpr std::uint64_t B = 0x1;
	EventList list;
	for (const std::string &key : { implement_event_key("wwd", A), implement_event_key("wwd", B), implement_event_key("lost", A) })
	{
		UiEvent event;
		event.activeKey = key;
		event.active = true;
		list.add(event);
	}

	list.resolve(implement_event_key("wwd", A));
	EXPECT_FALSE(list.rows()[2].active) << "A wwd";
	EXPECT_TRUE(list.rows()[1].active) << "B wwd";
	EXPECT_TRUE(list.rows()[0].active) << "A lost";
}

TEST_F(UiStatusTest, TextHelpers)
{
	EXPECT_EQ("D\xFCngerstreuer", to_latin1("D\xC3\xBCngerstreuer")) << "u with diaeresis becomes 0xFC";
	EXPECT_EQ("???", to_latin1("\xE6\x92\xAD\xE7\xA7\x8D\xE6\x9C\xBA")) << "CJK becomes ???";
	EXPECT_EQ("?", to_latin1("\xC3")) << "lone lead byte";
	EXPECT_EQ("a?z", to_latin1("a\xC3z")) << "lead byte before ASCII";
	EXPECT_EQ("?", to_latin1("\xC4\x80")) << "code point above 0xFF";
	EXPECT_EQ("?x", to_latin1("\xF0\x9F\x98\x80x")) << "four-byte sequence";
	EXPECT_EQ("?", to_latin1("\x80")) << "stray continuation byte";
	EXPECT_EQ("??", to_latin1("\xE6\x92")) << "truncated three-byte sequence";

	EXPECT_EQ("Planter", shorten("Planter", 15)) << "short name unchanged";
	EXPECT_EQ("Fifteen chars!!", shorten("Fifteen chars!!", 15)) << "name of exactly the capacity unchanged";
	EXPECT_EQ("Twelve row pl..", shorten("Twelve row planter", 15)) << "long name cut with ..";
	EXPECT_EQ(".", shorten("Planter", 1)) << "capacity 1";
	EXPECT_EQ("", shorten("Planter", 0)) << "capacity 0";

	EXPECT_EQ("9.0 km/h", format_speed(2500)) << "9.0 km/h";
	EXPECT_EQ("Rev 3.0 km/h", format_speed(-833)) << "reverse";
	EXPECT_EQ("0.0 km/h", format_speed(0)) << "stopped";
	EXPECT_EQ("0.0 km/h", format_speed(-10)) << "reverse rounding to zero has no prefix";
	EXPECT_EQ("0.1 km/h", format_speed(14)) << "rounds to the nearest tenth";
	EXPECT_EQ("0.2 km/h", format_speed(49)) << "rounds up";
	EXPECT_EQ("9.14 m", format_metres(9144)) << "9.14 m";
	EXPECT_EQ("0.01 m", format_metres(5)) << "rounds to the nearest centimetre";
	EXPECT_EQ("Working width 2.51 m, default 2.40 m", working_width_text(2508, 2400));
	EXPECT_EQ("Working width 2.51 m", working_width_text(2508, 0));
	EXPECT_EQ("Default width 2.40 m", working_width_text(0, 2400));
	EXPECT_EQ("", working_width_text(0, 0));

	const std::vector<std::int32_t> plough = { 128, 128, 128, 128, 128, 128, 128, 2104, 2104, 128, 128, 128, 128, 128, 128, 128 };
	EXPECT_EQ("7 x 0.13, 2 x 2.10, 7 x 0.13 m", section_widths_text(plough));
	EXPECT_EQ("12 x 0.50 m", section_widths_text(std::vector<std::int32_t>(12, 500)));
	EXPECT_EQ("3.00 m", section_widths_text({ 3000 }));
	EXPECT_EQ("", section_widths_text({ 500, 0, 500 })) << "a width that is not known";
	EXPECT_EQ("", section_widths_text({}));
	EXPECT_EQ("Working width 2.51 m: 7 x 0.13, 2 x 2.10, 7 x 0.13 m", sections_width_text(2508, plough, 56));
	EXPECT_EQ("Working width 6.00 m: 12 x 0.50 m", sections_width_text(6000, std::vector<std::int32_t>(12, 500), 56));
	EXPECT_EQ("Sections 12 x 0.50 m", sections_width_text(0, std::vector<std::int32_t>(12, 500), 56));
	EXPECT_EQ("Working width 2.51 m", sections_width_text(2508, plough, 30)) << "too long: the working width alone";
	EXPECT_EQ("Working width 2.51 m", sections_width_text(2508, {}, 56));

	EXPECT_STREQ("Implement", device_class_name(0)) << "class 0";
	EXPECT_STREQ("Seeder", device_class_name(4)) << "class 4";
	EXPECT_STREQ("Sprayer", device_class_name(6)) << "class 6";
	EXPECT_STREQ("Sensor system", device_class_name(17)) << "class 17";
	EXPECT_STREQ("Implement", device_class_name(18)) << "class 18 is not assigned";
	EXPECT_STREQ("Timber harvester", device_class_name(19)) << "class 19";
	EXPECT_STREQ("Weeder", device_class_name(27)) << "class 27";
	EXPECT_STREQ("Implement", device_class_name(28)) << "class 28";
	EXPECT_STREQ("Implement", device_class_name(255)) << "class 255";
}

TEST_F(UiStatusTest, SubnetProblem)
{
	const std::string neverSeen = "AgOpenGPS is on another subnet.\nSent from: 10.0.0.5\nListening on: 192.168.5.x\nSet the subnet in AgIO.";
	UiInputs in = working_inputs();
	in.aogIgnoredSender = "10.0.0.5";
	in.aogSilentMs.reset();
	const UiStatus status = compute_ui_status(in);
	EXPECT_EQ(neverSeen, status.problem) << "never seen";
	check_row(status.aog, "Wrong subnet", UiColour::Red, "never seen aog row");
	check_row(status.header, "Problem", UiColour::Red, "never seen header");

	in.aogSilentMs = 8000;
	EXPECT_EQ(neverSeen, compute_ui_status(in).problem) << "ignored beats plain lost";

	in.sections[0] = SectionView::On;
	EXPECT_EQ("AgOpenGPS stopped sending.\nImplement reports 1 section on.\nCheck AgIO and the cable.", compute_ui_status(in).problem) << "lost with a section on still wins";

	in = working_inputs();
	in.aogIgnoredSender = "10.0.0.5";
	const UiStatus connected = compute_ui_status(in);
	EXPECT_EQ("", connected.problem) << "connected is not a problem";
	check_row(connected.aog, "Connected", UiColour::Green, "connected aog row");
}

TEST_F(UiStatusTest, NoAddressOnSubnet)
{
	UiInputs in = working_inputs();
	in.pcOnAogSubnet = false;
	in.aogSilentMs.reset();
	in.pcAddress = "10.0.0.12";
	EXPECT_EQ("This PC is 10.0.0.12, not on 192.168.5.x.\nCheck the network cable and the subnet in AgIO.", compute_ui_status(in).homeHint) << "never seen, other address";
	in.pcAddress.clear();
	EXPECT_EQ("This PC has no network address.\nCheck the network cable and the subnet in AgIO.", compute_ui_status(in).homeHint) << "never seen, no address";

	in.aogSilentMs = 8000;
	in.pcAddress = "10.0.0.12";
	EXPECT_EQ("AgOpenGPS stopped sending.\nThis PC is 10.0.0.12, not\non 192.168.5.x. Check the\ncable and the subnet in AgIO.", compute_ui_status(in).problem) << "lost, other address";
	in.pcAddress.clear();
	EXPECT_EQ("AgOpenGPS stopped sending.\nThis PC has no network address.\nCheck the cable and the subnet\nin AgIO.", compute_ui_status(in).problem) << "lost, no address";
}

TEST_F(UiStatusTest, Capacity)
{
	UiInputs in = working_inputs();
	in.sectionCount = 64;
	in.sections.assign(64, SectionView::Off);

	expect_texts_fit(in, "baseline");

	in.fieldName.clear();
	in.aogSilentMs = 150'000;
	expect_texts_fit(in, "lost 99+");
	in.sections[0] = SectionView::On;
	expect_texts_fit(in, "lost with a section on");
	in.sections.assign(64, SectionView::On);
	expect_texts_fit(in, "lost with 64 sections on");
	in.aogSilentMs = 100;

	in.sections.assign(64, SectionView::Off);
	in.sections[62] = SectionView::ShouldBeOn;
	in.sections[63] = SectionView::ShouldBeOn;
	expect_texts_fit(in, "sections 63 and 64 should be on");
	in.sections[62] = SectionView::ShouldBeOff;
	in.sections[63] = SectionView::ShouldBeOff;
	expect_texts_fit(in, "sections 63 and 64 should be off");
	in.sections.assign(64, SectionView::ShouldBeOff);
	expect_texts_fit(in, "64 sections should be off");
	in.sections.assign(64, SectionView::ShouldBeOn);
	expect_texts_fit(in, "64 sections should be on");
	in.sections.assign(64, SectionView::Off);
	in.sections[62] = SectionView::ShouldBeOn;
	expect_texts_fit(in, "one section 63 should be on");

	in.sections.assign(64, SectionView::Off);
	in.workingWithoutDemand = true;
	expect_texts_fit(in, "working without demand");
	in.workingWithoutDemand = false;
	in.tecuClaimFailed = true;
	expect_texts_fit(in, "TECU");
	in.tcAddressOk = false;
	expect_texts_fit(in, "TC address");
	in.tcAddressOk = true;
	in.tecuClaimFailed = false;
	in.developerMode = true;
	expect_texts_fit(in, "developer");
	in.developerMode = false;

	in.sectionDemandArriving = false;
	expect_texts_fit(in, "waiting for a field");
	in.sectionDemandArriving = true;
	in.sectionControlOn = false;
	expect_texts_fit(in, "section control off");
	in.sectionControlOn = true;
	in.anySectionAsked = false;
	expect_texts_fit(in, "none asked");
	in.developerMode = true;
	expect_texts_fit(in, "developer, none asked");
	in.sectionControlOn = false;
	expect_texts_fit(in, "developer, section control off");
	in.sections.assign(64, SectionView::ShouldBeOn);
	expect_texts_fit(in, "developer, 64 sections should be on");
	in.sections.assign(64, SectionView::Off);
	in.developerMode = false;
	in.anySectionAsked = true;
	in.sectionDemandArriving = false;
	in.implementPresent = false;
	expect_texts_fit(in, "no implement");
	in.aogSilentMs.reset();
	expect_texts_fit(in, "never seen");
	in.aogSilentMs = 8000;
	expect_texts_fit(in, "lost with no sections on");

	in = working_inputs();
	in.aogSubnet = "192.168.100";
	in.aogIgnoredSender = "192.168.100.200";
	in.aogSilentMs.reset();
	expect_texts_fit(in, "wrong subnet, never seen");
	in.aogSilentMs = 8000;
	expect_texts_fit(in, "wrong subnet, lost");

	in.aogIgnoredSender.clear();
	in.pcOnAogSubnet = false;
	in.pcAddress = "192.168.100.200";
	expect_texts_fit(in, "PC off the subnet, lost");
	in.aogSilentMs.reset();
	expect_texts_fit(in, "PC off the subnet, never seen");
}

namespace
{
	DevicesInputs one_implement_bus()
	{
		DevicesInputs in;
		in.tcAddress = 247;
		in.speedText = "12.3 km/h";
		in.vtAddress = 38;
		in.vtVersion = "4";
		in.vtScreen = "Screen 480 × 480 · 64 soft keys";
		in.implements.push_back({ 129, "Seeder", 4, 1, "E_COM_UD_DEMO,1.1", "" });
		in.others.push_back({ 38, 29, 0, 0, 1407 });
		in.others.push_back({ 129, 128, 0, 4, 89 });
		return in;
	}

	std::vector<std::string> names(const std::vector<DeviceRow> &rows)
	{
		std::vector<std::string> result;
		for (const auto &row : rows)
		{
			result.push_back(row.name);
		}
		return result;
	}
} // namespace

TEST(DeviceRows, OneImplementFitsOnOnePage)
{
	const auto rows = device_rows(one_implement_bus());
	EXPECT_EQ((std::vector<std::string>{ "Task controller", "Tractor ECU", "Seeder", "Virtual terminal" }), names(rows));
	EXPECT_EQ("Primary task controller", rows[0].lineB);
	EXPECT_EQ(UiColour::Green, rows[0].colour);
	EXPECT_EQ("This program · address 240", rows[1].lineA);
	EXPECT_EQ("Primary Tractor ECU · sends 12.3 km/h", rows[1].lineB);
	EXPECT_EQ("Connected to this task controller · address 129", rows[2].lineA);
	EXPECT_EQ(DevicePicture::Seeder, rows[2].picture);
	EXPECT_EQ(1u, device_page_count(rows.size()));
	EXPECT_EQ("Devices", devices_title(0, 1));
}

TEST(DeviceRows, AnotherTaskControllerIsPrimary)
{
	DevicesInputs in = one_implement_bus();
	in.tcAddress = 128;
	in.tcFunctionInstance = 1;
	in.others.push_back({ 247, 130, 0, 0, 33 });
	const auto rows = device_rows(in);
	EXPECT_EQ(UiColour::Red, rows[0].colour);
	EXPECT_EQ("This program · address 128 · TC version 4", rows[0].lineA);
	EXPECT_EQ("Not primary: TC number 1 is John Deere at 247", rows[0].lineB);
	ASSERT_EQ(5u, rows.size());
	EXPECT_EQ("Other task controller", rows[4].name);
	EXPECT_EQ("Address 247 · John Deere · TC number 1", rows[4].lineA);
	EXPECT_EQ("Primary task controller", rows[4].lineB);
	EXPECT_EQ(UiColour::Amber, rows[4].colour);
}

TEST(DeviceRows, TractorEcuOfTheTractorIsPrimary)
{
	DevicesInputs in = one_implement_bus();
	in.tecu = OwnTecu::TurnedOff;
	in.others.push_back({ 240, 134, 0, 0, 33 });
	const auto rows = device_rows(in);
	EXPECT_EQ(UiColour::Grey, rows[1].colour);
	EXPECT_EQ("This program: turned off in Settings", rows[1].lineA);
	EXPECT_EQ("Primary: John Deere at address 240", rows[1].lineB);
	EXPECT_EQ("Other Tractor ECU", rows.back().name);
	EXPECT_EQ("Primary Tractor ECU", rows.back().lineB);

	in.others.pop_back();
	EXPECT_EQ("No primary Tractor ECU on the bus", device_rows(in)[1].lineB);
	in.tecu = OwnTecu::ClaimFailed;
	EXPECT_EQ(UiColour::Red, device_rows(in)[1].colour);
}

TEST(DeviceRows, OurTractorEcuAsSecondary)
{
	DevicesInputs in = one_implement_bus();
	in.tecu = OwnTecu::Secondary;
	in.tecuAddress = 128;
	in.others.push_back({ 240, 134, 0, 0, 33 });
	const auto rows = device_rows(in);
	EXPECT_EQ(UiColour::Green, rows[1].colour);
	EXPECT_EQ("This program · address 128 · fills in gaps", rows[1].lineA);
	EXPECT_LE(to_latin1(rows[1].lineA).size(), static_cast<std::size_t>(DevLineA0_LEN));
	EXPECT_EQ("Primary: John Deere at address 240", rows[1].lineB);

	in.tecu = OwnTecu::Claiming;
	EXPECT_EQ(UiColour::Grey, device_rows(in)[1].colour);
	EXPECT_EQ("This program: claiming an address", device_rows(in)[1].lineA);
}

TEST(DeviceRows, OtherDevicesGoAfterOursAndTurnThePage)
{
	DevicesInputs in = one_implement_bus();
	in.implements.push_back({ 130, "Front tank", 5, 0, "", "" });
	in.others.push_back({ 130, 128, 0, 5, 89 });
	in.others.push_back({ 39, 29, 1, 0, 89 });
	in.others.push_back({ 135, 128, 0, 4, 89 });
	in.others.push_back({ 248, 130, 1, 0, 89 });
	const auto rows = device_rows(in);
	EXPECT_EQ((std::vector<std::string>{ "Task controller", "Tractor ECU", "Seeder", "Front tank", "Virtual terminal", "Other task controller", "Other virtual terminal", "Seeder" }), names(rows));
	EXPECT_EQ("Spreader · 0 sections", rows[3].lineB);
	EXPECT_EQ("Not primary", rows[5].lineB);
	EXPECT_EQ(UiColour::Grey, rows[5].colour);
	EXPECT_EQ("Not used by this task controller", rows[6].lineB);
	EXPECT_EQ("Address 135 · Kverneland · function 128", rows[7].lineA);
	EXPECT_EQ("Not connected to this task controller", rows[7].lineB);
	EXPECT_EQ(2u, device_page_count(rows.size()));
	EXPECT_EQ("Devices 2/2", devices_title(1, 2));
}

TEST(BusNumberText, SaysWhichNumberIsUsed)
{
	EXPECT_EQ("In use", bus_number_text(1, 1, 1, 0));
	EXPECT_EQ("Picked number 2", bus_number_text(0, 0, 2, 2));
	EXPECT_EQ("Number 1 is used until a restart", bus_number_text(2, 1, 1, 0));
	EXPECT_EQ("Number 32 is used until a restart", bus_number_text(1, 0, 32, 32));
	EXPECT_EQ("Number 1 is taken, restart for 2", bus_number_text(0, 0, 1, 2));
	EXPECT_EQ("In use", bus_number_text(1, 1, 1, 2)) << "a number picked by hand ignores the automatic one";
	EXPECT_LE(bus_number_text(0, 0, 31, 32).size(), static_cast<std::size_t>(SetTcNumberDetail_LEN));
	EXPECT_LE(bus_number_text(1, 0, 32, 32).size(), static_cast<std::size_t>(SetTcNumberDetail_LEN));
}

TEST(TecuSettingText, SaysTheNumberAndRole)
{
	EXPECT_EQ("Applies after a restart", tecu_setting_text(true, 1));
	EXPECT_EQ("Not running", tecu_setting_text(false, std::nullopt));
	EXPECT_EQ("Number 1: the primary", tecu_setting_text(false, 1));
	EXPECT_EQ("Number 32: adds what is missing", tecu_setting_text(false, 32));
	EXPECT_LE(tecu_setting_text(false, 32).size(), static_cast<std::size_t>(SetTecuDetail_LEN));
}

TEST(DeviceRows, MakerWithoutANameShowsItsNumber)
{
	DevicesInputs in = one_implement_bus();
	in.others.push_back({ 135, 128, 0, 4, 2047 });
	EXPECT_EQ("Address 135 · maker 2047 · function 128", device_rows(in).back().lineA);
	EXPECT_EQ("Claas", manufacturer_name(104));
	EXPECT_EQ("Amazone", manufacturer_name(348));
}

// The Claas tractor connects its Tractor ECU to the task controller
TEST(DeviceRows, ConnectedTractorShowsAsATractor)
{
	DevicesInputs in = one_implement_bus();
	in.implements.push_back({ 240, "CLAAS___CT08000", 0, 0, "01.00.00", "" });
	in.others.push_back({ 240, 134, 0, 0, 104 });
	const auto rows = device_rows(in);
	EXPECT_EQ("CLAAS___CT08000", rows[3].name);
	EXPECT_EQ(DevicePicture::Tractor, rows[3].picture);
	EXPECT_EQ("Tractor · 0 sections · software 01.00.00", rows[3].lineB);
	EXPECT_EQ("Primary: Claas at address 240", [&] { in.tecu = OwnTecu::TurnedOff; return device_rows(in); }()[1].lineB);
}

TEST(DeviceRows, TextsFit)
{
	DevicesInputs in = one_implement_bus();
	in.tcAddress.reset();
	in.speedText = "Rev 12.3 km/h";
	in.others.push_back({ 247, 130, 31, 0, 2047 });
	in.others.push_back({ 240, 134, 7, 0, 2047 });
	in.others.push_back({ 252, 29, 31, 0, 2047 });
	in.others.push_back({ 253, 255, 0, 27, 2047 });
	for (const auto &row : device_rows(in))
	{
		EXPECT_LE(to_latin1(row.name).size(), static_cast<std::size_t>(DevName0_LEN)) << row.name;
		EXPECT_LE(to_latin1(row.lineA).size(), static_cast<std::size_t>(DevLineA0_LEN)) << row.lineA;
		EXPECT_LE(to_latin1(row.lineB).size(), static_cast<std::size_t>(DevLineB0_LEN)) << row.lineB;
	}
	EXPECT_LE(devices_title(9, 10).size(), static_cast<std::size_t>(DevicesTitle_LEN));

	// Our TC as TC number 32, with and without another primary, and our Tractor ECU pushed off 240
	in.tcAddress = 253;
	in.tcFunctionInstance = 31;
	in.tecu = OwnTecu::LostAddress;
	in.others.push_back({ 253, 130, 0, 0, 2047 });
	for (int withPrimary = 0; withPrimary < 2; ++withPrimary)
	{
		for (const auto &row : device_rows(in))
		{
			EXPECT_LE(to_latin1(row.lineA).size(), static_cast<std::size_t>(DevLineA0_LEN)) << row.lineA;
			EXPECT_LE(to_latin1(row.lineB).size(), static_cast<std::size_t>(DevLineB0_LEN)) << row.lineB;
		}
		in.others.pop_back();
	}
}

// ISO 11783-10 6.7 / 11783-9 4.4.2.1: primary is function instance 0, not the preferred address
TEST(DeviceRows, PrimaryGoesByFunctionInstance)
{
	DevicesInputs in = one_implement_bus();
	in.tcFunctionInstance = 1; // our TC is number 2, yet holds 247
	in.others.push_back({ 128, 130, 0, 0, 33 });
	auto rows = device_rows(in);
	EXPECT_EQ(UiColour::Red, rows[0].colour);
	EXPECT_EQ("Not primary: TC number 1 is John Deere at 128", rows[0].lineB);
	ASSERT_EQ("Other task controller", rows.back().name);
	EXPECT_EQ("Address 128 · John Deere · TC number 1", rows.back().lineA);
	EXPECT_EQ("Primary task controller", rows.back().lineB);
	EXPECT_EQ(UiColour::Amber, rows.back().colour);

	in.others.pop_back();
	EXPECT_EQ("Not primary: it is TC number 2", device_rows(in)[0].lineB);

	// Another TC at 247 that is TC number 2 is not primary, and ours (number 1) is
	in.tcFunctionInstance = 0;
	in.tcAddress = 128;
	in.others.push_back({ 247, 130, 1, 0, 33 });
	rows = device_rows(in);
	EXPECT_EQ(UiColour::Green, rows[0].colour);
	EXPECT_EQ("Primary task controller", rows[0].lineB);
	EXPECT_EQ("Address 247 · John Deere · TC number 2", rows.back().lineA);
	EXPECT_EQ("Not primary", rows.back().lineB);
	EXPECT_EQ(UiColour::Grey, rows.back().colour);

	// A Tractor ECU at 240 with instance 1 is not primary
	in.others.back() = { 240, 134, 1, 0, 33 };
	in.tecu = OwnTecu::TurnedOff;
	rows = device_rows(in);
	EXPECT_EQ("No primary Tractor ECU on the bus", rows[1].lineB);
	EXPECT_EQ("Not primary", rows.back().lineB);
}

TEST(DeviceRows, AnotherTaskControllerNumber1MakesOursRed)
{
	DevicesInputs in = one_implement_bus();
	in.tcAddress = 128; // both are TC number 1, the other one holds 247
	in.others.push_back({ 247, 130, 0, 0, 33 });
	auto rows = device_rows(in);
	EXPECT_EQ(UiColour::Red, rows[0].colour);
	EXPECT_EQ("TC number 1 is also used by John Deere at 247", rows[0].lineB);
	ASSERT_EQ("Other task controller", rows.back().name);
	EXPECT_EQ("Primary task controller", rows.back().lineB);
	EXPECT_EQ(UiColour::Amber, rows.back().colour);

	// The longest makers and address still fit line 2
	for (const std::uint16_t manufacturer : { 2047, 33, 89 })
	{
		in.others.back() = { 253, 130, 0, 0, manufacturer };
		const std::string longest = device_rows(in)[0].lineB;
		EXPECT_LE(to_latin1(longest).size(), static_cast<std::size_t>(DevLineB0_LEN)) << longest;
	}
}

TEST(DeviceRows, LostTractorEcuAddressIsNotPrimary)
{
	DevicesInputs in = one_implement_bus();
	in.tecu = OwnTecu::LostAddress;
	in.others.push_back({ 240, 134, 0, 0, 33 });
	const auto rows = device_rows(in);
	EXPECT_EQ(UiColour::Red, rows[1].colour);
	EXPECT_EQ("This program: lost address 240 to another ECU", rows[1].lineA);
	EXPECT_EQ("Primary: John Deere at address 240", rows[1].lineB);
	EXPECT_EQ("Other Tractor ECU", rows.back().name);
	EXPECT_EQ("Primary Tractor ECU", rows.back().lineB);
}

// Function codes above 127 depend on industry group and device class (ISO 11783-1 Annex B)
TEST(DeviceRows, FunctionCodesAbove127NeedDeviceClass0)
{
	DevicesInputs in = one_implement_bus();
	in.implements.push_back({ 131, "Sprayer", 6, 8, "", "" });
	in.others.push_back({ 131, 130, 0, 6, 89 }); // sprayer product pressure, connected to us
	in.others.push_back({ 140, 130, 0, 1, 33 }); // tractor rear hitch
	in.others.push_back({ 141, 134, 0, 0, 33, 1 }); // industry group 1 (on-highway)
	const auto rows = device_rows(in);
	EXPECT_EQ((std::vector<std::string>{ "Task controller", "Tractor ECU", "Seeder", "Sprayer", "Virtual terminal", "Tractor", "Implement" }), names(rows));
	EXPECT_EQ("Address 140 · John Deere · function 130", rows[5].lineA);
	EXPECT_EQ("Address 141 · John Deere · function 134", rows[6].lineA);
}

namespace
{
	// The 6 m seeder of the virtual implement: fertiliser 2 x 3 m, seed 8 x 0.75 m, micro fertiliser 4 x 1.5 m
	std::vector<CellGeometry> seeder_geometry()
	{
		std::vector<CellGeometry> geometry;
		for (int i = 0; i < 2; ++i)
		{
			geometry.push_back({ -1500 + 3000 * i, 3000 });
		}
		for (int i = 0; i < 8; ++i)
		{
			geometry.push_back({ -2625 + 750 * i, 750 });
		}
		for (int i = 0; i < 4; ++i)
		{
			geometry.push_back({ -2250 + 1500 * i, 1500 });
		}
		return geometry;
	}

	std::vector<std::uint8_t> run(std::uint8_t first, std::uint8_t count)
	{
		std::vector<std::uint8_t> sections;
		for (std::uint8_t i = 0; i < count; ++i)
		{
			sections.push_back(static_cast<std::uint8_t>(first + i));
		}
		return sections;
	}

	std::vector<BoomInput> seeder_booms()
	{
		return { { "Fertiliser", run(0, 2) }, { "Seed", run(2, 8) }, { "Micro fert.", run(10, 4) } };
	}
} // namespace

TEST(BoomRowLayout, SeederRowsAreDrawnToScale)
{
	const auto layout = layout_boom_rows(seeder_booms(), seeder_geometry(), 325, 96);
	ASSERT_TRUE(layout.toScale);
	ASSERT_EQ(3u, layout.labels.size());
	EXPECT_EQ("Fertiliser 1-2", layout.labels[0].text);
	EXPECT_EQ("Seed 3-10", layout.labels[1].text);
	EXPECT_EQ("Micro fert. 11-14", layout.labels[2].text);
	// Each name over its row's cells
	EXPECT_EQ((std::vector<std::int16_t>{ 15, 47, 79 }), layout.rowY);
	EXPECT_EQ(0, layout.labels[0].y);
	EXPECT_EQ(32, layout.labels[1].y);
	EXPECT_EQ(13, layout.height);
	EXPECT_LE(layout.rowY.back() + layout.height, 96);
	EXPECT_TRUE(layout.separators.empty());
	ASSERT_EQ(14u, layout.cells.size());
	// The left fertiliser half covers the first four seed rows and the first two micro strips
	EXPECT_EQ(layout.cells[0].x, layout.cells[2].x);
	EXPECT_EQ(layout.cells[0].x, layout.cells[10].x);
	EXPECT_EQ(layout.cells[1].x, layout.cells[6].x);
	EXPECT_EQ(layout.cells[1].x, layout.cells[12].x);
	for (const auto &cell : layout.cells)
	{
		EXPECT_LE(cell.x + cell.width, 325);
		EXPECT_EQ(layout.rowY[cell.section < 2 ? 0 : (cell.section < 10 ? 1 : 2)], cell.y);
	}
}

TEST(BoomRowLayout, OneWideSectionSpansTheRowsUnderIt)
{
	// The Amazone: fertiliser 4.5 m in one, seed and micro fertiliser 6 x 0.75 m
	std::vector<CellGeometry> geometry{ { 0, 4500 } };
	for (int boom = 0; boom < 2; ++boom)
	{
		for (int i = 0; i < 6; ++i)
		{
			geometry.push_back({ -1875 + 750 * i, 750 });
		}
	}
	const auto layout = layout_boom_rows({ { "Fertiliser", run(0, 1) }, { "Seed", run(1, 6) }, { "Micro", run(7, 6) } }, geometry, 325, 96);
	ASSERT_TRUE(layout.toScale);
	EXPECT_EQ(1, layout.cells[0].x);
	EXPECT_EQ(322, layout.cells[0].width); // 4.5 m is also the width of the six rows
}

TEST(BoomRowLayout, UnknownGeometrySplitsEachRowEvenly)
{
	auto geometry = seeder_geometry();
	geometry[5].width_mm.reset();
	const auto layout = layout_boom_rows(seeder_booms(), geometry, 325, 96);
	EXPECT_FALSE(layout.toScale);
	EXPECT_EQ(1, layout.cells[0].x);
	EXPECT_EQ(159, layout.cells[0].width);
	EXPECT_EQ(1, layout.cells[2].x);
	EXPECT_EQ(37, layout.cells[2].width);
}

TEST(BoomRowLayout, ManyBoomsStopAtThreeRowsAndTheRestIsCounted)
{
	std::vector<BoomInput> booms;
	for (std::uint8_t i = 0; i < 8; ++i)
	{
		booms.push_back({ "Boom " + std::to_string(i + 1), run(i, 1) });
	}
	const auto layout = layout_boom_rows(booms, {}, 325, 96);
	EXPECT_EQ(MAX_BOOM_ROW_LINES, layout.booms);
	EXPECT_EQ(MAX_BOOM_ROW_LINES, layout.rowY.size());
	EXPECT_EQ(MAX_BOOM_ROW_LINES, layout.cells.size());
	EXPECT_EQ(MAX_BOOM_ROW_LINES, layout.labels.size()) << "three rows still have room for the names";
	EXPECT_EQ(5u, layout.hiddenSections);
	EXPECT_EQ("Some sections are hidden: 3 of 8 shown", hidden_sections_text(layout.hiddenSections, 8));
	EXPECT_EQ("", hidden_sections_text(0, 8));
	EXPECT_EQ(13, layout.height);
	EXPECT_LE(layout.rowY.back() + layout.height, 96);
	EXPECT_TRUE(layout_boom_rows({}, {}, 325, 96).cells.empty());
}

TEST(MountLayoutTest, KindFollowsTheConnectorAndTheBooms)
{
	EXPECT_EQ(MountKind::Rear, mount_kind(std::nullopt, -1500));
	EXPECT_EQ(MountKind::Front, mount_kind(std::nullopt, 1500));
	EXPECT_EQ(MountKind::Rear, mount_kind(3, -800));
	EXPECT_EQ(MountKind::Front, mount_kind(3, 800));
	EXPECT_EQ(MountKind::Trailed, mount_kind(1, -6000));
	EXPECT_EQ(MountKind::Trailed, mount_kind(2, -2500));
	EXPECT_EQ(MountKind::Trailed, mount_kind(10, -6000));
	EXPECT_EQ(MountKind::Rear, mount_kind(0, std::nullopt));
}

TEST(MountLayoutTest, PartsSitInTheOrderOfTheImplement)
{
	const auto front = layout_mount(MountKind::Front, 1500);
	EXPECT_LT(front.boxX, front.line1X);
	EXPECT_LT(front.line1X + front.line1Width, front.tractorX);
	EXPECT_EQ("1.50 m", front.text1);
	EXPECT_FALSE(front.hitchX);

	const auto rear = layout_mount(MountKind::Rear, -1500);
	EXPECT_LT(rear.tractorX, rear.line1X);
	EXPECT_LT(rear.line1X + rear.line1Width, rear.boxX);
	EXPECT_EQ("1.50 m", rear.text1);

	const auto trailed = layout_mount(MountKind::Trailed, -6000);
	ASSERT_TRUE(trailed.hitchX);
	EXPECT_LT(trailed.line1X + trailed.line1Width, *trailed.hitchX);
	EXPECT_LT(*trailed.hitchX, trailed.line2X);
	EXPECT_LT(trailed.line2X + trailed.line2Width, trailed.boxX);
	EXPECT_EQ("", trailed.text1);
	EXPECT_EQ("6.00 m", trailed.text2);
	EXPECT_LE(trailed.boxX + 36, MOUNT_DIAGRAM_WIDTH);
	EXPECT_LE(format_metres(12500).size(), static_cast<std::size_t>(MountText1_LEN));
	EXPECT_FALSE(trailed.wheelX);
	EXPECT_EQ(0u, trailed.line3Width);
}

TEST(MountLayoutTest, TrailedImplementShowsHitchToWheelAndWheelToBooms)
{
	// The demo seeder: connector 5.26 m ahead of the reference point (its axle), booms 1.57 m behind it
	const auto seeder = layout_mount(MountKind::Trailed, -6830, -5260);
	ASSERT_TRUE(seeder.hitchX);
	ASSERT_TRUE(seeder.wheelX);
	EXPECT_LT(*seeder.hitchX, seeder.line2X);
	EXPECT_LT(seeder.line2X + seeder.line2Width, *seeder.wheelX);
	EXPECT_LT(*seeder.wheelX + MOUNT_WHEEL_WIDTH, seeder.line3X + 1);
	EXPECT_LT(seeder.line3X + seeder.line3Width, seeder.boxX);
	EXPECT_EQ("5.26 m", seeder.text2);
	EXPECT_EQ("1.57 m", seeder.text3);
	// The two texts sit over their lines without overlapping
	const int text2End = seeder.line2X + seeder.line2Width / 2 + MOUNT_TEXT_WIDTH / 2;
	const int text3Start = seeder.line3X + seeder.line3Width / 2 - MOUNT_TEXT_WIDTH / 2;
	EXPECT_LE(text2End, text3Start);
	EXPECT_LE(seeder.boxX + 36, MOUNT_DIAGRAM_WIDTH);

	EXPECT_FALSE(layout_mount(MountKind::Trailed, -6830, std::nullopt).wheelX) << "no reference point given";
	EXPECT_FALSE(layout_mount(MountKind::Trailed, -2000, -5000).wheelX) << "the reference point is not between hitch and booms";
}

TEST(BoomRowLayout, GapsAreTheDistancesBetweenTheRows)
{
	auto booms = seeder_booms();
	booms[0].xOffset_mm = -1500;
	booms[1].xOffset_mm = -2400;
	const auto layout = layout_boom_rows(booms, seeder_geometry(), 323, 96);
	ASSERT_EQ(2u, layout.gaps.size());
	EXPECT_EQ("0.90 m", layout.gaps[0].text);
	EXPECT_EQ("", layout.gaps[1].text);
	// Between the first row's cells and the second row's
	EXPECT_GE(layout.gaps[0].y, layout.rowY[0] + layout.height - 7);
	EXPECT_LE(layout.gaps[0].y + 14, layout.rowY[1] + 7);
}

namespace
{
	// The EDW2 spreader: 24 x 1 m, the left twelve on sub-boom 16 and the right twelve on 17, both 1 m behind the hitch
	std::vector<CellGeometry> spreader_geometry()
	{
		std::vector<CellGeometry> geometry;
		for (int i = 0; i < 24; ++i)
		{
			geometry.push_back({ -11500 + 1000 * i, 1000 });
		}
		return geometry;
	}
} // namespace

TEST(BoomRowLayout, HalvesSideBySideShareARowWithASeparator)
{
	const auto layout = layout_boom_rows({ { "Boom 1", run(0, 12), -1000 }, { "Boom 2", run(12, 12), -1000 } }, spreader_geometry(), 399, 96);
	EXPECT_EQ(2u, layout.booms);
	ASSERT_EQ(1u, layout.rowY.size());
	ASSERT_EQ(2u, layout.labels.size());
	EXPECT_EQ("Boom 1 1-12", layout.labels[0].text);
	EXPECT_EQ("Boom 2 13-24", layout.labels[1].text);
	EXPECT_EQ(layout.cells[0].x, layout.labels[0].x);
	EXPECT_EQ(layout.cells[12].x, layout.labels[1].x);
	ASSERT_EQ(1u, layout.separators.size());
	// Between the halves, from the names down to the bottom of the cells
	EXPECT_GT(layout.separators[0].x, layout.cells[11].x + layout.cells[11].width - 3);
	EXPECT_LT(layout.separators[0].x, layout.cells[12].x);
	EXPECT_EQ(0, layout.separators[0].y);
	EXPECT_EQ(layout.rowY[0] + layout.height, layout.separators[0].height);
	EXPECT_TRUE(layout.gaps.empty());

	// Four booms, two at the front and two behind: two rows of two
	auto geometry = spreader_geometry();
	geometry.resize(8);
	const auto four = layout_boom_rows({ { "Boom 1", run(0, 2), -500 }, { "Boom 2", run(2, 2), -500 }, { "Boom 3", run(4, 2), -1500 }, { "Boom 4", run(6, 2), -1500 } },
	                                   { geometry[0], geometry[1], geometry[2], geometry[3], geometry[0], geometry[1], geometry[2], geometry[3] },
	                                   399,
	                                   96);
	ASSERT_EQ(2u, four.rowY.size());
	ASSERT_EQ(4u, four.labels.size());
	EXPECT_EQ("Boom 3 5-6", four.labels[2].text);
	EXPECT_EQ(2u, four.separators.size());
	ASSERT_EQ(1u, four.gaps.size());
	EXPECT_EQ("1.00 m", four.gaps[0].text);
}

TEST(BoomRowLayout, OverlappingBoomsAtOneOffsetKeepARowEach)
{
	// Two dispensers over the same 6 m (the RDS Artemis): they share the offset but not the ground
	std::vector<CellGeometry> geometry{ { 0, 6000 }, { 0, 6000 } };
	const auto layout = layout_boom_rows({ { "Seed", run(0, 1), -1000 }, { "Fertiliser", run(1, 1), -1000 } }, geometry, 399, 96);
	EXPECT_EQ(2u, layout.rowY.size());
	EXPECT_TRUE(layout.separators.empty());
	ASSERT_EQ(1u, layout.gaps.size());
	EXPECT_EQ("", layout.gaps[0].text) << "no distance between booms in the same place";
}

TEST(BoomRowLayout, LongNameIsCutToItsBoom)
{
	const auto layout = layout_boom_rows({ { "Left boom of the spreader", run(0, 12), -1000 }, { "Right", run(12, 12), -1000 } }, spreader_geometry(), 120, 96);
	ASSERT_EQ(2u, layout.labels.size());
	EXPECT_LE(layout.labels[0].x + static_cast<int>(layout.labels[0].text.size()) * BOOM_LABEL_CHAR_WIDTH, layout.labels[1].x);
	EXPECT_EQ(0u, layout.labels[0].text.find("Left"));
}

TEST(BoomRowLayout, LabelsAreLatin1AndKeepTheirSectionNumbers)
{
	const auto label = [](const std::string &name, std::uint8_t first, std::uint8_t count) {
		return layout_boom_rows({ { name, run(first, count) } }, {}, 399, 96).labels.at(0).text;
	};
	EXPECT_EQ(static_cast<std::size_t>(BoomLabel0_LEN), BOOM_LABEL_LENGTH);
	EXPECT_EQ("Micro fertiliser .. 9-16", label("Micro fertiliser tank", 8, 8)) << "shortened to what the label holds";
	EXPECT_EQ("D\xFCnger 1-6", label("D\xC3\xBCnger", 0, 6)) << "UTF-8 to Latin-1";
	// The Precea: its name has a letter Latin-1 lacks
	EXPECT_EQ("Vet?mag lead\xE1si po.. 1-6", label("Vet\xC5\x91mag lead\xC3\xA1si pontja", 0, 6));
	EXPECT_EQ("Exactly nineteen ch 9-16", label("Exactly nineteen ch", 8, 8)) << "24 characters fit";
}

TEST(BoomRowLayout, TheBarStaysWhenTheRowsDoNotDo)
{
	// Five booms of two sections, no offsets known: only three rows fit
	std::vector<BoomInput> booms;
	for (std::uint8_t i = 0; i < 5; ++i)
	{
		booms.push_back({ "Boom", run(static_cast<std::uint8_t>(2 * i), 2) });
	}
	const auto five = layout_boom_rows(booms, {}, 399, 96);
	EXPECT_EQ(4u, five.hiddenSections);
	EXPECT_FALSE(shows_boom_rows(five, false)) << "the bar has all ten";

	booms.resize(3);
	const auto three = layout_boom_rows(booms, {}, 399, 96);
	EXPECT_TRUE(shows_boom_rows(three, false));
	EXPECT_FALSE(shows_boom_rows(three, true)) << "the tap buttons of developer mode lie over the bar";

	booms.resize(1);
	EXPECT_FALSE(shows_boom_rows(layout_boom_rows(booms, {}, 399, 96), false)) << "one boom of equal sections";
	const auto plough = layout_boom_rows({ { "Plough", run(0, 2) } }, { { -500, 1000 }, { 1000, 2000 } }, 399, 96);
	EXPECT_TRUE(shows_boom_rows(plough, false)) << "one boom of unequal sections";
	EXPECT_FALSE(shows_boom_rows(plough, true));
	EXPECT_FALSE(shows_boom_rows(layout_boom_rows({}, {}, 399, 96), false)) << "nothing to draw";
}

TEST(ImplementName, WithoutDesignatorsTheSoftwareNamesIt)
{
	EXPECT_EQ("PWRW_II_ISO_SIM (primary tillage)", implement_name_without_designator("PWRW_II_ISO_SIM,1.03,2017-2-9", 2));
	EXPECT_EQ("E_COM_UD_DEMO (seeder)", implement_name_without_designator("E_COM_UD_DEMO,1.13.0.24,2022-01-", 4));
	EXPECT_EQ("Spreader", implement_name_without_designator("", 5)) << "nothing else to go by";
	EXPECT_EQ("Spreader", implement_name_without_designator(" ,1.0", 5));
	EXPECT_EQ("NW110-M.012 (sprayer)", implement_name_without_designator(" NW110-M.012 ", 6));
}

TEST(MountLayoutTest, SideShiftMovesTheTractor)
{
	EXPECT_EQ(0, mount_side_offset(0));
	EXPECT_EQ(0, mount_side_offset(40));
	EXPECT_EQ(3, mount_side_offset(60)) << "small, but visible";
	EXPECT_EQ(5, mount_side_offset(500));
	EXPECT_EQ(-5, mount_side_offset(-500));
	EXPECT_EQ(8, mount_side_offset(2000)) << "at most 8 px";
}

// The Kverneland reversible plough: 16 sections on one element, 7 x 0.128 m per turn side and the 2.104 m minimum
// width in the middle. One boom, but the widths differ, so it is worth drawing to scale.
TEST(BoomRowLayout, OneBoomWithUnequalWidthsIsDrawnToScale)
{
	std::vector<CellGeometry> geometry;
	for (int i = 0; i < 7; ++i)
	{
		geometry.push_back({ -2936 + 128 * i, 128 });
	}
	geometry.push_back({ -1052, 2104 });
	geometry.push_back({ 1052, 2104 });
	for (int i = 0; i < 7; ++i)
	{
		geometry.push_back({ 2168 + 128 * i, 128 });
	}
	const auto layout = layout_boom_rows({ { "Plough", run(0, 16) } }, geometry, 323, 96);
	ASSERT_TRUE(layout.toScale);
	EXPECT_TRUE(layout.unequalWidths);
	ASSERT_EQ(16u, layout.cells.size());
	EXPECT_GT(layout.cells[7].width, 10 * layout.cells[0].width);
	EXPECT_LE(layout.cells[15].x + layout.cells[15].width, 323);

	std::vector<CellGeometry> even;
	for (int i = 0; i < 12; ++i)
	{
		even.push_back({ -2750 + 500 * i, 500 });
	}
	const auto psd = layout_boom_rows({ { "PSD", run(0, 12) } }, even, 323, 96);
	EXPECT_TRUE(psd.toScale);
	EXPECT_FALSE(psd.unequalWidths);
}
