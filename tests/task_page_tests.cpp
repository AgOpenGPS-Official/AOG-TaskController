/**
 * @brief Unit tests for the VT task page: the texts, the pages per implement and the totals with their units.
 */

#include "task_page.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <ctime>
#include <functional>
#include <map>
#include <string>
#include <vector>

constexpr std::uint16_t TOTAL_AREA = 116;
constexpr std::uint16_t WORK_TIME = 119;
constexpr std::uint16_t TOTAL_MASS = 81;
constexpr std::uint16_t VOLUME_ML = 351;
constexpr std::uint16_t COUNT = 82;
constexpr std::uint16_t NOT_SETTABLE_AREA = 271;
constexpr std::uint64_t FIRST_NAME = 0xA1;
constexpr std::uint64_t SECOND_NAME = 0xA2;

class TaskPageTest : public testing::Test
{
protected:
	void SetUp() override
	{
		store.devices.push_back({ FIRST_NAME, "", "" });
		names[FIRST_NAME] = "Sprayer";
	}

	std::size_t add_device(std::uint64_t name, const std::string &displayName)
	{
		store.devices.push_back({ name, "", "" });
		names[name] = displayName;
		return store.devices.size() - 1;
	}

	Task &add_task(const std::string &field, const std::vector<std::string> &starts)
	{
		Task task;
		task.field = field;
		for (const std::string &start : starts)
		{
			task.periods.push_back({ start, "", {} });
		}
		store.tasks.push_back(task);
		return store.tasks.back();
	}

	void add_value(std::size_t device, std::uint16_t ddi, std::int32_t value, std::size_t task = 0, bool settable = true, std::uint16_t element = 1)
	{
		store.tasks[task].periods.back().values.push_back({ device, element, ddi, value, settable });
	}

	void add_element_value(std::uint16_t element, std::uint16_t ddi, std::int32_t value)
	{
		add_value(0, ddi, value, 0, true, element);
	}

	void add_element(std::uint16_t element, const std::string &designator)
	{
		store.devices[0].xml += "<DET A=\"DET-" + std::to_string(element) + "\" B=\"1\" C=\"3\" D=\"" + designator + "\" E=\"" + std::to_string(element) + "\" F=\"0\">\n";
	}

	std::vector<std::string> names_on_page() const
	{
		std::vector<std::string> result;
		for (const TaskTotalText &row : page().totals)
		{
			result.push_back(row.name);
		}
		return result;
	}

	TaskPage page_at(std::size_t pageNumber, bool running = true) const
	{
		return compute_task_page(store, ShownTask{ 0, running }, inputs(), pageNumber);
	}

	TaskPage page(bool running = true) const
	{
		return page_at(0, running);
	}

	TaskPageInputs inputs() const
	{
		return { lookup(), readTimes, now() };
	}

	std::time_t now() const
	{
		std::tm local{};
		local.tm_year = 2026 - 1900;
		local.tm_mon = 11;
		local.tm_mday = 17;
		local.tm_hour = 11;
		local.tm_isdst = -1;
		return std::mktime(&local);
	}

	std::function<std::string(std::uint64_t)> lookup() const
	{
		return [this](std::uint64_t name) {
			const auto found = names.find(name);
			return found == names.end() ? std::string() : found->second;
		};
	}

	TaskStore store;
	std::map<std::uint64_t, std::string> names;
	std::map<std::size_t, std::string> readTimes{ { 0, "2026-12-17T10:30:00" } };
};

TEST_F(TaskPageTest, FormatTotal)
{
	EXPECT_EQ(format_total(116, 123400), "12.34 ha");
	EXPECT_EQ(format_total(119, 13931), "3:52:11");
	EXPECT_EQ(format_total(119, 360000), "100:00:00");
	EXPECT_EQ(format_total(117, 5400000), "5.40 km");
	EXPECT_EQ(format_total(351, 1820500), "1820.5 l");
	EXPECT_EQ(format_total(80, 1820), "1820 l");
	EXPECT_EQ(format_total(81, 250), "250 kg");
	EXPECT_EQ(format_total(352, 2500), "2.5 kg");
	EXPECT_EQ(format_total(82, 42), "42");
	EXPECT_EQ(format_total(0xE001, 7), "7");
}

TEST_F(TaskPageTest, NoTask)
{
	const TaskPage result = compute_task_page(store, std::nullopt, inputs(), 0);
	EXPECT_EQ(result.title, "Task");
	EXPECT_EQ(result.field, "No field opened yet");
	EXPECT_TRUE(result.state.empty());
	EXPECT_TRUE(result.started.empty());
	EXPECT_TRUE(result.implement.empty());
	EXPECT_TRUE(result.totals.empty());
	EXPECT_TRUE(result.finishButton.empty());
	EXPECT_EQ(result.page, 0u);
}

TEST_F(TaskPageTest, RunningTask)
{
	add_task("North 40", { "2026-12-17T07:00:00", "2026-12-17T08:10:00" }).periods[0].stop = "2026-12-17T07:30:00";
	add_value(0, TOTAL_AREA, 123400);
	const TaskPage result = page();
	EXPECT_EQ(result.field, "North 40");
	EXPECT_EQ(result.state, "RUNNING");
	EXPECT_EQ(result.started, "Open 3 h 20 min   periods 2");
	EXPECT_EQ(result.finishButton, "Finish task");
	EXPECT_EQ(result.implement, "Sprayer   read 10:30");
	ASSERT_EQ(result.totals.size(), 1u);
	EXPECT_EQ(result.totals[0].name, "Implement area");
	EXPECT_EQ(result.totals[0].value, "12.34 ha");
}

TEST_F(TaskPageTest, FinishedWhileRunning)
{
	add_task("North 40", { "2026-12-17T08:10:00" }).finished = true;
	const TaskPage result = page();
	EXPECT_EQ(result.state, "FINISHES ON CLOSE");
	EXPECT_EQ(result.finishButton, "Keep task open");
}

TEST_F(TaskPageTest, PausedAndFinished)
{
	Task &task = add_task("North 40", { "2026-12-17T08:10:00" });
	EXPECT_EQ(page(false).state, "PAUSED");
	task.finished = true;
	EXPECT_EQ(page(false).state, "FINISHED");
}

TEST_F(TaskPageTest, TwoImplementsMakeTwoPages)
{
	const std::size_t second = add_device(SECOND_NAME, "Spreader");
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_value(0, TOTAL_AREA, 100);
	add_value(second, WORK_TIME, 60);

	const TaskPage first = page_at(0);
	EXPECT_EQ(first.title, "Task 1/2");
	EXPECT_EQ(first.implement, "Sprayer   read 10:30");
	const TaskPage next = page_at(1);
	EXPECT_EQ(next.title, "Task 2/2");
	EXPECT_EQ(next.implement, "Spreader   not connected");
	ASSERT_EQ(next.totals.size(), 1u);
	EXPECT_EQ(next.totals[0].name, "Work time");
	const TaskPage pastTheEnd = page_at(2);
	EXPECT_EQ(pastTheEnd.page, 1u);
	EXPECT_EQ(pastTheEnd.pages, 2u);
	EXPECT_EQ(pastTheEnd.title, "Task 2/2");
}

TEST_F(TaskPageTest, AnOfficeTaskIsNamedBehindTheField)
{
	Task &task = add_task("Cojali", { "2026-12-17T08:10:00" });
	task.office = OfficeLink{ "folder", "TSK1", "Sprayer Formation", {} };
	EXPECT_EQ(page().field, "Cojali: Sprayer Formation");
	task.office->name.clear();
	EXPECT_EQ(page().field, "Cojali: TSK1");
	task.office->name = "Sprayer Formation";
	task.field = "A very long field name";
	EXPECT_EQ(page().field, "A very long f..: Sprayer Formation");
}

TEST_F(TaskPageTest, NineTotalsMakeTwoPages)
{
	add_task("North 40", { "2026-12-17T08:10:00" });
	for (std::int32_t i = 0; i < 9; ++i)
	{
		add_value(0, 0xE001 + i, i);
	}
	const TaskPage first = page_at(0);
	const TaskPage second = page_at(1);
	EXPECT_EQ(first.totals.size(), 8u);
	EXPECT_EQ(second.totals.size(), 1u);
	EXPECT_EQ(first.implement, "Sprayer   read 10:30");
	EXPECT_EQ(second.implement, "Sprayer   read 10:30");
	EXPECT_EQ(second.title, "Task 2/2");
}

TEST_F(TaskPageTest, NotSettableTotalsAndEmptyImplementsAreLeftOut)
{
	const std::size_t second = add_device(SECOND_NAME, "Spreader");
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_value(0, NOT_SETTABLE_AREA, 5, 0, false);
	add_value(second, NOT_SETTABLE_AREA, 5, 0, false);
	add_value(second, TOTAL_AREA, 100);
	const TaskPage result = page_at(0);
	EXPECT_EQ(result.title, "Task");
	EXPECT_EQ(result.implement, "Spreader   not connected");
	ASSERT_EQ(result.totals.size(), 1u);
	EXPECT_EQ(result.totals[0].name, "Implement area");
}

TEST_F(TaskPageTest, ValuesComeFromTheLastPeriod)
{
	add_task("North 40", { "2026-12-17T07:00:00", "2026-12-17T08:10:00" });
	store.tasks[0].periods[0].values.push_back({ 0, 1, TOTAL_AREA, 100 });
	add_value(0, TOTAL_AREA, 200000);
	const TaskPage result = page();
	ASSERT_EQ(result.totals.size(), 1u);
	EXPECT_EQ(result.totals[0].value, "20.00 ha");
}

TEST_F(TaskPageTest, UnknownImplement)
{
	names.clear();
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_value(0, TOTAL_AREA, 100);
	EXPECT_EQ(page().implement, "Implement 1   read 10:30");
}

TEST_F(TaskPageTest, NamesAreLatin1)
{
	add_task("D\xC3\xBCnger", { "2026-12-17T08:10:00" });
	EXPECT_EQ(page().field, "D\xFCnger");
	store.tasks[0].field = "D\xFCnger";
	EXPECT_EQ(page().field, "D?nger");
	store.tasks[0].field = std::string(248, 'x');
	EXPECT_EQ(page().field.size(), 248u);
}

TEST_F(TaskPageTest, OpenTimeAddsPeriods)
{
	Task &task = add_task("North 40", { "2026-12-17T08:00:00", "2026-12-17T09:00:00", "2026-12-17T10:50:00" });
	task.periods[0].stop = "2026-12-17T08:10:00";
	task.periods[1].stop = "2026-12-17T09:20:00";
	EXPECT_EQ(page().started, "Open 0 h 40 min   periods 3");
}

TEST_F(TaskPageTest, ABrokenTimeIsSkipped)
{
	Task &task = add_task("North 40", { "2026-12-17T08:00:00", "broken", "2026-12-17T10:00:00", "2026-12-17T10:50:00" });
	task.periods[0].stop = "2026-12-17T08:10:00";
	task.periods[1].stop = "2026-12-17T09:20:00";
	task.periods[2].stop = "2026-12-17T09:00:00";
	EXPECT_EQ(page().started, "Open 0 h 20 min   periods 4");
}

TEST_F(TaskPageTest, ReadTimeAndNotConnected)
{
	const std::size_t second = add_device(SECOND_NAME, "Spreader");
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_value(0, TOTAL_AREA, 100);
	add_value(second, TOTAL_AREA, 100);
	EXPECT_EQ(page_at(0).implement, "Sprayer   read 10:30");
	EXPECT_EQ(page_at(1).implement, "Spreader   not connected");
	EXPECT_EQ(page_at(0, false).implement, "Sprayer");
	EXPECT_EQ(page_at(1, false).implement, "Spreader");
	readTimes[0] = "";
	EXPECT_EQ(page_at(0).implement, "Sprayer");
}

TEST_F(TaskPageTest, WorkRateAndAverageRates)
{
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_value(0, TOTAL_AREA, 20000);
	add_value(0, WORK_TIME, 7200);
	add_value(0, VOLUME_ML, 300000);
	add_value(0, COUNT, 160000);
	const TaskPage result = page();
	ASSERT_EQ(result.totals.size(), 7u);
	EXPECT_EQ(result.totals[4].name, "Work rate");
	EXPECT_EQ(result.totals[4].value, "1.00 ha/h");
	EXPECT_EQ(result.totals[5].name, "Average volume");
	EXPECT_EQ(result.totals[5].value, "150.0 l/ha");
	EXPECT_EQ(result.totals[6].name, "Average count");
	EXPECT_EQ(result.totals[6].value, "80000 /ha");
}

TEST_F(TaskPageTest, NoRateWithoutAreaOrTime)
{
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_value(0, WORK_TIME, 7200);
	add_value(0, VOLUME_ML, 300000);
	EXPECT_EQ(page().totals.size(), 2u);
	add_value(0, TOTAL_AREA, 20000);
	store.tasks[0].periods.back().values[0].value = 0;
	const TaskPage noTime = page();
	ASSERT_EQ(noTime.totals.size(), 4u);
	EXPECT_EQ(noTime.totals[3].name, "Average volume");
}

TEST_F(TaskPageTest, ButtonsPerState)
{
	Task &task = add_task("North 40", { "2026-12-17T08:10:00" });
	EXPECT_EQ(page(true).finishButton, "Finish task");
	EXPECT_EQ(page(false).finishButton, "Finish task");
	task.finished = true;
	EXPECT_EQ(page(true).finishButton, "Keep task open");
	EXPECT_EQ(page(false).finishButton, "Reopen task");
}

TEST_F(TaskPageTest, RepeatedDdisGetTheNameOfTheirElement)
{
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_element(0, "Precea");
	add_element(7, "Fertiliser tank");
	add_element(9, "Micro tank");
	add_element_value(0, WORK_TIME, 7200);
	add_element_value(7, TOTAL_MASS, 600);
	add_element_value(7, TOTAL_AREA, 20000);
	add_element_value(9, TOTAL_MASS, 100);
	add_element_value(9, TOTAL_AREA, 50000);
	const std::vector<std::string> expected{ "Work time", "Fertiliser tank: mass", "Fertiliser tank: area", "Micro tank: mass", "Micro tank: area", "Work rate", "Fertiliser tank: avg mass", "Micro tank: avg mass" };
	EXPECT_EQ(names_on_page(), expected);
	const TaskPage result = page();
	EXPECT_EQ(result.totals[5].value, "2.50 ha/h");
	EXPECT_EQ(result.totals[6].value, "300.0 kg/ha");
	EXPECT_EQ(result.totals[7].value, "20.0 kg/ha");
}

TEST_F(TaskPageTest, ElementNameFallbacksAndEscapes)
{
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_element(3, "A &amp; B &lt;&#9;&apos;&quot;");
	add_element(8, "");
	for (std::uint16_t element : { 3, 8, 9 })
	{
		add_element_value(element, TOTAL_AREA, 100);
	}
	const std::vector<std::string> expected{ "A & B < '\": area", "Element 8: area", "Element 9: area" };
	EXPECT_EQ(names_on_page(), expected);
}

TEST_F(TaskPageTest, LongElementNameIsShortened)
{
	add_task("North 40", { "2026-12-17T08:10:00" });
	add_element(3, "Microgranulate tank number one");
	add_element_value(3, TOTAL_AREA, 100);
	add_element_value(4, TOTAL_AREA, 100);
	const std::vector<std::string> names = names_on_page();
	ASSERT_EQ(names.size(), 2u);
	EXPECT_EQ(names[0], "Microgranulate tank..: area");
	EXPECT_EQ(names[0].size(), TASK_TOTAL_NAME_LENGTH);
	EXPECT_EQ(names[1], "Element 4: area");
}

TEST(ImportStatusTest, TellsWhetherImportCanBePressed)
{
	const ImportStatus noFolder = import_status(false, false, "");
	EXPECT_EQ(noFolder.text, "No TASKDATA folder in office/import");
	EXPECT_FALSE(noFolder.enabled);
	const ImportStatus imported = import_status(false, true, "Imported: 4 tasks");
	EXPECT_EQ(imported.text, "Imported: 4 tasks");
	EXPECT_FALSE(imported.enabled);
	const ImportStatus fieldOpen = import_status(true, true, "Imported: 4 tasks");
	EXPECT_EQ(fieldOpen.text, "Close the field to import");
	EXPECT_FALSE(fieldOpen.enabled);
	const ImportStatus ready = import_status(true, false, "");
	EXPECT_EQ(ready.text, "TASKDATA folder found, ready to import");
	EXPECT_TRUE(ready.enabled);
	const ImportStatus refused = import_status(true, false, "Not imported: No TASKDATA.XML in the folder");
	EXPECT_EQ(refused.text, "Not imported: No TASKDATA.XML in the folder");
	EXPECT_TRUE(refused.enabled);

	// The pool's line holds 56 characters
	for (const ImportStatus &status : { noFolder, fieldOpen, ready })
	{
		EXPECT_LE(status.text.size(), 56u) << status.text;
	}
}
