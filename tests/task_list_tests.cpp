/**
 * @brief Unit tests for the VT task list: the line about the visit, the rows and the pages.
 */

#include "task_list.hpp"

#include <gtest/gtest.h>

#include <ctime>
#include <optional>
#include <string>
#include <vector>

constexpr const char *FIELD = "North 40";

class TaskListTest : public testing::Test
{
protected:
	void SetUp() override
	{
		store.tasks.push_back({ FIELD, false, { { "2026-12-22T13:05:00", "", {} } } });
	}

	TaskPeriod &period()
	{
		return store.tasks[0].periods[0];
	}

	void offer(const std::string &name, int status = 1, bool current = false, const std::string &field = FIELD)
	{
		offered.push_back({ { "folder", "TSK" + std::to_string(offered.size() + 1), name, {} }, field, status, true, current });
	}

	std::time_t now() const
	{
		std::tm local{};
		local.tm_year = 2026 - 1900;
		local.tm_mon = 11;
		local.tm_mday = 22;
		local.tm_hour = 16;
		local.tm_isdst = -1;
		return std::mktime(&local);
	}

	TaskListPage list(std::size_t page = 0) const
	{
		return compute_task_list(store, visit, offered, now(), page);
	}

	TaskStore store;
	std::optional<Visit> visit{ Visit{ 0, 0 } };
	std::vector<office_tasks::Offered> offered;
};

TEST_F(TaskListTest, NoVisit)
{
	visit.reset();
	offer("Spraying");
	const TaskListPage result = list();
	EXPECT_EQ(result.work, "Open a field in AgOpenGPS to pick a task");
	EXPECT_FALSE(result.canPick);
	EXPECT_EQ(result.noneState, "");
	ASSERT_EQ(result.rows.size(), 1u);
	EXPECT_EQ(result.rows[0].name, "Spraying");
	EXPECT_EQ(result.rows[0].field, FIELD);
}

TEST_F(TaskListTest, AVisitOfToday)
{
	EXPECT_EQ(list().work, "North 40, since 13:05, belongs to:");
	EXPECT_TRUE(list().canPick);
	period().stop = "2026-12-22T15:20:00";
	EXPECT_EQ(list().work, "North 40, 13:05 to 15:20, belongs to:");
}

TEST_F(TaskListTest, AVisitOfAnotherDay)
{
	period().start = "2026-12-20T13:05:00";
	EXPECT_EQ(list().work, "North 40, since 12-20 13:05, belongs to:");
	period().stop = "2026-12-20T15:20:00";
	EXPECT_EQ(list().work, "North 40, 12-20 13:05 to 15:20, belongs to:");
	period().start = "";
	period().stop = "broken";
	EXPECT_EQ(list().work, "North 40, ? ? to ?, belongs to:");
}

TEST_F(TaskListTest, ALongFieldNameIsShortened)
{
	store.tasks[0].field = std::string(40, 'N');
	const std::string work = list().work;
	EXPECT_EQ(work.size(), TASK_LIST_WORK_LENGTH);
	EXPECT_TRUE(work.ends_with("N.., since 13:05, belongs to:")) << work;
}

TEST_F(TaskListTest, States)
{
	offer("A", 1);
	offer("B", 2);
	offer("C", 3);
	offer("D", 3, true);
	const TaskListPage result = list();
	ASSERT_EQ(result.rows.size(), 4u);
	EXPECT_EQ(result.rows[0].state, "planned");
	EXPECT_EQ(result.rows[1].state, "running");
	EXPECT_EQ(result.rows[2].state, "paused");
	EXPECT_EQ(result.rows[3].state, "now");
}

TEST_F(TaskListTest, Pages)
{
	EXPECT_EQ(list().title, "Task list");
	EXPECT_EQ(list().pages, 1u);
	EXPECT_TRUE(list().rows.empty());
	for (int i = 1; i <= 7; ++i)
	{
		offer("Task " + std::to_string(i));
	}
	EXPECT_EQ(list().title, "Task list");
	EXPECT_EQ(list().pages, 1u);
	EXPECT_EQ(list().rows.size(), 7u);

	offer("Task 8");
	EXPECT_EQ(list().title, "Task list 1/2");
	EXPECT_EQ(list().rows.size(), 7u);
	const TaskListPage pastTheEnd = list(5);
	EXPECT_EQ(pastTheEnd.page, 1u);
	EXPECT_EQ(pastTheEnd.pages, 2u);
	EXPECT_EQ(pastTheEnd.title, "Task list 2/2");
	ASSERT_EQ(pastTheEnd.rows.size(), 1u);
	EXPECT_EQ(pastTheEnd.rows[0].name, "Task 8");
}

TEST_F(TaskListTest, NoOfficeTaskIsNowUntilTheVisitIsInOne)
{
	EXPECT_EQ(list().noneState, "now");
	store.tasks[0].office = OfficeLink{ "folder", "TSK1", "Spraying", {} };
	EXPECT_EQ(list().noneState, "");
}

TEST_F(TaskListTest, Names)
{
	offer("");
	offer("K\xC3\xA4"
	      "ferfeld",
	      1,
	      false,
	      "K\xC3\xA4"
	      "ferfeld");
	store.tasks[0].field = "K\xC3\xA4"
	                       "ferfeld";
	const TaskListPage result = list();
	ASSERT_EQ(result.rows.size(), 2u);
	EXPECT_EQ(result.rows[0].name, "TSK1");
	EXPECT_EQ(result.rows[1].name, "K\xE4"
	                               "ferfeld");
	EXPECT_EQ(result.rows[1].field, "K\xE4"
	                                "ferfeld");
	EXPECT_EQ(result.work, "K\xE4"
	                       "ferfeld, since 13:05, belongs to:");
}

TEST_F(TaskListTest, TasksThatLookTheSameShowTheirId)
{
	offer("Spraying");
	offer("Spraying", 3);
	offer("Spraying", 1, false, "South");
	offer("Seeding");
	offer(std::string(40, 'N') + "1");
	offer("Mowing");
	offer("Rolling");
	offer(std::string(40, 'N') + "2");
	std::vector<std::string> names;
	for (const std::size_t page : { 0, 1 })
	{
		for (const TaskListRow &row : list(page).rows)
		{
			names.push_back(row.name);
		}
	}
	const std::vector<std::string> expected{ "Spraying (TSK1)", "Spraying (TSK2)", "Spraying", "Seeding", std::string(26, 'N') + ".. (TSK5)", "Mowing", "Rolling", std::string(26, 'N') + ".. (TSK8)" };
	EXPECT_EQ(expected, names);
	EXPECT_EQ(TASK_LIST_NAME_LENGTH, names[4].size());
}

TEST_F(TaskListTest, FieldsThatLookTheSameShowTheTasksId)
{
	offer("Spraying", 1, false, std::string(TASK_LIST_FIELD_LENGTH, 'F') + "1");
	offer("Spraying", 1, false, std::string(TASK_LIST_FIELD_LENGTH, 'F') + "2");
	const std::vector<TaskListRow> rows = list().rows;
	EXPECT_EQ("Spraying (TSK1)", rows.at(0).name);
	EXPECT_EQ("Spraying (TSK2)", rows.at(1).name);
	EXPECT_EQ(std::string(TASK_LIST_FIELD_LENGTH - 2, 'F') + "..", rows.at(0).field);
}
