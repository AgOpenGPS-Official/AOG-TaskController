/**
 * @brief Unit tests for office_tasks: which tasks of the office file are offered, and in which order.
 */

#include "office_tasks.hpp"

#include <gtest/gtest.h>

constexpr const char *FOLDER = "0002_2026-12-22";
constexpr const char *OLD_FOLDER = "0001_2026-12-20";

class OfficeTasksTest : public testing::Test
{
protected:
	void add_file_task(const std::string &id, const std::string &field, int status)
	{
		file.tasks.push_back({ id, "Task " + id, field, status, {} });
	}

	/// @returns a visit to the new record
	Visit add_record(const std::string &field, bool finished, const std::optional<OfficeLink> &office)
	{
		store.tasks.push_back({ field, finished, { TaskPeriod{} }, office });
		return { store.tasks.size() - 1, 0 };
	}

	OfficeLink link(const std::string &folder, const std::string &id) const
	{
		return { folder, id, "Task " + id, {} };
	}

	void add_tasks()
	{
		add_file_task("A", "North", 1);
		add_file_task("B", "Cojali", 1);
		add_file_task("C", "Cojali", 4);
		add_file_task("D", "Cojali", 2);
		add_file_task("E", "Cojali", 1);
		add_file_task("F", "", 3);
		add_file_task("G", "Cojali", 0);
		file.tasks[1].totals = { { 7, "AB", 2, 116, 500 } };
		add_record("Cojali", true, link(FOLDER, "D"));
		add_record("Cojali", false, link(FOLDER, "E"));
	}

	std::vector<std::string> summary(const std::vector<office_tasks::Offered> &offered) const
	{
		std::vector<std::string> lines;
		for (const office_tasks::Offered &task : offered)
		{
			lines.push_back(task.link.task + " " + std::to_string(task.status) + (task.matches ? " matches" : "") + (task.current ? " current" : ""));
		}
		return lines;
	}

	TaskStore store;
	isoxml::OfficeFile file;
};

TEST_F(OfficeTasksTest, SameField)
{
	EXPECT_TRUE(office_tasks::same_field("Cojali", " cojali "));
	EXPECT_TRUE(office_tasks::same_field("Cojali", "Cojali 2026-12-22"));
	EXPECT_TRUE(office_tasks::same_field(" Cojali", "Cojali"));
	for (const char *opened : { "Cojali2", "Coja", "" })
	{
		EXPECT_FALSE(office_tasks::same_field("Cojali", opened)) << opened;
	}
	EXPECT_FALSE(office_tasks::same_field("", ""));
	EXPECT_FALSE(office_tasks::same_field("", "North"));
}

TEST_F(OfficeTasksTest, OffersInOrder)
{
	add_tasks();
	add_record("Cojali", true, link(OLD_FOLDER, "B"));
	const Visit visit = add_record("Cojali", false, std::nullopt);

	const auto offered = office_tasks::offered(store, visit, file, FOLDER);

	ASSERT_EQ((std::vector<std::string>{ "B 1 matches", "E 3 matches", "A 1", "F 3" }), summary(offered));
	EXPECT_EQ(FOLDER, offered[0].link.folder);
	EXPECT_EQ("Task B", offered[0].link.name);
	ASSERT_EQ(1u, offered[0].link.totals.size());
	EXPECT_EQ(500, offered[0].link.totals[0].value);
	EXPECT_EQ("Cojali", offered[0].field);
}

TEST_F(OfficeTasksTest, NothingMatchesWithoutAVisit)
{
	add_tasks();

	const auto offered = office_tasks::offered(store, std::nullopt, file, FOLDER);

	EXPECT_EQ((std::vector<std::string>{ "A 1", "B 1", "E 3", "F 3" }), summary(offered));
}

TEST_F(OfficeTasksTest, TheCurrentOneIsAlwaysThere)
{
	add_tasks();
	const Visit finished = add_record("Cojali", true, link(FOLDER, "B"));
	const std::vector<std::string> expected{ "B 3 matches current", "E 3 matches", "A 1", "F 3" };

	EXPECT_EQ(expected, summary(office_tasks::offered(store, finished, file, FOLDER)));

	file.tasks[1].status = 4;
	EXPECT_EQ(expected, summary(office_tasks::offered(store, finished, file, FOLDER)));

	const Visit old = add_record("Cojali 2026-12-20", false, link(OLD_FOLDER, "B"));
	const auto offered = office_tasks::offered(store, old, file, FOLDER);
	ASSERT_EQ(expected, summary(offered));
	EXPECT_EQ(OLD_FOLDER, offered[0].link.folder);
	EXPECT_EQ("Cojali 2026-12-20", offered[0].field);
}
