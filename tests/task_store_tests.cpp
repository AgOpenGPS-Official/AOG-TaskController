/**
 * @brief Unit tests for TaskStore: saving and loading tasks.json, and what happens to a file that can't be used.
 */

#include "task_store.hpp"

#include <gtest/gtest.h>
#include <ctime>
#include <fstream>
#include <sstream>

class TaskStoreTest : public testing::Test
{
protected:
	void SetUp() override
	{
		directory = std::filesystem::path(testing::TempDir()) / "task_store_tests" / testing::UnitTest::GetInstance()->current_test_info()->name();
		std::filesystem::remove_all(directory);
		std::filesystem::create_directories(directory);
		path = directory / "tasks.json";
	}

	void write_file(const std::filesystem::path &file, const std::string &text) const
	{
		std::ofstream(file, std::ios::binary) << text;
	}

	std::string read_file(const std::filesystem::path &file) const
	{
		std::ifstream in(file, std::ios::binary);
		std::ostringstream text;
		text << in.rdbuf();
		return text.str();
	}

	std::filesystem::path bad_path(std::time_t time) const
	{
		return directory / ("tasks.json." + std::to_string(time) + ".bad");
	}

	std::filesystem::path directory;
	std::filesystem::path path;
};

TEST_F(TaskStoreTest, SavedTasksLoadAgain)
{
	TaskStore store;
	store.devices.push_back({ 0xA00C8400073FFFC7, "31303054534554", "<DVC/>" });
	store.tasks.push_back({ "North 40", false, { { "2026-12-10T08:00:00", "2026-12-10T08:30:00", {} }, { "2026-12-10T08:45:00", "2026-12-10T09:00:00", { { 0, 1, 116, 5000000000 } }, { { 0, "2026-12-10T08:45:00", "2026-12-10T08:50:00" } } } } });
	store.tasks.push_back({ "South", true, {} });
	ASSERT_TRUE(store.save(path, "2026-12-10T09:00:00"));

	TaskStore loaded;
	ASSERT_TRUE(loaded.load(path));
	ASSERT_EQ(1u, loaded.devices.size());
	EXPECT_EQ(0xA00C8400073FFFC7u, loaded.devices[0].name);
	EXPECT_EQ("31303054534554", loaded.devices[0].structureLabel);
	EXPECT_EQ("<DVC/>", loaded.devices[0].xml);
	ASSERT_EQ(2u, loaded.tasks.size());
	EXPECT_EQ("North 40", loaded.tasks[0].field);
	EXPECT_FALSE(loaded.tasks[0].finished);
	ASSERT_EQ(2u, loaded.tasks[0].periods.size());
	EXPECT_EQ("2026-12-10T08:00:00", loaded.tasks[0].periods[0].start);
	EXPECT_EQ("2026-12-10T08:30:00", loaded.tasks[0].periods[0].stop);
	EXPECT_TRUE(loaded.tasks[0].periods[0].values.empty());
	EXPECT_EQ("2026-12-10T09:00:00", loaded.tasks[0].periods[1].stop);
	EXPECT_TRUE(loaded.tasks[0].periods[0].allocations.empty());
	ASSERT_EQ(1u, loaded.tasks[0].periods[1].allocations.size());
	const DeviceAllocation &allocation = loaded.tasks[0].periods[1].allocations[0];
	EXPECT_EQ(0u, allocation.device);
	EXPECT_EQ("2026-12-10T08:45:00", allocation.start);
	EXPECT_EQ("2026-12-10T08:50:00", allocation.stop);
	ASSERT_EQ(1u, loaded.tasks[0].periods[1].values.size());
	const TotalValue &value = loaded.tasks[0].periods[1].values[0];
	EXPECT_EQ(0u, value.device);
	EXPECT_EQ(1, value.element);
	EXPECT_EQ(116, value.ddi);
	EXPECT_EQ(5000000000, value.value);
	EXPECT_EQ("South", loaded.tasks[1].field);
	EXPECT_TRUE(loaded.tasks[1].finished);
	EXPECT_TRUE(loaded.tasks[1].periods.empty());
	EXPECT_FALSE(loaded.interrupted.has_value());
}

TEST_F(TaskStoreTest, TheSettableFlagIsKept)
{
	TaskStore store;
	store.devices.push_back({ 1, "31303054534554", "<DVC/>" });
	store.tasks.push_back({ "North", false, { { "T1", "T2", { { 0, 1, 116, 5, true }, { 0, 1, 271, 7, false } } } } });
	ASSERT_TRUE(store.save(path, "T2"));

	TaskStore loaded;
	ASSERT_TRUE(loaded.load(path));
	const std::vector<TotalValue> &values = loaded.tasks.at(0).periods.at(0).values;
	ASSERT_EQ(2u, values.size());
	EXPECT_TRUE(values[0].settable);
	EXPECT_FALSE(values[1].settable);

	write_file(path, R"({"saved":"T2","devices":[{"name":"0000000000000001","structureLabel":"31303054534554","xml":"<DVC/>"}],"tasks":[{"field":"North","finished":false,"periods":[{"start":"T1","stop":"T2","values":[{"device":0,"element":1,"ddi":116,"value":5}]}]}]})");
	TaskStore older;
	ASSERT_TRUE(older.load(path));
	ASSERT_EQ(1u, older.tasks.at(0).periods.at(0).values.size());
	EXPECT_TRUE(older.tasks[0].periods[0].values[0].settable);
	EXPECT_TRUE(older.tasks[0].periods[0].allocations.empty());
}

TEST_F(TaskStoreTest, ARunningTaskIsClosedAtTheLastWrite)
{
	TaskStore store;
	store.tasks.push_back({ "South", false, { { "2026-12-10T07:00:00", "2026-12-10T07:30:00", {} } } });
	store.devices.push_back({ 1, "31303054534554", "<DVC/>" });
	store.tasks.push_back({ "North 40", false, { { "2026-12-10T08:00:00", "", {}, { { 0, "2026-12-10T08:00:00", "2026-12-10T08:20:00" }, { 0, "2026-12-10T08:30:00", "" } } } } });
	ASSERT_TRUE(store.save(path, "2026-12-10T09:00:00"));

	TaskStore loaded;
	ASSERT_TRUE(loaded.load(path));
	ASSERT_EQ(2u, loaded.tasks.size());
	ASSERT_EQ(1u, loaded.tasks[1].periods.size());
	EXPECT_EQ("2026-12-10T09:00:00", loaded.tasks[1].periods[0].stop);
	ASSERT_EQ(2u, loaded.tasks[1].periods[0].allocations.size());
	EXPECT_EQ("2026-12-10T08:20:00", loaded.tasks[1].periods[0].allocations[0].stop);
	EXPECT_EQ("2026-12-10T09:00:00", loaded.tasks[1].periods[0].allocations[1].stop);
	EXPECT_EQ(1u, loaded.interrupted);
}

TEST_F(TaskStoreTest, MissingFileIsAnEmptyStore)
{
	TaskStore store;
	EXPECT_TRUE(store.load(path));
	EXPECT_TRUE(store.tasks.empty());
}

TEST_F(TaskStoreTest, AnUnreadableFileIsKept)
{
	const char *const files[] = {
		"{ not json",
		"[]",
		R"({"saved":"t","devices":[],"tasks":[{"field":"f","finished":false,"periods":[{"start":"a","stop":"b","values":[{"device":5,"element":1,"ddi":2,"value":3}]}]}]})",
		R"({"saved":"t","devices":[],"tasks":[{"field":"f","finished":false,"periods":[{"start":"a","stop":"b","allocations":[{"device":3,"start":"a","stop":"b"}],"values":[]}]}]})"
	};
	for (const char *original : files)
	{
		write_file(path, original);
		TaskStore store;
		const std::time_t before = std::time(nullptr);
		EXPECT_TRUE(store.load(path)) << original;
		const std::time_t after = std::time(nullptr);
		EXPECT_TRUE(store.tasks.empty()) << original;
		EXPECT_TRUE(store.devices.empty()) << original;
		EXPECT_FALSE(std::filesystem::exists(path)) << original;
		const std::filesystem::path badPath = std::filesystem::exists(bad_path(before)) ? bad_path(before) : bad_path(after);
		EXPECT_EQ(original, read_file(badPath)) << original;
		std::filesystem::remove(badPath);
	}
}

TEST_F(TaskStoreTest, AFileThatCantBeMovedAsideIsReported)
{
	write_file(path, "{ not json");
	// A directory with the same name blocks the rename, for every second the test could run in
	const std::time_t now = std::time(nullptr);
	for (std::time_t time = now; time < now + 60; ++time)
	{
		std::filesystem::create_directories(bad_path(time));
	}

	TaskStore store;
	EXPECT_FALSE(store.load(path));
	EXPECT_EQ("{ not json", read_file(path));
}

#ifndef _WIN32
TEST_F(TaskStoreTest, AFileThatCantBeReachedIsNotMissing)
{
	TaskStore store;
	EXPECT_FALSE(store.load(directory / std::string(300, 'a')));
}
#endif

TEST_F(TaskStoreTest, NamesThatArentUtf8DontStopSaving)
{
	TaskStore store;
	store.tasks.push_back({ "D\xFCnger", false, {} });
	ASSERT_TRUE(store.save(path, "2026-12-10T09:00:00"));

	TaskStore loaded;
	ASSERT_TRUE(loaded.load(path));
	EXPECT_EQ(1u, loaded.tasks.size());
}

TEST_F(TaskStoreTest, AnOfficeTaskIsKept)
{
	TaskStore store;
	store.tasks.push_back({ "North", false, { { "T1", "T2", {}, {}, "North" }, { "T3", "T4", {}, {}, "South" } } });
	store.tasks[0].office = OfficeLink{ "0001_2026-12-22",
		                                  "TSK7",
		                                  "K\xC3\xA4"
		                                  "ferfeld",
		                                  { { 0xA00C8400073FFFC7, "31303054534554", 1, 116, 123400 }, { 0x0A, "424131303054534554", 2, 117, -5 } } };
	ASSERT_TRUE(store.save(path, "2026-12-10T09:00:00"));

	TaskStore loaded;
	ASSERT_TRUE(loaded.load(path));
	ASSERT_EQ(1u, loaded.tasks.size());
	ASSERT_TRUE(loaded.tasks[0].office.has_value());
	const OfficeLink &office = *loaded.tasks[0].office;
	EXPECT_EQ("0001_2026-12-22", office.folder);
	EXPECT_EQ("TSK7", office.task);
	EXPECT_EQ("K\xC3\xA4"
	          "ferfeld",
	          office.name);
	ASSERT_EQ(2u, office.totals.size());
	EXPECT_EQ(0xA00C8400073FFFC7u, office.totals[0].client);
	EXPECT_EQ("31303054534554", office.totals[0].structureLabel);
	EXPECT_EQ(1, office.totals[0].element);
	EXPECT_EQ(116, office.totals[0].ddi);
	EXPECT_EQ(123400, office.totals[0].value);
	EXPECT_EQ(0x0Au, office.totals[1].client);
	EXPECT_EQ("424131303054534554", office.totals[1].structureLabel);
	EXPECT_EQ(2, office.totals[1].element);
	EXPECT_EQ(117, office.totals[1].ddi);
	EXPECT_EQ(-5, office.totals[1].value);
	ASSERT_EQ(2u, loaded.tasks[0].periods.size());
	EXPECT_EQ("North", loaded.tasks[0].periods[0].field);
	EXPECT_EQ("South", loaded.tasks[0].periods[1].field);
}

TEST_F(TaskStoreTest, VisitNumbersAreSavedOnceThereIsAnOfficeRecord)
{
	TaskStore store;
	store.tasks.push_back({ "North", false, { { "T1", "T2", {}, {}, "North", 3 } } });
	ASSERT_TRUE(store.save(path, "T2"));
	EXPECT_EQ(std::string::npos, read_file(path).find("\"number\""));

	store.tasks.push_back({ "South", false, { { "T3", "T4", {}, {}, "South", 4 } }, OfficeLink{ "0001_a", "TSK1", "Spraying", {} } });
	ASSERT_TRUE(store.save(path, "T4"));
	TaskStore loaded;
	ASSERT_TRUE(loaded.load(path));
	ASSERT_EQ(2u, loaded.tasks.size());
	EXPECT_EQ(3u, loaded.tasks[0].periods.at(0).number);
	EXPECT_EQ(4u, loaded.tasks[1].periods.at(0).number);
}

TEST_F(TaskStoreTest, PlainRecordsHaveNoOfficeKeys)
{
	TaskStore store;
	store.tasks.push_back({ "North", false, { { "T1", "T2", {}, {}, "North" } } });
	ASSERT_TRUE(store.save(path, "2026-12-10T09:00:00"));
	EXPECT_EQ(std::string::npos, read_file(path).find("\"office\""));

	TaskStore loaded;
	ASSERT_TRUE(loaded.load(path));
	ASSERT_EQ(1u, loaded.tasks.size());
	EXPECT_FALSE(loaded.tasks[0].office.has_value());
	ASSERT_EQ(1u, loaded.tasks[0].periods.size());
	EXPECT_EQ("", loaded.tasks[0].periods[0].field);
}
