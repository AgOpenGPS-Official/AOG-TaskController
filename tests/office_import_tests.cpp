/**
 * @brief Unit tests for OfficeImport: when a folder in office/import/ is taken in, and what happens to it.
 */

#include "office_import.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <fstream>
#include <sstream>
#ifndef _WIN32
#include <unistd.h>
#endif

class OfficeImportTest : public testing::Test
{
protected:
	void SetUp() override
	{
		directory = std::filesystem::path(testing::TempDir()) / "office_import_tests" / testing::UnitTest::GetInstance()->current_test_info()->name();
		std::filesystem::remove_all(directory);
		std::filesystem::create_directories(directory);
		office = directory / "office";
		importFolder = office / "import";
		officeImport.load(directory);
	}

	void write_file(const std::filesystem::path &file, const std::string &text) const
	{
		std::filesystem::create_directories(file.parent_path());
		std::ofstream(file, std::ios::binary) << text;
	}

	std::string read_file(const std::filesystem::path &file) const
	{
		std::ifstream in(file, std::ios::binary);
		std::ostringstream text;
		text << in.rdbuf();
		return text.str();
	}

	void put(const std::filesystem::path &file, const std::string &text) const
	{
		write_file(importFolder / file, text);
	}

	std::string task_file(const std::string &id) const
	{
		return "<ISO11783_TaskData><TSK A=\"" + id + "\"/></ISO11783_TaskData>";
	}

	std::vector<std::string> names(const std::filesystem::path &folder) const
	{
		std::vector<std::string> result;
		for (const auto &entry : std::filesystem::directory_iterator(folder))
		{
			const std::u8string name = entry.path().filename().u8string();
			result.emplace_back(name.begin(), name.end());
		}
		std::sort(result.begin(), result.end());
		return result;
	}

	/// @returns the entry whose name starts with this, empty when there is none
	std::filesystem::path starting_with(const std::filesystem::path &folder, const std::string &start) const
	{
		for (const std::string &name : names(folder))
		{
			if (name.starts_with(start))
			{
				return folder / name;
			}
		}
		return {};
	}

	void expect_outcome(OfficeImport::Outcome outcome, const OfficeImport::Result &result) const
	{
		EXPECT_EQ(outcome, result.outcome) << result.reason;
	}

	std::string first_task_id(const OfficeImport &from) const
	{
		const auto &current = from.get_current();
		return (current && !current->tasks.empty()) ? current->tasks[0].id : "";
	}

	std::filesystem::path directory;
	std::filesystem::path office;
	std::filesystem::path importFolder;
	OfficeImport officeImport;
};

TEST_F(OfficeImportTest, TakesInAFolderWhenAsked)
{
	const std::filesystem::path card = std::filesystem::path("TASKDATA") / std::filesystem::path(u8"K\u00e4rtchen.bin");
	const std::string bytes("\0\x01\xFF\r\n", 5);
	EXPECT_FALSE(officeImport.look());
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	put(card, bytes);
	EXPECT_TRUE(officeImport.look());
	EXPECT_TRUE(officeImport.look()) << "looking takes nothing in";
	EXPECT_FALSE(officeImport.get_current().has_value());
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());
	EXPECT_EQ("TSK1", first_task_id(officeImport));

	const std::filesystem::path kept = starting_with(office, "0001_");
	ASSERT_FALSE(kept.empty());
	EXPECT_EQ(task_file("TSK1"), read_file(kept / "original" / "TASKDATA.XML"));
	EXPECT_EQ(bytes, read_file(kept / "original" / std::filesystem::path(u8"K\u00e4rtchen.bin")));
	EXPECT_TRUE(names(importFolder).empty());
	EXPECT_FALSE(officeImport.look());

	OfficeImport again;
	again.load(directory);
	EXPECT_EQ("TSK1", first_task_id(again));
}

TEST_F(OfficeImportTest, OtherFoldersDontCount)
{
	put("TaskData/taskdata.xml", task_file("TSK1"));
	put("TASKDATA.old-1/TASKDATA.XML", "broken");
	EXPECT_TRUE(officeImport.look());
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());
	EXPECT_EQ("TSK1", first_task_id(officeImport));
	EXPECT_EQ((std::vector<std::string>{ "TASKDATA.old-1" }), names(importFolder));
	EXPECT_FALSE(officeImport.look());
}

TEST_F(OfficeImportTest, LeavesOtherThingsAlone)
{
	put("export.zip", "zip");
	put("export/TASKDATA/TASKDATA.XML", task_file("TSK1"));
	put("TASKDATA.XML", task_file("TSK1"));
	put("GRD00001.BIN", "grid");
	std::filesystem::create_directories(importFolder / "TASKDATA");
	EXPECT_FALSE(officeImport.look());
	const OfficeImport::Result result = officeImport.import_folder();
	expect_outcome(OfficeImport::Outcome::Failed, result);
	EXPECT_EQ("No TASKDATA folder in office/import", result.reason);
	EXPECT_EQ((std::vector<std::string>{ "GRD00001.BIN", "TASKDATA", "TASKDATA.XML", "export", "export.zip" }), names(importFolder));
	EXPECT_TRUE(std::filesystem::exists(importFolder / "export/TASKDATA/TASKDATA.XML"));
	EXPECT_TRUE(names(importFolder / "TASKDATA").empty());
	EXPECT_EQ((std::vector<std::string>{ "import" }), names(office));
}

TEST_F(OfficeImportTest, LeavesTheSameFileInPlace)
{
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	put("TASKDATA/GRD00001.BIN", "abc");
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());

	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	put("TASKDATA/GRD00001.BIN", "abc");
	expect_outcome(OfficeImport::Outcome::Same, officeImport.import_folder());
	EXPECT_EQ("abc", read_file(importFolder / "TASKDATA" / "GRD00001.BIN"));
	EXPECT_EQ(2u, names(office).size());

	put("TASKDATA/GRD00001.BIN", "abd");
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());
	EXPECT_FALSE(starting_with(office, "0002_").empty());
}

TEST_F(OfficeImportTest, ABrokenFileStaysUntilItIsWhole)
{
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());

	put("TASKDATA/TASKDATA.XML", "<ISO11783_TaskData>");
	put("TASKDATA/GRD00001.BIN", "grid");
	OfficeImport::Result result = officeImport.import_folder();
	expect_outcome(OfficeImport::Outcome::Refused, result);
	EXPECT_EQ("TASKDATA.XML: broken XML at line 1", result.reason);
	EXPECT_EQ((std::vector<std::string>{ "TASKDATA" }), names(importFolder));
	EXPECT_EQ("<ISO11783_TaskData>", read_file(importFolder / "TASKDATA" / "TASKDATA.XML"));
	EXPECT_EQ("grid", read_file(importFolder / "TASKDATA" / "GRD00001.BIN"));
	EXPECT_EQ("TSK1", first_task_id(officeImport));
	EXPECT_EQ(2u, names(office).size());

	std::filesystem::remove(importFolder / "TASKDATA" / "TASKDATA.XML");
	result = officeImport.import_folder();
	expect_outcome(OfficeImport::Outcome::Refused, result);
	EXPECT_EQ("No TASKDATA.XML in the folder", result.reason);
	EXPECT_EQ("TSK1", first_task_id(officeImport));

	put("TASKDATA/TASKDATA.XML", task_file("TSK2"));
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());
	EXPECT_EQ("TSK2", first_task_id(officeImport));
}

TEST_F(OfficeImportTest, HighestReadableNumberIsCurrent)
{
	write_file(office / "0009_a/original/TASKDATA.XML", task_file("A"));
	write_file(office / "0010_b/original/TASKDATA.XML", task_file("B"));
	write_file(office / "0011_c/original/TASKDATA.XML", "broken");
	std::filesystem::create_directories(office / "0012_d");

	OfficeImport loaded;
	loaded.load(directory);
	EXPECT_EQ("B", first_task_id(loaded));

	put("TASKDATA/TASKDATA.XML", task_file("E"));
	expect_outcome(OfficeImport::Outcome::Imported, loaded.import_folder());
	EXPECT_FALSE(starting_with(office, "0013_").empty());
}

TEST_F(OfficeImportTest, GoesOnAfterTheUserDeletedFolders)
{
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());

	std::filesystem::remove_all(importFolder);
	std::filesystem::remove_all(starting_with(office, "0001_"));
	EXPECT_FALSE(officeImport.look());
	EXPECT_TRUE(std::filesystem::is_directory(importFolder));

	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());
}

#ifndef _WIN32
TEST_F(OfficeImportTest, AFailedMoveCanBeTriedAgain)
{
	if (0 == geteuid())
	{
		GTEST_SKIP() << "root may write anywhere";
	}
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	std::filesystem::permissions(importFolder, std::filesystem::perms::owner_read | std::filesystem::perms::owner_exec);
	const OfficeImport::Result result = officeImport.import_folder();
	std::filesystem::permissions(importFolder, std::filesystem::perms::owner_all);
	expect_outcome(OfficeImport::Outcome::Failed, result);
	EXPECT_EQ("Another program may have the files open", result.reason);
	EXPECT_EQ((std::vector<std::string>{ "import" }), names(office));

	expect_outcome(OfficeImport::Outcome::Imported, officeImport.import_folder());
	EXPECT_FALSE(starting_with(office, "0001_").empty());
}

TEST_F(OfficeImportTest, WaitsForTheNewestFile)
{
	if (0 == geteuid())
	{
		GTEST_SKIP() << "root may read anything";
	}
	const std::filesystem::path newest = office / "0002_b/original/TASKDATA.XML";
	write_file(office / "0001_a/original/TASKDATA.XML", task_file("A"));
	write_file(newest, task_file("B"));
	write_file(office / "0003_c/original/TASKDATA.XML", "broken");
	std::filesystem::permissions(newest, std::filesystem::perms::none);

	OfficeImport loaded;
	loaded.load(directory);
	EXPECT_FALSE(loaded.get_current().has_value());
	EXPECT_EQ("0002_b", loaded.get_current_folder());
	loaded.retry();
	EXPECT_FALSE(loaded.get_current().has_value());
	EXPECT_EQ("0002_b", loaded.get_current_folder());

	std::filesystem::permissions(newest, std::filesystem::perms::owner_all);
	loaded.retry();
	EXPECT_EQ("B", first_task_id(loaded));
	EXPECT_EQ("0002_b", loaded.get_current_folder());

	std::filesystem::permissions(newest, std::filesystem::perms::none);
	OfficeImport other;
	other.load(directory);
	put("TASKDATA/TASKDATA.XML", task_file("E"));
	expect_outcome(OfficeImport::Outcome::Imported, other.import_folder());
	EXPECT_EQ("E", first_task_id(other));
	EXPECT_TRUE(other.get_current_folder().starts_with("0004_")) << other.get_current_folder();
	std::filesystem::permissions(newest, std::filesystem::perms::owner_all);
}

TEST_F(OfficeImportTest, WaitsForTheNewestFolder)
{
	if (0 == geteuid())
	{
		GTEST_SKIP() << "root may read anything";
	}
	const std::filesystem::path newest = office / "0002_b";
	write_file(office / "0001_a/original/TASKDATA.XML", task_file("A"));
	write_file(newest / "original/TASKDATA.XML", task_file("B"));
	std::filesystem::permissions(newest, std::filesystem::perms::none);

	OfficeImport loaded;
	loaded.load(directory);
	EXPECT_FALSE(loaded.get_current().has_value());

	std::filesystem::permissions(newest, std::filesystem::perms::owner_all);
	loaded.retry();
	EXPECT_EQ("B", first_task_id(loaded));
}

TEST_F(OfficeImportTest, WaitsForTheOfficeFolder)
{
	if (0 == geteuid())
	{
		GTEST_SKIP() << "root may read anything";
	}
	write_file(office / "0001_a/original/TASKDATA.XML", task_file("A"));
	std::filesystem::permissions(office, std::filesystem::perms::none);

	OfficeImport loaded;
	loaded.load(directory);
	loaded.retry();
	EXPECT_FALSE(loaded.get_current().has_value());

	std::filesystem::permissions(office, std::filesystem::perms::owner_all);
	loaded.retry();
	EXPECT_EQ("A", first_task_id(loaded));
	EXPECT_EQ("0001_a", loaded.get_current_folder());
}
#endif
