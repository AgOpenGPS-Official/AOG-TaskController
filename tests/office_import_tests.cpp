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

	std::optional<OfficeImport::Result> look_twice()
	{
		EXPECT_FALSE(officeImport.look().has_value()) << "taken in at the first look";
		return officeImport.look();
	}

	void expect_outcome(OfficeImport::Outcome outcome, const std::optional<OfficeImport::Result> &result) const
	{
		ASSERT_TRUE(result.has_value());
		EXPECT_EQ(outcome, result->outcome) << result->reason;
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

TEST_F(OfficeImportTest, TakesInAFolderOnceItStopsChanging)
{
	const std::filesystem::path card = std::filesystem::path("TASKDATA") / std::filesystem::path(u8"K\u00e4rtchen.bin");
	const std::string bytes("\0\x01\xFF\r\n", 5);
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	EXPECT_FALSE(officeImport.look().has_value());
	put(card, bytes);
	EXPECT_FALSE(officeImport.look().has_value()) << "a file was added since the last look";
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.look());
	EXPECT_EQ("TSK1", first_task_id(officeImport));

	const std::filesystem::path kept = starting_with(office, "0001_");
	ASSERT_FALSE(kept.empty());
	EXPECT_EQ(task_file("TSK1"), read_file(kept / "original" / "TASKDATA.XML"));
	EXPECT_EQ(bytes, read_file(kept / "original" / std::filesystem::path(u8"K\u00e4rtchen.bin")));
	EXPECT_TRUE(names(importFolder).empty());

	OfficeImport again;
	again.load(directory);
	EXPECT_EQ("TSK1", first_task_id(again));
}

TEST_F(OfficeImportTest, OtherFoldersDontHoldItUp)
{
	put("TaskData/taskdata.xml", task_file("TSK1"));
	put("TASKDATA.refused-1/TASKDATA.XML", "broken");
	EXPECT_FALSE(officeImport.look().has_value());
	put("TASKDATA.refused-1/TASKDATA.XML", "changed since the last look");
	expect_outcome(OfficeImport::Outcome::Imported, officeImport.look());
	EXPECT_EQ("TSK1", first_task_id(officeImport));
	EXPECT_EQ((std::vector<std::string>{ "TASKDATA.refused-1" }), names(importFolder));
}

TEST_F(OfficeImportTest, LeavesOtherThingsAlone)
{
	put("export.zip", "zip");
	put("export/TASKDATA/TASKDATA.XML", task_file("TSK1"));
	put("TASKDATA.XML", task_file("TSK1"));
	put("GRD00001.BIN", "grid");
	std::filesystem::create_directories(importFolder / "TASKDATA");
	for (int i = 0; i < 3; i++)
	{
		EXPECT_FALSE(officeImport.look().has_value()) << i;
	}
	EXPECT_EQ((std::vector<std::string>{ "GRD00001.BIN", "TASKDATA", "TASKDATA.XML", "export", "export.zip" }), names(importFolder));
	EXPECT_TRUE(std::filesystem::exists(importFolder / "export/TASKDATA/TASKDATA.XML"));
	EXPECT_TRUE(names(importFolder / "TASKDATA").empty());
	EXPECT_EQ((std::vector<std::string>{ "import" }), names(office));
}

TEST_F(OfficeImportTest, SetsTheSameFileAside)
{
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	put("TASKDATA/GRD00001.BIN", "abc");
	expect_outcome(OfficeImport::Outcome::Imported, look_twice());

	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	put("TASKDATA/GRD00001.BIN", "abc");
	expect_outcome(OfficeImport::Outcome::Same, look_twice());
	EXPECT_EQ("abc", read_file(starting_with(importFolder, "TASKDATA.same-") / "GRD00001.BIN"));
	EXPECT_EQ(2u, names(office).size());

	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	put("TASKDATA/GRD00001.BIN", "abd");
	expect_outcome(OfficeImport::Outcome::Imported, look_twice());
	EXPECT_FALSE(starting_with(office, "0002_").empty());
}

TEST_F(OfficeImportTest, SetsABrokenFileAside)
{
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	expect_outcome(OfficeImport::Outcome::Imported, look_twice());

	put("TASKDATA/TASKDATA.XML", "<ISO11783_TaskData>");
	put("TASKDATA/GRD00001.BIN", "grid");
	auto result = look_twice();
	expect_outcome(OfficeImport::Outcome::Refused, result);
	EXPECT_EQ("TASKDATA.XML: broken XML at line 1", result->reason);
	const std::filesystem::path refused = starting_with(importFolder, "TASKDATA.refused-");
	EXPECT_EQ("<ISO11783_TaskData>", read_file(refused / "TASKDATA.XML"));
	EXPECT_EQ("grid", read_file(refused / "GRD00001.BIN"));
	EXPECT_EQ("TSK1", first_task_id(officeImport));
	EXPECT_EQ(2u, names(office).size());

	// The name has the time in it, so two refusals within a second would collide
	std::filesystem::remove_all(refused);
	put("TASKDATA/GRD00001.BIN", "grid");
	result = look_twice();
	expect_outcome(OfficeImport::Outcome::Refused, result);
	EXPECT_EQ("No TASKDATA.XML in the folder", result->reason);
	EXPECT_EQ("TSK1", first_task_id(officeImport));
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
	EXPECT_FALSE(loaded.look().has_value());
	expect_outcome(OfficeImport::Outcome::Imported, loaded.look());
	EXPECT_FALSE(starting_with(office, "0013_").empty());
}

TEST_F(OfficeImportTest, GoesOnAfterTheUserDeletedFolders)
{
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	expect_outcome(OfficeImport::Outcome::Imported, look_twice());

	std::filesystem::remove_all(importFolder);
	std::filesystem::remove_all(starting_with(office, "0001_"));
	EXPECT_FALSE(officeImport.look().has_value());
	EXPECT_TRUE(std::filesystem::is_directory(importFolder));

	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	expect_outcome(OfficeImport::Outcome::Imported, look_twice());
}

#ifndef _WIN32
TEST_F(OfficeImportTest, TriesAgainAfterAFailedRename)
{
	if (0 == geteuid())
	{
		GTEST_SKIP() << "root may write anywhere";
	}
	put("TASKDATA/TASKDATA.XML", task_file("TSK1"));
	EXPECT_FALSE(officeImport.look().has_value());
	std::filesystem::permissions(importFolder, std::filesystem::perms::owner_read | std::filesystem::perms::owner_exec);
	EXPECT_FALSE(officeImport.look().has_value());
	std::filesystem::permissions(importFolder, std::filesystem::perms::owner_all);
	EXPECT_EQ((std::vector<std::string>{ "import" }), names(office));

	expect_outcome(OfficeImport::Outcome::Imported, officeImport.look());
	EXPECT_FALSE(starting_with(office, "0001_").empty());
}
#endif
