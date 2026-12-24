/**
 * @brief Unit tests for reading an office file: what is read from TASKDATA.XML, and what is refused.
 */

#include "office_file.hpp"

#include <gtest/gtest.h>
#include <fstream>
#include <utility>

constexpr std::size_t MEGABYTE = 1024 * 1024;

class OfficeFileTest : public testing::Test
{
protected:
	void SetUp() override
	{
		folder = std::filesystem::path(testing::TempDir()) / "office_file_tests" / testing::UnitTest::GetInstance()->current_test_info()->name();
		std::filesystem::remove_all(folder);
		std::filesystem::create_directories(folder);
	}

	void write(const std::string &name, const std::string &text) const
	{
		std::ofstream(folder / name, std::ios::binary) << text;
	}

	std::string task_data(const std::string &content) const
	{
		return "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<ISO11783_TaskData VersionMajor=\"3\">" + content + "</ISO11783_TaskData>\n";
	}

	std::string referenced(const std::string &content) const
	{
		return "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<XFC>" + content + "</XFC>\n";
	}

	/// @returns why the file was refused, empty when it was taken
	std::string reason(const std::string &text) const
	{
		write("TASKDATA.XML", text);
		return folder_reason();
	}

	std::string folder_reason() const
	{
		try
		{
			isoxml::read_office_file(folder);
		}
		catch (const isoxml::OfficeFileRefused &refused)
		{
			return refused.what();
		}
		return "";
	}

	std::string repeated(const std::string &text, std::size_t times) const
	{
		std::string result;
		for (std::size_t i = 0; i < times; i++)
		{
			result += text;
		}
		return result;
	}

	std::string nested(std::size_t levels) const
	{
		return repeated("<a>", levels) + repeated("</a>", levels);
	}

	/// A device whose one element is DET1
	std::string device() const
	{
		return "<DVC A=\"DVC-1\" D=\"A00C8400073FFFC7\" F=\"f1303054534554\"><DET A=\"DET1\" E=\"1\"/></DVC>";
	}

	std::filesystem::path folder;
};

TEST_F(OfficeFileTest, ReadsTheTasksInFileOrder)
{
	write("TASKDATA.xml",
	      "\xEF\xBB\xBF<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
	      "<ISO11783_TaskData VersionMajor=\"4\" DataTransferOrigin=\"1\">\n"
	      "<XYZ A=\"1\"><XYZ/></XYZ>\n"
	      "<TSK A=\"TSK1\" B=\"Spray\" E=\"PFD1\" G=\"1\"/>\n"
	      "<PFD A=\"PFD1\" C=\"K\xC3\xA4"
	      "ferfeld\"/>\n"
	      "<TSK A=\"TSK2\" G=\"3\"/>\n"
	      "<TSK A=\"TSK3\" E=\"PFD9\" G=\"x\"/>\n"
	      "</ISO11783_TaskData>\n");

	const isoxml::OfficeFile file = isoxml::read_office_file(folder);
	ASSERT_EQ(3u, file.tasks.size());
	EXPECT_EQ("TSK1", file.tasks[0].id);
	EXPECT_EQ("Spray", file.tasks[0].name);
	EXPECT_EQ("K\xC3\xA4"
	          "ferfeld",
	          file.tasks[0].field);
	EXPECT_EQ(1, file.tasks[0].status);
	EXPECT_EQ("TSK2", file.tasks[1].id);
	EXPECT_EQ("", file.tasks[1].name);
	EXPECT_EQ("", file.tasks[1].field);
	EXPECT_EQ(3, file.tasks[1].status);
	EXPECT_EQ("TSK3", file.tasks[2].id);
	EXPECT_EQ("", file.tasks[2].field);
	EXPECT_EQ(0, file.tasks[2].status);
}

TEST_F(OfficeFileTest, ReadsReferencedFilesInPlace)
{
	write("TSK00001.xml", referenced("<TSK A=\"TSK2\" E=\"PFD1\"/>"));
	write("PFD00001.XML", referenced("<PFD A=\"PFD1\" C=\"North\"/>"));
	write("TASKDATA.XML", task_data("<TSK A=\"TSK1\" E=\"PFD1\"/><XFR A=\"TSK00001\"/><TSK A=\"TSK3\"/><XFR A=\"PFD00001\"/>"));

	const isoxml::OfficeFile file = isoxml::read_office_file(folder);
	ASSERT_EQ(3u, file.tasks.size());
	EXPECT_EQ("TSK1", file.tasks[0].id);
	EXPECT_EQ("North", file.tasks[0].field);
	EXPECT_EQ("TSK2", file.tasks[1].id);
	EXPECT_EQ("North", file.tasks[1].field);
	EXPECT_EQ("TSK3", file.tasks[2].id);
}

TEST_F(OfficeFileTest, RefusesBadReferences)
{
	EXPECT_EQ("Bad file name in an XFR element", reason(task_data("<XFR A=\"../00001\"/>")));
	EXPECT_EQ("Bad file name in an XFR element", reason(task_data("<XFR A=\"TSK0001\"/>")));
	EXPECT_EQ("TSK00009.XML is missing", reason(task_data("<XFR A=\"TSK00009\"/>")));

	write("TSK00001.XML", referenced("<XFR A=\"TSK00002\"/>"));
	EXPECT_EQ("TSK00001.XML refers to other files", reason(task_data("<XFR A=\"TSK00001\"/>")));

	write("TSK00002.XML", task_data(""));
	EXPECT_EQ("TSK00002.XML is not a task file", reason(task_data("<XFR A=\"TSK00002\"/>")));
}

TEST_F(OfficeFileTest, RefusesWhatIsNotWellFormedUtf8)
{
	EXPECT_EQ("No TASKDATA.XML in the folder", folder_reason());

	const std::string notUtf8 = "TASKDATA.XML is not UTF-8";
	const std::string notTaskFile = "TASKDATA.XML is not a task file";
	const std::string brokenAt1 = "TASKDATA.XML: broken XML at line 1";
	const std::string brokenAt2 = "TASKDATA.XML: broken XML at line 2";
	const std::pair<std::string, std::string> cases[] = {
		{ "", notTaskFile },
		{ task_data("<TSK A=\"1\"></PFD>"), brokenAt2 },
		{ "<ISO11783_TaskData>\n<TSK A=\"1\"", brokenAt2 },
		{ "<ISO11783_TaskData>", brokenAt1 },
		{ "<ISO11783_TaskData><!-- </ISO11783_TaskData>", brokenAt1 },
		{ "<ISO11783_TaskData>\n<TSK A=1/></ISO11783_TaskData>", brokenAt2 },
		{ task_data("") + std::string(16, '\0'), notUtf8 },
		{ task_data("") + "<ISO11783_TaskData/>", notTaskFile },
		{ referenced(""), notTaskFile },
		{ "<!DOCTYPE ISO11783_TaskData [<!ENTITY a \"b\">]><ISO11783_TaskData/>", "TASKDATA.XML has a DOCTYPE" },
		{ task_data("<TSK A=\"1\" B=\"\xFC\"/>"), notUtf8 },
		{ task_data("<TSK A=\"1\" B=\"\xC0\xAF\"/>"), notUtf8 },
		{ task_data("<TSK A=\"1\" B=\"\xED\xA0\x80\"/>"), notUtf8 },
		{ "<?xml version=\"1.0\" encoding=\"ISO-8859-1\"?><ISO11783_TaskData/>", notUtf8 },
		{ std::string("\xFF\xFE<\0a\0/\0>\0", 10), notUtf8 },
	};
	for (const auto &[text, expected] : cases)
	{
		EXPECT_EQ(expected, reason(text)) << text;
	}
}

TEST_F(OfficeFileTest, MarkupInTextIsNotMarkup)
{
	EXPECT_EQ("", reason(task_data("<!-- <a> <!DOCTYPE x> -->")));
	EXPECT_EQ("", reason(task_data("<![CDATA[<b>]]>")));
	EXPECT_EQ("", reason(task_data("<TSK A=\"1\" B=\"1 > 0\"/>")));
	EXPECT_EQ("", reason("<?xml version='1.0' encoding='utf-8'?><ISO11783_TaskData/>"));
}

TEST_F(OfficeFileTest, NestingIsLimited)
{
	const std::string tooDeep = "TASKDATA.XML nests deeper than 32 levels";
	EXPECT_EQ("", reason(task_data(nested(31))));
	EXPECT_EQ(tooDeep, reason(task_data(nested(32))));
	EXPECT_EQ(tooDeep, reason(task_data(nested(100000))));
	// A quote in an element's name is part of the name to the parser, so it must not hide what follows
	EXPECT_EQ(tooDeep, reason(task_data("<a'>" + repeated("<b>", 100000) + "<c'>")));
}

TEST_F(OfficeFileTest, TaskIdsMustBeUnique)
{
	EXPECT_EQ("A task has no ID", reason(task_data("<TSK/>")));
	EXPECT_EQ("A task has no ID", reason(task_data("<TSK A=\"\"/>")));
	EXPECT_EQ("Two tasks have the same ID", reason(task_data("<TSK A=\"1\"/><TSK A=\"1\"/>")));
	write("TSK00001.XML", referenced("<TSK A=\"1\"/>"));
	EXPECT_EQ("Two tasks have the same ID", reason(task_data("<TSK A=\"1\"/><XFR A=\"TSK00001\"/>")));
}

TEST_F(OfficeFileTest, SizeIsLimited)
{
	write("TSK00001.XML", referenced("<!--" + std::string(6 * MEGABYTE, 'x') + "-->"));
	EXPECT_EQ("", reason(task_data("<XFR A=\"TSK00001\"/>")));

	write("TSK00002.XML", "");
	std::filesystem::resize_file(folder / "TSK00002.XML", 6 * MEGABYTE);
	EXPECT_EQ("The XML files are over 10 MB together", reason(task_data("<XFR A=\"TSK00001\"/><XFR A=\"TSK00002\"/>")));
}

TEST_F(OfficeFileTest, ReadsTheSizeTheStandardAsksFor)
{
	std::string content;
	for (const std::string type : { "TSK", "PFD", "CTR", "FRM", "WKR", "DVC", "PDT", "VPN", "CTP", "CPC" })
	{
		for (int i = 1; i <= 2000; i++)
		{
			content += "<" + type + " A=\"" + type + std::to_string(i) + "\" B=\"Name\"/>\n";
		}
	}
	write("TASKDATA.XML", task_data(content));
	EXPECT_EQ(2000u, isoxml::read_office_file(folder).tasks.size());
}

TEST_F(OfficeFileTest, ReadsTheTotalsOfTheLastRecordedTime)
{
	write("TASKDATA.XML", task_data("<TSK A=\"TSK1\">"
	                                "<TIM D=\"4\"><DLV A=\"0074\" B=\"100\" C=\"DET1\"/></TIM>"
	                                "<TIM D=\"4\"><DLV A=\"0074\" B=\"250\" C=\"DET1\"/><DLV A=\"0050\" B=\"30\" C=\"DET1\"/></TIM>"
	                                "<TIM D=\"8\"/>"
	                                "<TIM D=\"1\"><DLV A=\"0074\" B=\"999\" C=\"DET1\"/></TIM>"
	                                "</TSK>" +
	                                device()));

	const isoxml::OfficeFile file = isoxml::read_office_file(folder);
	ASSERT_EQ(1u, file.tasks.size());
	const std::vector<OfficeTotal> &totals = file.tasks[0].totals;
	ASSERT_EQ(2u, totals.size());
	EXPECT_EQ(0xA00C8400073FFFC7u, totals[0].client);
	EXPECT_EQ("F1303054534554", totals[0].structureLabel);
	EXPECT_EQ(1, totals[0].element);
	EXPECT_EQ(116, totals[0].ddi);
	EXPECT_EQ(250, totals[0].value);
	EXPECT_EQ(80, totals[1].ddi);
	EXPECT_EQ(30, totals[1].value);
}

TEST_F(OfficeFileTest, TheLatestRecordedTimeCounts)
{
	write("TASKDATA.XML", task_data("<TSK A=\"TSK1\">"
	                                "<TIM A=\"2026-05-02T08:00:00\" D=\"4\"><DLV A=\"0074\" B=\"250\" C=\"DET1\"/></TIM>"
	                                "<TIM A=\"2026-05-01T08:00:00\" D=\"4\"><DLV A=\"0074\" B=\"100\" C=\"DET1\"/></TIM>"
	                                "</TSK>" +
	                                device()));

	const isoxml::OfficeFile file = isoxml::read_office_file(folder);
	ASSERT_EQ(1u, file.tasks.size());
	ASSERT_EQ(1u, file.tasks[0].totals.size());
	EXPECT_EQ(250, file.tasks[0].totals[0].value);
}

TEST_F(OfficeFileTest, SkipsTotalsItCantUse)
{
	write("TASKDATA.XML", task_data("<TSK A=\"TSK1\"><TIM D=\"4\">"
	                                "<DLV A=\"0074\" B=\"1\" C=\"DET9\"/>"
	                                "<DLV A=\"xyz\" B=\"2\" C=\"DET1\"/>"
	                                "<DLV A=\"0074\" B=\"99999999999\" C=\"DET1\"/>"
	                                "<DLV A=\"DFFE\" B=\"4\" C=\"DET1\"/>"
	                                "<DLV A=\"0074\" B=\"5\" C=\"DET1\"/>"
	                                "</TIM></TSK>" +
	                                device()));

	const isoxml::OfficeFile file = isoxml::read_office_file(folder);
	ASSERT_EQ(1u, file.tasks.size());
	ASSERT_EQ(1u, file.tasks[0].totals.size());
	EXPECT_EQ(5, file.tasks[0].totals[0].value);
}

TEST_F(OfficeFileTest, ReadsTheTotalsOfReferencedFiles)
{
	write("DVC00001.XML", referenced(device()));
	write("TSK00001.XML", referenced("<TSK A=\"TSK1\"><TIM D=\"4\"><DLV A=\"0074\" B=\"100\" C=\"DET1\"/></TIM></TSK>"));
	write("TASKDATA.XML", task_data("<XFR A=\"TSK00001\"/><XFR A=\"DVC00001\"/>"));

	const isoxml::OfficeFile file = isoxml::read_office_file(folder);
	ASSERT_EQ(1u, file.tasks.size());
	ASSERT_EQ(1u, file.tasks[0].totals.size());
	EXPECT_EQ(100, file.tasks[0].totals[0].value);
}
