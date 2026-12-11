/**
 * @brief Checks the section control method the TC picks for every DDOP in tests/testdata/implements.
 *
 * The expected method is the section_control column of manifest.csv. A method only counts when it
 * also leaves something to send, and the MIDI 3 pools are checked down to the target elements.
 */

#include "section_control_method.hpp"

#include "isobus/isobus/isobus_task_controller_server.hpp"

#include <gtest/gtest.h>

#include <cctype>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace
{
	struct ManifestEntry
	{
		std::string file;
		std::string expectedMethod;
	};

	// One CSV record per line; fields may be quoted and contain commas.
	std::vector<std::string> split_csv_line(const std::string &line)
	{
		std::vector<std::string> fields(1);
		bool quoted = false;
		for (std::size_t i = 0; i < line.size(); i++)
		{
			char c = line[i];
			if (quoted && c == '"' && i + 1 < line.size() && line[i + 1] == '"')
			{
				fields.back() += '"';
				i++;
			}
			else if (c == '"')
			{
				quoted = !quoted;
			}
			else if (c == ',' && !quoted)
			{
				fields.emplace_back();
			}
			else if (c != '\r')
			{
				fields.back() += c;
			}
		}
		return fields;
	}

	std::vector<ManifestEntry> read_manifest()
	{
		std::vector<ManifestEntry> entries;
		std::ifstream manifest(std::string(IMPLEMENTS_DIR) + "/manifest.csv");
		std::string line;
		if (!std::getline(manifest, line))
		{
			return entries;
		}
		const auto header = split_csv_line(line);
		std::size_t fileColumn = header.size();
		std::size_t methodColumn = header.size();
		for (std::size_t i = 0; i < header.size(); i++)
		{
			if (header[i] == "file")
				fileColumn = i;
			if (header[i] == "section_control")
				methodColumn = i;
		}
		if ((fileColumn == header.size()) || (methodColumn == header.size()))
		{
			return entries;
		}
		while (std::getline(manifest, line))
		{
			const auto fields = split_csv_line(line);
			if (fields.size() >= header.size())
			{
				entries.push_back({ fields[fileColumn], fields[methodColumn] });
			}
		}
		return entries;
	}

	bool load_pool(const std::string &path, isobus::DeviceDescriptorObjectPool &pool)
	{
		std::ifstream file(path, std::ios::binary);
		std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
		// Same compatibility level as MyTCServer::activate_object_pool()
		pool.set_task_controller_compatibility_level(static_cast<std::uint8_t>(isobus::TaskControllerServer::TaskControllerVersion::SecondEditionDraft));
		return !bytes.empty() && pool.deserialize_binary_object_pool(bytes.data(), static_cast<std::uint32_t>(bytes.size()));
	}

	std::string describe(const SectionControlPlan &plan)
	{
		std::ostringstream text;
		for (const auto &target : plan.condensedTargets)
		{
			text << " " << target.first << "->" << target.second;
		}
		if (plan.uses_per_element_control())
		{
			text << " " << plan.perElementSetpointDDI << "->";
			for (std::size_t i = 0; i < plan.perElementTargets.size(); i++)
			{
				text << (i ? "," : "") << plan.perElementTargets[i];
			}
		}
		if (plan.hasSetpointWorkState)
		{
			text << " 289(global)->" << plan.setpointWorkStateElement;
		}
		return text.str();
	}

	// True when the plan leaves the TC something to write for the method it picked
	bool has_targets(const SectionControlPlan &plan)
	{
		switch (plan.method)
		{
			case SectionControlMethod::CondensedSetpoint:
			case SectionControlMethod::SettableCondensedActual:
				return !plan.condensedTargets.empty();
			case SectionControlMethod::PerElementSetpointWorkState:
			case SectionControlMethod::PerElementActualWorkState:
				for (auto element : plan.perElementTargets)
				{
					if (element != isobus::NULL_OBJECT_ID)
						return true;
				}
				return false;
			default:
				return true;
		}
	}

	void expect_midi3_targets(const std::string &file, const SectionControlPlan &plan)
	{
		const std::string base = "sprayer/ME_SPRITZE_SPR_MIDI_3_11sec";
		const std::vector<std::uint16_t> sections = { 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20 };
		const std::map<std::uint16_t, std::uint16_t> ddi290OnBoom = { { 290, 2 } };
		const std::map<std::uint16_t, std::uint16_t> ddi161OnBoom = { { 161, 2 } };

		if (file == base + ".ddop")
		{
			EXPECT_EQ(ddi290OnBoom, plan.condensedTargets) << "DDI 290 on element 2";
		}
		else if (file == base + "_oldSC_CWS_synthetic.ddop")
		{
			EXPECT_EQ(ddi161OnBoom, plan.condensedTargets) << "settable DDI 161 on element 2";
		}
		else if (file == base + "_newSC_perElement_synthetic.ddop")
		{
			EXPECT_EQ(289, plan.perElementSetpointDDI);
			EXPECT_EQ(sections, plan.perElementTargets) << "DDI 289 on elements 10..20";
		}
		else if (file == base + "_oldSC_perElement_synthetic.ddop")
		{
			EXPECT_EQ(141, plan.perElementSetpointDDI);
			EXPECT_EQ(sections, plan.perElementTargets) << "DDI 141 on elements 10..20";
		}
		else
		{
			return;
		}
		// DDI 289 is unlinked (condensed modes) or only on the sections (per-element modes): never a global target
		EXPECT_FALSE(plan.hasSetpointWorkState) << "no global DDI 289";
	}
} // namespace

TEST(SectionControlMethod, ManifestListsPools)
{
	EXPECT_FALSE(read_manifest().empty()) << IMPLEMENTS_DIR << "/manifest.csv has file and section_control columns and at least one pool";
}

class SampleImplement : public testing::TestWithParam<ManifestEntry>
{
};

TEST_P(SampleImplement, PicksTheExpectedMethod)
{
	const auto &entry = GetParam();
	isobus::DeviceDescriptorObjectPool pool;
	ASSERT_TRUE(load_pool(std::string(IMPLEMENTS_DIR) + "/" + entry.file, pool)) << entry.file;

	const auto sections = get_section_element_numbers(isobus::DeviceDescriptorObjectPoolHelper::get_implement_geometry(pool));
	const auto plan = resolve_section_control(pool, sections);

	EXPECT_EQ(entry.expectedMethod, to_string(plan.method)) << "targets:" << describe(plan);
	EXPECT_TRUE(has_targets(plan)) << to_string(plan.method) << " picked but nothing to send";
	expect_midi3_targets(entry.file, plan);
}

INSTANTIATE_TEST_SUITE_P(Manifest, SampleImplement, testing::ValuesIn(read_manifest()), [](const testing::TestParamInfo<ManifestEntry> &info) {
	std::string name = info.param.file;
	for (auto &c : name)
	{
		if (!std::isalnum(static_cast<unsigned char>(c)))
		{
			c = '_';
		}
	}
	return name;
});
