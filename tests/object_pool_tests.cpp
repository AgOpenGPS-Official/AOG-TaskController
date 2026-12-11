/**
 * @brief Checks the VT object pool for what the stack's parser lets through: dangling references, attributes it
 * repairs silently, values outside their range and strings shorter than the lengths the app writes. The real pool
 * must be clean and a deliberately broken one must be caught.
 */

#include "isobus/isobus/can_constants.hpp"
#include "isobus/isobus/can_stack_logger.hpp"
#include "isobus/isobus/isobus_virtual_terminal_objects.hpp"
#include "isobus/isobus/isobus_virtual_terminal_working_set_base.hpp"
#include "isobus/utility/iop_file_interface.hpp"

#include <gtest/gtest.h>

#include <fstream>
#include <map>
#include <memory>
#include <regex>
#include <string>
#include <vector>

constexpr char AogPoolPath[] = AOG_TC_IOP_PATH;
constexpr char MalformedPoolPath[] = MALFORMED_IOP_PATH;

class ObjectPool : public isobus::VirtualTerminalWorkingSetBase
{
public:
	bool load(const std::string &path)
	{
		auto data = isobus::IOPFileInterface::read_iop_file(path);
		return !data.empty() && parse_iop_into_objects(data.data(), static_cast<std::uint32_t>(data.size()));
	}
};

class ObjectPoolTest : public testing::Test
  , public isobus::CANStackLogger
{
protected:
	using ObjectTree = std::map<std::uint16_t, std::shared_ptr<isobus::VTObject>>;

	std::vector<std::string> violations;

	void TearDown() override
	{
		isobus::CANStackLogger::set_can_stack_logger_sink(nullptr);
	}

	// The parser repairs malformed attributes as it reads them (an out-of-range OutputNumber format byte just
	// becomes exponential), so the finished object looks clean and its log holds the only evidence. Every warning
	// counts, including two routine Auxiliary Type 1 notices.
	void sink_CAN_stack_log(LoggingLevel level, const std::string &logText) override
	{
		if (level >= LoggingLevel::Warning)
		{
			violations.push_back("parser: " + logText);
		}
	}

	void validate(const std::string &iopPath)
	{
		isobus::CANStackLogger::set_can_stack_logger_sink(this);

		ObjectPool pool;
		if (!pool.load(iopPath))
		{
			ADD_FAILURE() << "could not read or parse " << iopPath;
			return;
		}

		const auto &tree = pool.get_object_tree();
		for (const auto &entry : tree)
		{
			if (nullptr != entry.second)
			{
				check_object(entry.first, entry.second, tree);
			}
		}
		check_string_lengths(iopPath + ".h", tree);
	}

	bool reported(const std::string &text) const
	{
		for (const auto &violation : violations)
		{
			if (violation.find(text) != std::string::npos)
			{
				return true;
			}
		}
		return false;
	}

	std::string describe_violations() const
	{
		std::string all;
		for (const auto &violation : violations)
		{
			all += "\n  " + violation;
		}
		return all;
	}

	void flag(std::uint16_t objectID, const std::string &reason)
	{
		violations.push_back("object " + std::to_string(objectID) + ": " + reason);
	}

	// get_is_valid() skips child IDs that resolve to nothing instead of rejecting them, and never examines a
	// WorkingSet's active mask, so those dangling references reach the VT unreported.
	void check_reference(std::uint16_t objectID, const char *label, std::uint16_t referencedID, const ObjectTree &tree)
	{
		if ((isobus::NULL_OBJECT_ID != referencedID) && (0 == tree.count(referencedID)))
		{
			flag(objectID,
			     std::string(label) + " references object " + std::to_string(referencedID) +
			       " which is not in the pool");
		}
	}

	template<typename T>
	void check_min_max(std::uint16_t objectID, const char *label, const std::shared_ptr<isobus::VTObject> &object)
	{
		auto typed = std::static_pointer_cast<T>(object);
		if ((typed->get_value() < typed->get_min_value()) || (typed->get_value() > typed->get_max_value()))
		{
			flag(objectID,
			     std::string(label) + " value " + std::to_string(typed->get_value()) + " outside [" +
			       std::to_string(typed->get_min_value()) + ", " + std::to_string(typed->get_max_value()) + "]");
		}
	}

	void check_object(std::uint16_t objectID, const std::shared_ptr<isobus::VTObject> &object, const ObjectTree &tree)
	{
		if (!object->get_is_valid(tree))
		{
			flag(objectID, "failed object pool structural validation");
		}

		for (std::uint16_t i = 0; i < object->get_number_children(); i++)
		{
			check_reference(objectID, "child", object->get_child_id(i), tree);
		}

		if (auto workingSet = std::dynamic_pointer_cast<isobus::WorkingSet>(object))
		{
			check_reference(objectID, "active mask", workingSet->get_active_mask(), tree);
		}

		switch (object->get_object_type())
		{
			case isobus::VirtualTerminalObjectType::InputBoolean:
			{
				auto typed = std::static_pointer_cast<isobus::InputBoolean>(object);
				if (typed->get_value() > 1)
				{
					flag(objectID, "InputBoolean value " + std::to_string(typed->get_value()) + " is not 0 or 1");
				}
			}
			break;

			case isobus::VirtualTerminalObjectType::InputList:
			case isobus::VirtualTerminalObjectType::OutputList:
			{
				auto typed = std::static_pointer_cast<isobus::ListVTObject>(object);
				const auto itemCount = typed->get_number_children();
				if ((0 != itemCount) && (0xFF != typed->get_value()) && (typed->get_value() >= itemCount))
				{
					flag(objectID,
					     "list value " + std::to_string(typed->get_value()) + " selects item beyond the " +
					       std::to_string(itemCount) + " present");
				}
			}
			break;

			case isobus::VirtualTerminalObjectType::InputNumber:
			{
				auto typed = std::static_pointer_cast<isobus::InputNumber>(object);
				if ((typed->get_value() < typed->get_minimum_value()) || (typed->get_value() > typed->get_maximum_value()))
				{
					flag(objectID,
					     "InputNumber value " + std::to_string(typed->get_value()) + " outside [" +
					       std::to_string(typed->get_minimum_value()) + ", " +
					       std::to_string(typed->get_maximum_value()) + "]");
				}
			}
			break;

			case isobus::VirtualTerminalObjectType::OutputMeter:
				check_min_max<isobus::OutputMeter>(objectID, "OutputMeter", object);
				break;

			case isobus::VirtualTerminalObjectType::OutputLinearBarGraph:
				check_min_max<isobus::OutputLinearBarGraph>(objectID, "OutputLinearBarGraph", object);
				break;

			case isobus::VirtualTerminalObjectType::OutputArchedBarGraph:
				check_min_max<isobus::OutputArchedBarGraph>(objectID, "OutputArchedBarGraph", object);
				break;

			default:
				break;
		}
	}

	std::map<std::string, std::uint32_t> read_defines(const std::string &path)
	{
		std::map<std::string, std::uint32_t> defines;
		std::ifstream file(path);
		if (!file.is_open())
		{
			violations.push_back("header: could not read " + path);
			return defines;
		}

		const std::regex definePattern(R"(#define (\w+) (\d+))");
		std::string line;
		std::smatch match;
		while (std::getline(file, line))
		{
			if (std::regex_search(line, match, definePattern))
			{
				defines[match[1]] = static_cast<std::uint32_t>(std::stoul(match[2]));
			}
		}
		return defines;
	}

	// The app cuts each string to <Name>_LEN, so the pool must hold at least that many bytes: the VT rejects a
	// Change String Value longer than the object's length attribute.
	void check_string_lengths(const std::string &headerPath, const ObjectTree &tree)
	{
		const auto defines = read_defines(headerPath);
		const std::string suffix = "_LEN";
		for (const auto &define : defines)
		{
			const auto &name = define.first;
			const auto length = define.second;
			if (!name.ends_with(suffix))
			{
				continue;
			}

			const auto base = name.substr(0, name.size() - suffix.size());
			const auto baseEntry = defines.find(base);
			if (defines.end() == baseEntry)
			{
				violations.push_back("header: " + name + " has no object ID " + base);
				continue;
			}

			const auto countEntry = defines.find(base + "_COUNT");
			const std::uint32_t count = (defines.end() == countEntry) ? 1 : countEntry->second;
			for (std::uint32_t k = 0; k < count; k++)
			{
				const auto id = static_cast<std::uint16_t>(baseEntry->second + k);
				const auto found = tree.find(id);
				if ((tree.end() == found) || (nullptr == found->second) ||
				    (isobus::VirtualTerminalObjectType::OutputString != found->second->get_object_type()))
				{
					flag(id, name + " names an object that is not an Output String");
					continue;
				}

				const auto held = std::static_pointer_cast<isobus::OutputString>(found->second)->get_value().size();
				if (held < length)
				{
					flag(id,
					     name + " is " + std::to_string(length) + " but the string holds " + std::to_string(held) +
					       " bytes, so the VT rejects longer Change String Value commands");
				}
			}
		}
	}
};

class AogPoolTest : public ObjectPoolTest
{
protected:
	void SetUp() override
	{
		validate(AogPoolPath);
	}
};

TEST_F(AogPoolTest, PoolHasNoViolations)
{
	EXPECT_TRUE(violations.empty()) << describe_violations();
}

class MalformedPoolTest : public ObjectPoolTest
{
protected:
	void SetUp() override
	{
		validate(MalformedPoolPath);
	}
};

TEST_F(MalformedPoolTest, ReportsAttributesTheParserRepaired)
{
	EXPECT_TRUE(reported("format byte has undefined value")) << describe_violations();
}

TEST_F(MalformedPoolTest, ReportsDanglingReferencesAndOutOfRangeValues)
{
	EXPECT_TRUE(reported("active mask references object 4660")) << describe_violations();
	EXPECT_TRUE(reported("InputBoolean value 24")) << describe_violations();
}

TEST_F(MalformedPoolTest, ReportsStringLengthsTheHeaderPromisesButThePoolLacks)
{
	EXPECT_TRUE(reported("Row0_LEN is 12 but the string holds 8 bytes")) << describe_violations();
	EXPECT_TRUE(reported("NotAString_LEN names an object that is not an Output String")) << describe_violations();
}
