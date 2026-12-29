/**
 * @file isoxml_export.cpp
 * @brief Builds the ISOXML text of the devices and tasks kept in a TaskStore.
 */

#include "isoxml_export.hpp"

#include "isobus/isobus/can_constants.hpp"

#include <algorithm>
#include <array>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <charconv>
#include <cstdio>
#include <limits>
#include <memory>
#include <sstream>
#include <system_error>

namespace
{
	using namespace isobus::task_controller_object;

	constexpr std::size_t MAX_TEXT_CHARACTERS = 32;
	constexpr std::size_t LABEL_BYTES = 7;
	constexpr std::uint32_t DEVICE_ELEMENT_STRIDE = 10000;

	std::string escape(const std::string &text)
	{
		std::string out;
		for (const char c : text)
		{
			switch (c)
			{
				case '&':
					out += "&amp;";
					break;
				case '<':
					out += "&lt;";
					break;
				case '>':
					out += "&gt;";
					break;
				case '"':
					out += "&quot;";
					break;
				case '\'':
					out += "&apos;";
					break;
				default:
					out += c;
					break;
			}
		}
		return out;
	}

	std::string attribute(const char *name, const std::string &value)
	{
		return std::string(" ") + name + "=\"" + escape(value) + "\"";
	}

	std::string attribute(const char *name, std::uint64_t value)
	{
		return attribute(name, std::to_string(value));
	}

	std::string hex(std::uint64_t value, int digits)
	{
		std::array<char, 17> buffer{};
		std::snprintf(buffer.data(), buffer.size(), "%0*llX", digits, static_cast<unsigned long long>(value));
		return buffer.data();
	}

	std::string element_reference(std::size_t deviceNumber, std::uint16_t elementNumber)
	{
		return "DET-" + std::to_string(deviceNumber * DEVICE_ELEMENT_STRIDE + elementNumber);
	}

	std::size_t character_length(const std::string &text, std::size_t at, std::uint32_t &codePoint)
	{
		const auto lead = static_cast<std::uint8_t>(text[at]);
		const std::size_t length = lead < 0x80 ? 1 : (lead & 0xE0) == 0xC0 ? 2
		  : (lead & 0xF0) == 0xE0                                          ? 3
		  : (lead & 0xF8) == 0xF0                                          ? 4
		                                                                   : 0;
		if (length == 0 || at + length > text.size())
		{
			return 0;
		}
		codePoint = length == 1 ? lead : lead & (0xFFu >> (length + 1));
		for (std::size_t i = 1; i < length; i++)
		{
			const auto next = static_cast<std::uint8_t>(text[at + i]);
			if ((next & 0xC0) != 0x80)
			{
				return 0;
			}
			codePoint = (codePoint << 6) | (next & 0x3F);
		}
		constexpr std::array<std::uint32_t, 5> smallest = { 0, 0, 0x80, 0x800, 0x10000 };
		const bool valid = codePoint >= smallest[length] && codePoint <= 0x10FFFF && (codePoint < 0xD800 || codePoint > 0xDFFF) && codePoint != 0xFFFE && codePoint != 0xFFFF;
		return valid ? length : 0;
	}

	std::string limited(const std::string &text)
	{
		std::string out;
		std::size_t characters = 0;
		for (std::size_t i = 0; i < text.size() && text[i] != '\0' && characters < MAX_TEXT_CHARACTERS;)
		{
			std::uint32_t codePoint = 0;
			const std::size_t length = character_length(text, i, codePoint);
			if (length == 0)
			{
				out += '?';
				characters++;
				i++;
			}
			else
			{
				if (codePoint >= 0x20 && (codePoint < 0x7F || codePoint >= 0xA0))
				{
					out.append(text, i, length);
					characters++;
				}
				i += length;
			}
		}
		return out;
	}

	std::shared_ptr<DeviceObject> find_device(isobus::DeviceDescriptorObjectPool &pool)
	{
		std::shared_ptr<DeviceObject> device;
		for (std::uint16_t i = 0; i < pool.size() && !device; i++)
		{
			device = std::dynamic_pointer_cast<DeviceObject>(pool.get_object_by_index(i));
		}
		return device;
	}

	std::string reversed_hex(const std::string &bytes)
	{
		std::string out;
		for (auto it = bytes.rbegin(); it != bytes.rend(); ++it)
		{
			out += hex(static_cast<std::uint8_t>(*it), 2);
		}
		return out;
	}

	std::string time_attributes(const std::string &start, const std::string &stop)
	{
		std::string out = attribute("A", start);
		if (!stop.empty())
		{
			out += attribute("B", stop);
		}
		return out + attribute("D", 4);
	}

	std::string period_xml(const TaskPeriod &period, const std::vector<TaskDevice> &devices)
	{
		std::string out;
		for (const DeviceAllocation &allocation : period.allocations)
		{
			out += "<DAN" + attribute("A", hex(devices[allocation.device].name, 16)) + attribute("C", "DVC-" + std::to_string(allocation.device + 1)) + ">\n<ASP" + time_attributes(allocation.start, allocation.stop) + "/>\n</DAN>\n";
		}
		out += "<TIM" + time_attributes(period.start, period.stop) + ">\n";
		for (const TotalValue &total : period.values)
		{
			out += "<DLV" + attribute("A", hex(total.ddi, 4)) + attribute("B", std::to_string(std::clamp<std::int64_t>(total.value, std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max()))) +
			  attribute("C", element_reference(total.device + 1, total.element)) + "/>\n";
		}
		return out + "</TIM>\n";
	}

	int task_status(const Task &task)
	{
		if (task.periods.back().stop.empty())
		{
			return 2;
		}
		return task.finished ? 4 : 3;
	}
}

namespace isoxml
{
	std::string task_data_xml(const TaskStore &store)
	{
		const std::string version = PROJECT_VERSION;
		std::string out = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<ISO11783_TaskData VersionMajor=\"3\" VersionMinor=\"3\"" +
		  attribute("ManagementSoftwareManufacturer", "AgOpenGPS") + attribute("ManagementSoftwareVersion", version) +
		  attribute("TaskControllerManufacturer", "AgOpenGPS") + attribute("TaskControllerVersion", version) + " DataTransferOrigin=\"2\">\n";
		for (const TaskDevice &device : store.devices)
		{
			out += device.xml;
		}
		// Every task in one file; ISO 11783-10 F.2.1 only promises 2 000 elements per type, so split by year when DLVs get near it
		for (std::size_t i = 0; i < store.tasks.size(); i++)
		{
			const Task &task = store.tasks[i];
			if (task.periods.empty())
			{
				continue;
			}
			out += "<TSK" + attribute("A", "TSK-" + std::to_string(i + 1)) + attribute("B", limited(task.field)) + attribute("G", task_status(task)) + ">\n";
			for (const TaskPeriod &period : task.periods)
			{
				out += period_xml(period, store.devices);
			}
			out += "</TSK>\n";
		}
		return out + "</ISO11783_TaskData>\n";
	}

	std::string structure_label_hex(isobus::DeviceDescriptorObjectPool &pool)
	{
		const auto device = find_device(pool);
		if (!device)
		{
			return {};
		}
		std::string label = device->get_structure_label().substr(0, LABEL_BYTES);
		label.resize(LABEL_BYTES, '\0');
		const auto extension = device->get_extended_structure_label();
		label.append(extension.begin(), extension.end());
		return reversed_hex(label);
	}

	std::map<std::pair<std::uint16_t, std::uint16_t>, bool> device_totals(const std::string &deviceXml)
	{
		std::map<std::pair<std::uint16_t, std::uint16_t>, bool> totals;
		std::istringstream stream(deviceXml);
		boost::property_tree::ptree tree;
		try
		{
			boost::property_tree::read_xml(stream, tree);
		}
		catch (const boost::property_tree::xml_parser_error &)
		{
			return totals;
		}
		const auto device = tree.get_child_optional("DVC");
		if (!device)
		{
			return totals;
		}
		std::multimap<std::string, std::uint16_t> elements; // By the ID of a process data object the element refers to
		for (const auto &[type, child] : *device)
		{
			const auto number = child.get_optional<std::uint16_t>("<xmlattr>.E");
			if (type != "DET" || !number)
			{
				continue;
			}
			for (const auto &[childType, reference] : child)
			{
				if (childType == "DOR")
				{
					elements.emplace(reference.get("<xmlattr>.A", ""), *number);
				}
			}
		}
		for (const auto &[type, data] : *device)
		{
			const std::string text = data.get("<xmlattr>.B", "");
			std::uint16_t ddi = 0;
			if (type != "DPD" || (data.get<int>("<xmlattr>.D", 0) & static_cast<int>(DeviceProcessDataObject::AvailableTriggerMethods::Total)) == 0 ||
			    std::from_chars(text.data(), text.data() + text.size(), ddi, 16).ec != std::errc())
			{
				continue;
			}
			const bool settable = (data.get<int>("<xmlattr>.C", 0) & static_cast<int>(DeviceProcessDataObject::PropertiesBit::Settable)) != 0;
			const auto [first, last] = elements.equal_range(data.get("<xmlattr>.A", ""));
			for (auto element = first; element != last; ++element)
			{
				totals.emplace(std::make_pair(element->second, ddi), settable);
			}
		}
		return totals;
	}
}
