/**
 * @file isoxml_export.cpp
 * @brief Builds the ISOXML text of the devices and tasks kept in a TaskStore.
 */

#include "isoxml_export.hpp"

#include "isobus/isobus/can_constants.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdio>
#include <iterator>
#include <memory>

namespace
{
	using namespace isobus::task_controller_object;

	constexpr std::size_t MAX_TEXT_CHARACTERS = 32;
	constexpr std::size_t LABEL_BYTES = 7;
	constexpr std::uint32_t DEVICE_ELEMENT_STRIDE = 10000;
	constexpr std::uint16_t PROPERTIES_VERSION_3_MASK = 0x03;
	constexpr std::uint8_t NOT_AVAILABLE = 0xFF;
	constexpr std::uint8_t LARGEST_LABEL_BYTE = 0xFE;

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

	std::string scale_text(float scale)
	{
		std::array<char, 64> buffer{};
		const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), scale, std::chars_format::fixed);
		return std::string(buffer.data(), result.ptr);
	}

	template<typename T, typename Function>
	void for_each_object(isobus::DeviceDescriptorObjectPool &pool, Function function)
	{
		for (std::uint16_t i = 0; i < pool.size(); i++)
		{
			if (auto object = std::dynamic_pointer_cast<T>(pool.get_object_by_index(i)))
			{
				function(*object);
			}
		}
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

	std::string element_xml(isobus::DeviceDescriptorObjectPool &pool, const DeviceElementObject &element, std::size_t deviceNumber)
	{
		std::string children;
		for (const std::uint16_t childId : element.get_child_object_ids())
		{
			const auto child = pool.get_object_by_id(childId);
			if (std::dynamic_pointer_cast<DeviceProcessDataObject>(child) || std::dynamic_pointer_cast<DevicePropertyObject>(child))
			{
				children += "<DOR" + attribute("A", childId) + "/>\n";
			}
		}
		std::string out = "<DET" + attribute("A", element_reference(deviceNumber, element.get_element_number())) +
		  attribute("B", element.get_object_id()) + attribute("C", static_cast<std::uint8_t>(element.get_type())) +
		  attribute("D", limited(element.get_designator())) + attribute("E", element.get_element_number()) +
		  attribute("F", element.get_parent_object());
		return children.empty() ? out + "/>\n" : out + ">\n" + children + "</DET>\n";
	}

	std::string presentation_attribute(const char *name, std::uint16_t objectId)
	{
		return objectId == isobus::NULL_OBJECT_ID ? std::string() : attribute(name, objectId);
	}

	std::string period_xml(const TaskPeriod &period)
	{
		std::string out = "<TIM" + attribute("A", period.start);
		if (!period.stop.empty())
		{
			out += attribute("B", period.stop);
		}
		out += attribute("D", 4) + ">\n";
		for (const TotalValue &total : period.values)
		{
			out += "<DLV" + attribute("A", hex(total.ddi, 4)) + attribute("B", std::to_string(total.value)) +
			  attribute("C", element_reference(total.device + 1, total.element)) + "/>\n";
		}
		return out + "</TIM>\n";
	}

	int task_status(const Task &task)
	{
		if (!task.periods.empty() && task.periods.back().stop.empty())
		{
			return 2;
		}
		return task.finished ? 4 : 3;
	}
}

namespace isoxml
{
	std::string device_xml(isobus::DeviceDescriptorObjectPool &pool, std::uint64_t clientName, std::size_t deviceNumber)
	{
		const auto device = find_device(pool);
		if (!device)
		{
			return {};
		}
		auto localization = device->get_localization_label();
		// Implements send FF for units they don't have, but the schema only takes FF in the last byte
		std::replace(localization.begin(), std::prev(localization.end()), NOT_AVAILABLE, LARGEST_LABEL_BYTE);
		const std::string label = structure_label_hex(pool);
		std::string out = "<DVC" + attribute("A", "DVC-" + std::to_string(deviceNumber)) + attribute("B", limited(device->get_designator())) +
		  attribute("C", limited(device->get_software_version())) + attribute("D", hex(clientName, 16)) +
		  attribute("E", limited(device->get_serial_number())) + attribute("F", label.substr(label.size() - 2 * LABEL_BYTES)) +
		  attribute("G", reversed_hex(std::string(localization.begin(), localization.end()))) + ">\n";

		for_each_object<DeviceElementObject>(pool, [&](const DeviceElementObject &element) { out += element_xml(pool, element, deviceNumber); });
		for_each_object<DeviceProcessDataObject>(pool, [&](const DeviceProcessDataObject &data) {
			out += "<DPD" + attribute("A", data.get_object_id()) + attribute("B", hex(data.get_ddi(), 4)) +
			  attribute("C", data.get_properties_bitfield() & PROPERTIES_VERSION_3_MASK) + attribute("D", data.get_trigger_methods_bitfield()) +
			  attribute("E", limited(data.get_designator())) + presentation_attribute("F", data.get_device_value_presentation_object_id()) + "/>\n";
		});
		for_each_object<DevicePropertyObject>(pool, [&](const DevicePropertyObject &property) {
			out += "<DPT" + attribute("A", property.get_object_id()) + attribute("B", hex(property.get_ddi(), 4)) +
			  attribute("C", std::to_string(property.get_value())) + attribute("D", limited(property.get_designator())) +
			  presentation_attribute("E", property.get_device_value_presentation_object_id()) + "/>\n";
		});
		for_each_object<DeviceValuePresentationObject>(pool, [&](const DeviceValuePresentationObject &presentation) {
			out += "<DVP" + attribute("A", presentation.get_object_id()) + attribute("B", std::to_string(presentation.get_offset())) +
			  attribute("C", scale_text(presentation.get_scale())) + attribute("D", presentation.get_number_of_decimals()) +
			  attribute("E", limited(presentation.get_designator())) + "/>\n";
		});
		return out + "</DVC>\n";
	}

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
			out += "<TSK" + attribute("A", "TSK-" + std::to_string(i + 1)) + attribute("B", limited(task.field)) + attribute("G", task_status(task)) + ">\n";
			for (const TaskPeriod &period : task.periods)
			{
				out += period_xml(period);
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
}
