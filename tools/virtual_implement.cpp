/**
 * @brief A virtual implement for bench tests: joins a real CAN bus as one or more task controller clients, uploads a
 * DDOP and answers the TC like a machine would, so the TC can be tried against a pool without the machine.
 *
 * Usage:
 *   aog_virtual_implement --can_adapter=<driver> --can_channel=<channel> [--section_delay_ms=<ms>] (--ddop=<file> | --preset=<name>)...
 *
 * --first_identity=<n> sets the identity number of the first implement (default 0x1A0000, the next ones count up).
 * Give each process its own range when running several on one bus.
 *
 * Every --ddop or --preset adds one implement with its own control function, so a seeder and a front tank can be on
 * the bus together. A --ddop file is a binary DDOP, e.g. one the TC saved under received/. Its NAME gets a new
 * identity number so it does not clash with the machine it came from.
 *
 * Presets:
 *   amazone  fertiliser over 4.5 m in one section, then seed and micro fertiliser, 6 rows of 75 cm each, and a fan
 *   artemis  three dispensers, each one 6 m section over the same strip
 *   fronttank  a front-mounted tank: one 6 m section ahead of the tractor
 *   seeder   6 m with three products and different section counts: fertiliser 2 x 3 m, seed 8 x 75 cm, micro 4 x 1.5 m,
 *            and a fan
 *
 * A fan is a Function without sections with DDI 46 (setpoint count per time, 1/s) and 47 (actual), starting at 70/s.
 *
 * The implement does what the TC asks, like a machine with section valves would:
 * - Section states (DDI 290) and the work state (DDI 289) come back as the actual values (DDI 161, 141) after a delay,
 *   --section_delay_ms=<ms> (default 500, 0 for at once). Each setpoint is applied after its own delay, in order.
 * - Section states are followed only while the element is in automatic (DDI 160 = 1). The auto/manual state is
 *   reported back. Every element starts in manual until the TC sends it DDI 160 = 1. An element without DDI 160 in
 *   the DDOP follows the last one sent to any element, and a DDOP without any DDI 160 is always in automatic.
 * - Section bits set to 11 (no change) keep the section's state.
 * - A rate setpoint comes straight back as the actual rate.
 */

#include "isobus/hardware_integration/available_can_drivers.hpp"
#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
	using DDI = isobus::DataDescriptionIndex;
	using Element = isobus::task_controller_object::DeviceElementObject;
	using Properties = isobus::task_controller_object::DeviceProcessDataObject::PropertiesBit;
	using Trigger = isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods;

	constexpr std::uint16_t MANUFACTURER_AGOPENGPS = 1407;
	constexpr std::int32_t FAN_SPEED = 70000; ///< DDI 46/47 are in 0.001/s: 70/s, which is 4200 1/min
	std::uint32_t firstIdentity = 0x1A0000; ///< identity numbers of the virtual implements count up from here (--first_identity)
	std::chrono::milliseconds sectionDelay{ 500 }; ///< How long sections and the work state take to follow a setpoint

	// One whole line at a time: the stack's thread and the main loop both print
	std::mutex printMutex;
	void print_line(const std::string &line)
	{
		std::lock_guard<std::mutex> lock(printMutex);
		std::cout << line << std::endl;
	}

	std::atomic<bool> running{ true };

	void stop(int)
	{
		running = false;
	}

	// A section or work state setpoint on its way to becoming the actual value
	struct PendingSetpoint
	{
		std::uint16_t element;
		std::uint16_t actualDdi;
		std::int32_t setpoint;
		std::chrono::steady_clock::time_point due;
	};

	// One task controller client and the values it reports
	struct Implement
	{
		std::string label;
		isobus::NAME name{ 0 };
		std::shared_ptr<isobus::DeviceDescriptorObjectPool> pool;
		std::shared_ptr<isobus::InternalControlFunction> cf;
		std::shared_ptr<isobus::PartneredControlFunction> tc;
		std::unique_ptr<isobus::TaskControllerClient> client;
		std::mutex mutex;
		std::map<std::pair<std::uint16_t, std::uint16_t>, std::int32_t> values; ///< (element number, DDI) -> value
		std::deque<PendingSetpoint> pending; ///< Oldest first. The delay is the same for all, so this is also the order they are due
		std::set<std::uint16_t> sectionControlElements; ///< The elements with DDI 160 in the DDOP
		std::int32_t lastSectionControlState = 0; ///< The last DDI 160 sent to any element, manual before the first one
	};

	bool is_condensed_setpoint(std::uint16_t ddi)
	{
		const auto first = static_cast<std::uint16_t>(DDI::SetpointCondensedWorkState1_16);
		return ddi >= first && ddi < first + 16;
	}

	bool is_condensed_actual(std::uint16_t ddi)
	{
		const auto first = static_cast<std::uint16_t>(DDI::ActualCondensedWorkState1_16);
		return ddi >= first && ddi < first + 16;
	}

	// Whether an element follows section setpoints: its own DDI 160 when the DDOP has one there (manual until the TC
	// sends it), else the last one sent to any element. Caller holds the mutex.
	bool is_automatic(const Implement &implement, std::uint16_t element)
	{
		if (implement.sectionControlElements.empty())
		{
			return true; // The DDOP has no auto/manual state
		}
		if (0 == implement.sectionControlElements.count(element))
		{
			return 1 == implement.lastSectionControlState;
		}
		const auto found = implement.values.find({ element, static_cast<std::uint16_t>(DDI::SectionControlState) });
		return (found != implement.values.end()) && (1 == found->second);
	}

	// Each 2-bit section state from the setpoint, except 11 (no change), which keeps the current state
	std::int32_t merge_condensed(std::int32_t current, std::int32_t setpoint)
	{
		std::uint32_t result = 0;
		for (int i = 0; i < 16; i++)
		{
			const std::uint32_t wanted = (static_cast<std::uint32_t>(setpoint) >> (2 * i)) & 0x03;
			const std::uint32_t now = (static_cast<std::uint32_t>(current) >> (2 * i)) & 0x03;
			result |= ((3 == wanted) ? now : wanted) << (2 * i);
		}
		return static_cast<std::int32_t>(result);
	}

	// A setpoint DDI and the actual DDI the implement reports for it
	std::uint16_t actual_for(std::uint16_t ddi)
	{
		const auto setpointCondensed = static_cast<std::uint16_t>(DDI::SetpointCondensedWorkState1_16);
		if (ddi >= setpointCondensed && ddi < setpointCondensed + 16)
		{
			return static_cast<std::uint16_t>(static_cast<std::uint16_t>(DDI::ActualCondensedWorkState1_16) + (ddi - setpointCondensed));
		}
		switch (static_cast<DDI>(ddi))
		{
			case DDI::SetpointWorkState:
				return static_cast<std::uint16_t>(DDI::ActualWorkState);
			case DDI::SetpointVolumePerAreaApplicationRate:
				return static_cast<std::uint16_t>(DDI::ActualVolumePerAreaApplicationRate);
			case DDI::SetpointMassPerAreaApplicationRate:
				return static_cast<std::uint16_t>(DDI::ActualMassPerAreaApplicationRate);
			case DDI::SetpointCountPerAreaApplicationRate:
				return static_cast<std::uint16_t>(DDI::ActualCountPerAreaApplicationRate);
			case DDI::SetpointCountPerTimeApplicationRate:
				return static_cast<std::uint16_t>(DDI::ActualCountPerTimeApplicationRate);
			default:
				return 0;
		}
	}

	// Whether this implement's DDOP has the element with the DDI. Every client in this process sees the TC's process
	// data for all of them (the stack's client also listens globally), so each one keeps to its own.
	bool has_process_data(const Implement &implement, std::uint16_t element, std::uint16_t ddi)
	{
		using isobus::task_controller_object::ObjectTypes;
		for (std::uint32_t i = 0; i < implement.pool->size(); i++)
		{
			const auto object = implement.pool->get_object_by_index(static_cast<std::uint16_t>(i));
			if (!object || (ObjectTypes::DeviceElement != object->get_object_type()) ||
			    (std::static_pointer_cast<Element>(object)->get_element_number() != element))
			{
				continue;
			}
			for (const auto childId : std::static_pointer_cast<Element>(object)->get_child_object_ids())
			{
				const auto child = implement.pool->get_object_by_id(childId);
				if (child && (ObjectTypes::DeviceProcessData == child->get_object_type()) &&
				    (std::static_pointer_cast<isobus::task_controller_object::DeviceProcessDataObject>(child)->get_ddi() == ddi))
				{
					return true;
				}
				if (child && (ObjectTypes::DeviceProperty == child->get_object_type()) &&
				    (std::static_pointer_cast<isobus::task_controller_object::DevicePropertyObject>(child)->get_ddi() == ddi))
				{
					return true;
				}
			}
			return false;
		}
		return false;
	}

	// The elements with DDI 160 in the DDOP
	std::set<std::uint16_t> find_section_control_elements(const Implement &implement)
	{
		std::set<std::uint16_t> result;
		for (std::uint32_t i = 0; i < implement.pool->size(); i++)
		{
			const auto object = implement.pool->get_object_by_index(static_cast<std::uint16_t>(i));
			if (object && (isobus::task_controller_object::ObjectTypes::DeviceElement == object->get_object_type()))
			{
				const auto element = std::static_pointer_cast<Element>(object)->get_element_number();
				if (has_process_data(implement, element, static_cast<std::uint16_t>(DDI::SectionControlState)))
				{
					result.insert(element);
				}
			}
		}
		return result;
	}

	// Applies the setpoints whose delay has passed and returns the (element, DDI) to report. Caller holds the mutex.
	std::set<std::pair<std::uint16_t, std::uint16_t>> take_due_setpoints(Implement &implement)
	{
		std::set<std::pair<std::uint16_t, std::uint16_t>> report;
		const auto now = std::chrono::steady_clock::now();
		while (!implement.pending.empty() && implement.pending.front().due <= now)
		{
			const PendingSetpoint next = implement.pending.front();
			implement.pending.pop_front();
			auto &value = implement.values[{ next.element, next.actualDdi }];
			// Merged only now, so "no change" keeps what the setpoints before this one did
			const std::int32_t applied = is_condensed_actual(next.actualDdi) ? merge_condensed(value, next.setpoint) : next.setpoint;
			if (value != applied)
			{
				value = applied;
				print_line((std::ostringstream() << "[" << implement.label << "] element " << next.element << " DDI " << next.actualDdi << " now " << applied).str());
			}
			report.emplace(next.element, next.actualDdi);
		}
		return report;
	}

	bool on_request_value(std::uint16_t element, std::uint16_t ddi, std::int32_t &value, void *parent)
	{
		auto *implement = static_cast<Implement *>(parent);
		if (!has_process_data(*implement, element, ddi))
		{
			return false; // Another implement's, or not in the DDOP: no answer
		}
		std::lock_guard<std::mutex> lock(implement->mutex);
		const auto found = implement->values.find({ element, ddi });
		value = (found == implement->values.end()) ? 0 : found->second;
		return true;
	}

	bool on_value_command(std::uint16_t element, std::uint16_t ddi, std::int32_t value, void *parent)
	{
		auto *implement = static_cast<Implement *>(parent);
		if (!has_process_data(*implement, element, ddi))
		{
			return true; // Another implement's
		}
		const std::uint16_t actual = actual_for(ddi);
		std::set<std::pair<std::uint16_t, std::uint16_t>> report; // (element, DDI) to report now
		{
			std::lock_guard<std::mutex> lock(implement->mutex);
			// The section setpoints not followed so far, in case this is a DDI 160 that turns automatic on
			std::vector<PendingSetpoint> waiting;
			const auto due = std::chrono::steady_clock::now() + sectionDelay;
			if (static_cast<std::uint16_t>(DDI::SectionControlState) == ddi)
			{
				for (const auto &entry : implement->values)
				{
					if (is_condensed_setpoint(entry.first.second) && !is_automatic(*implement, entry.first.first))
					{
						waiting.push_back({ entry.first.first, actual_for(entry.first.second), entry.second, due });
					}
				}
			}
			const bool changed = implement->values[{ element, ddi }] != value;
			implement->values[{ element, ddi }] = value;
			if (changed)
			{
				print_line((std::ostringstream() << "[" << implement->label << "] element " << element << " DDI " << ddi << " = " << value).str());
			}
			if (static_cast<std::uint16_t>(DDI::SectionControlState) == ddi)
			{
				implement->lastSectionControlState = value;
				report.emplace(element, ddi);
				// Now in automatic: follow the section setpoints the TC already sent
				for (const auto &setpoint : waiting)
				{
					if (is_automatic(*implement, setpoint.element))
					{
						implement->pending.push_back(setpoint);
					}
				}
				// In manual the operator's switches decide, so no waiting section state goes on. The work state does.
				implement->pending.erase(std::remove_if(implement->pending.begin(),
				                                        implement->pending.end(),
				                                        [implement](const PendingSetpoint &setpoint) {
					                                        return is_condensed_actual(setpoint.actualDdi) && !is_automatic(*implement, setpoint.element);
				                                        }),
				                         implement->pending.end());
			}
			else if (is_condensed_setpoint(ddi))
			{
				if (is_automatic(*implement, element))
				{
					implement->pending.push_back({ element, actual, value, due });
				}
				else if (changed)
				{
					print_line((std::ostringstream() << "[" << implement->label << "] element " << element << " is in manual: section setpoint not followed").str());
				}
			}
			else if (static_cast<std::uint16_t>(DDI::SetpointWorkState) == ddi)
			{
				implement->pending.push_back({ element, actual, value, due });
			}
			else if (0 != actual)
			{
				implement->values[{ element, actual }] = value;
				report.emplace(element, actual);
			}
			if (sectionDelay.count() == 0)
			{
				report.merge(take_due_setpoints(*implement)); // No delay: apply at once
			}
		}
		for (const auto &entry : report)
		{
			implement->client->on_value_changed_trigger(entry.first, entry.second);
		}
		return true;
	}

	// Applies the actual values whose delay has passed and reports them
	void apply_due_actuals(Implement &implement)
	{
		std::set<std::pair<std::uint16_t, std::uint16_t>> report;
		{
			std::lock_guard<std::mutex> lock(implement.mutex);
			report = take_due_setpoints(implement);
		}
		for (const auto &entry : report)
		{
			implement.client->on_value_changed_trigger(entry.first, entry.second);
		}
	}

	// Builds the pools of the presets: a function element per product, with its sections under it
	class PoolBuilder
	{
	public:
		PoolBuilder(const std::string &designator, const std::string &structureLabel, const isobus::NAME &name) :
		  pool(std::make_shared<isobus::DeviceDescriptorObjectPool>(4))
		{
			const std::array<std::uint8_t, 7> localization = { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF };
			ok = pool->add_device(designator, "1.0", "VIRTUAL", structureLabel, localization, {}, name.get_full_name());
			ok = ok && pool->add_device_element(designator, 0, 0, Element::Type::Device, DEVICE_ID);
		}

		/// @param rateDdi the settable rate setpoint (DDI 1, 6 or 11); its actual is the next DDI
		/// @param sectionWidthsMm one entry per section, left to right; they sit side by side, centred on the boom
		void add_product(const std::string &designator, std::int32_t xOffsetMm, std::uint16_t rateDdi, const std::vector<std::int32_t> &sectionWidthsMm)
		{
			const std::uint16_t functionId = nextId++;
			const std::uint16_t functionNumber = nextElement++;
			std::int32_t total = 0;
			for (const auto width : sectionWidthsMm)
			{
				total += width;
			}
			ok = ok && pool->add_device_element(designator, functionNumber, DEVICE_ID, Element::Type::Function, functionId);
			add_process_data(functionId, DDI::SectionControlState, true);
			add_process_data(functionId, DDI::SetpointWorkState, true);
			add_process_data(functionId, DDI::ActualWorkState, false);
			add_process_data(functionId, DDI::SetpointCondensedWorkState1_16, true);
			add_process_data(functionId, DDI::ActualCondensedWorkState1_16, false);
			add_process_data(functionId, static_cast<DDI>(rateDdi), true);
			add_process_data(functionId, static_cast<DDI>(rateDdi + 1), false);
			add_property(functionId, DDI::DeviceElementOffsetX, xOffsetMm);
			add_property(functionId, DDI::DeviceElementOffsetY, 0);
			add_property(functionId, DDI::DeviceElementOffsetZ, 0);
			add_property(functionId, DDI::ActualWorkingWidth, total);

			std::int32_t left = -total / 2;
			for (std::size_t i = 0; i < sectionWidthsMm.size(); i++)
			{
				const std::uint16_t sectionId = nextId++;
				ok = ok && pool->add_device_element("Section " + std::to_string(i + 1), nextElement++, functionId, Element::Type::Section, sectionId);
				add_property(sectionId, DDI::DeviceElementOffsetX, xOffsetMm);
				add_property(sectionId, DDI::DeviceElementOffsetY, left + sectionWidthsMm[i] / 2);
				add_property(sectionId, DDI::DeviceElementOffsetZ, 0);
				add_property(sectionId, DDI::ActualWorkingWidth, sectionWidthsMm[i]);
				left += sectionWidthsMm[i];
			}
			// Every section starts off, the rest of the 16 are not installed
			std::uint32_t condensed = 0;
			for (std::size_t i = sectionWidthsMm.size(); i < 16; i++)
			{
				condensed |= 3u << (2 * i);
			}
			initialValues[{ functionNumber, static_cast<std::uint16_t>(DDI::ActualCondensedWorkState1_16) }] = static_cast<std::int32_t>(condensed);
		}

		/// @brief A fan: a Function without sections, speed as DDI 46 (setpoint) and 47 (actual), in 0.001/s
		void add_fan(std::int32_t speed)
		{
			const std::uint16_t fanId = nextId++;
			const std::uint16_t fanNumber = nextElement++;
			ok = ok && pool->add_device_element("Fan", fanNumber, DEVICE_ID, Element::Type::Function, fanId);
			add_process_data(fanId, DDI::SetpointCountPerTimeApplicationRate, true);
			add_process_data(fanId, DDI::ActualCountPerTimeApplicationRate, false);
			initialValues[{ fanNumber, static_cast<std::uint16_t>(DDI::SetpointCountPerTimeApplicationRate) }] = speed;
			initialValues[{ fanNumber, static_cast<std::uint16_t>(DDI::ActualCountPerTimeApplicationRate) }] = speed;
		}

		std::shared_ptr<isobus::DeviceDescriptorObjectPool> pool;
		std::map<std::pair<std::uint16_t, std::uint16_t>, std::int32_t> initialValues;
		bool ok = true;

	private:
		static constexpr std::uint16_t DEVICE_ID = 1;

		void add_process_data(std::uint16_t elementId, DDI ddi, bool settable)
		{
			const std::uint16_t id = nextId++;
			const std::uint8_t properties = settable ? static_cast<std::uint8_t>(Properties::Settable) : 0;
			const std::uint8_t triggers = static_cast<std::uint8_t>(Trigger::OnChange) | static_cast<std::uint8_t>(Trigger::TimeInterval);
			ok = ok && pool->add_device_process_data("PD " + std::to_string(static_cast<std::uint16_t>(ddi)), static_cast<std::uint16_t>(ddi), isobus::NULL_OBJECT_ID, properties, triggers, id);
			link(elementId, id);
		}

		void add_property(std::uint16_t elementId, DDI ddi, std::int32_t value)
		{
			const std::uint16_t id = nextId++;
			ok = ok && pool->add_device_property("P " + std::to_string(static_cast<std::uint16_t>(ddi)), value, static_cast<std::uint16_t>(ddi), isobus::NULL_OBJECT_ID, id);
			link(elementId, id);
		}

		void link(std::uint16_t elementId, std::uint16_t childId)
		{
			const auto element = pool->get_object_by_id(elementId);
			if (element && isobus::task_controller_object::ObjectTypes::DeviceElement == element->get_object_type())
			{
				std::static_pointer_cast<Element>(element)->add_reference_to_child_object(childId);
			}
		}

		std::uint16_t nextId = 10;
		std::uint16_t nextElement = 1;
	};

	isobus::NAME implement_name(std::uint8_t deviceClass, std::uint32_t identity)
	{
		isobus::NAME name(0);
		name.set_arbitrary_address_capable(true);
		name.set_industry_group(2);
		name.set_device_class(deviceClass);
		name.set_function_code(128);
		name.set_manufacturer_code(MANUFACTURER_AGOPENGPS);
		name.set_identity_number(identity);
		return name;
	}

	bool build_preset(const std::string &preset, Implement &implement, std::uint32_t identity)
	{
		implement.name = implement_name(4, identity);
		if ("amazone" == preset)
		{
			PoolBuilder builder("Seeder + fertiliser", "VIAMZ01", implement.name);
			const std::vector<std::int32_t> rows(6, 750);
			builder.add_product("Fertiliser", -1500, static_cast<std::uint16_t>(DDI::SetpointMassPerAreaApplicationRate), { 4500 });
			builder.add_product("Seed", -2500, static_cast<std::uint16_t>(DDI::SetpointCountPerAreaApplicationRate), rows);
			builder.add_product("Micro fertiliser", -2400, static_cast<std::uint16_t>(DDI::SetpointMassPerAreaApplicationRate), rows);
			builder.add_fan(FAN_SPEED);
			implement.pool = builder.pool;
			implement.values = builder.initialValues;
			return builder.ok;
		}
		if ("artemis" == preset)
		{
			PoolBuilder builder("Seeder, 3 dispensers", "VIART01", implement.name);
			for (int i = 1; i <= 3; i++)
			{
				builder.add_product("Seeder " + std::to_string(i), -2000, static_cast<std::uint16_t>(DDI::SetpointMassPerAreaApplicationRate), { 6000 });
			}
			implement.pool = builder.pool;
			implement.values = builder.initialValues;
			return builder.ok;
		}
		if ("fronttank" == preset)
		{
			implement.name = implement_name(5, identity);
			PoolBuilder builder("Front tank", "VIFRT01", implement.name);
			builder.add_product("Front tank", 1500, static_cast<std::uint16_t>(DDI::SetpointMassPerAreaApplicationRate), { 6000 });
			implement.pool = builder.pool;
			implement.values = builder.initialValues;
			return builder.ok;
		}
		if ("seeder" == preset)
		{
			PoolBuilder builder("Seeder 6 m", "VISDR01", implement.name);
			builder.add_product("Fertiliser", -1500, static_cast<std::uint16_t>(DDI::SetpointMassPerAreaApplicationRate), { 3000, 3000 });
			builder.add_product("Seed", -2500, static_cast<std::uint16_t>(DDI::SetpointCountPerAreaApplicationRate), std::vector<std::int32_t>(8, 750));
			builder.add_product("Micro fertiliser", -2400, static_cast<std::uint16_t>(DDI::SetpointMassPerAreaApplicationRate), std::vector<std::int32_t>(4, 1500));
			builder.add_fan(FAN_SPEED);
			implement.pool = builder.pool;
			implement.values = builder.initialValues;
			return builder.ok;
		}
		std::cout << "Unknown preset " << preset << " (amazone, artemis, fronttank, seeder)" << std::endl;
		return false;
	}

	bool load_ddop(const std::string &path, Implement &implement, std::uint32_t identity)
	{
		std::ifstream file(path, std::ios::binary);
		std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
		// A version 3 pool has no extended structure label, and a version 4 reader rejects it
		bool read = false;
		for (const std::uint8_t version : { 4, 3 })
		{
			implement.pool = std::make_shared<isobus::DeviceDescriptorObjectPool>(version);
			read = !data.empty() && implement.pool->deserialize_binary_object_pool(data, isobus::NAME(0));
			if (read)
			{
				break;
			}
		}
		if (!read)
		{
			std::cout << path << ": cannot read the DDOP" << std::endl;
			return false;
		}
		for (std::uint16_t i = 0; i < implement.pool->size(); i++)
		{
			const auto object = implement.pool->get_object_by_index(i);
			if (object && isobus::task_controller_object::ObjectTypes::Device == object->get_object_type())
			{
				auto device = std::static_pointer_cast<isobus::task_controller_object::DeviceObject>(object);
				implement.name = isobus::NAME(device->get_iso_name());
				implement.name.set_identity_number(identity);
				implement.name.set_arbitrary_address_capable(true);
				device->set_iso_name(implement.name.get_full_name());
				return true;
			}
		}
		std::cout << path << ": the DDOP has no device object" << std::endl;
		return false;
	}

	std::shared_ptr<isobus::CANHardwarePlugin> create_can_driver(const std::string &adapter, const std::string &channel)
	{
#if defined(_WIN32)
		if ("peak-pcan" == adapter)
		{
			return std::make_shared<isobus::PCANBasicWindowsPlugin>(PCAN_USBBUS1 - 1 + std::stoi(channel.empty() ? "1" : channel));
		}
		if ("innomaker-usb2can" == adapter)
		{
			return std::make_shared<isobus::InnoMakerUSB2CANWindowsPlugin>(std::stoi(channel.empty() ? "1" : channel) - 1);
		}
#endif
#if defined(ISOBUS_WINDOWSCANDLELIGHT_AVAILABLE)
		if ("candlelight" == adapter || "gs_usb" == adapter)
		{
			return std::make_shared<isobus::CandleLightWindowsPlugin>(static_cast<std::uint8_t>((std::max)(std::stoi(channel.empty() ? "1" : channel), 1) - 1));
		}
#endif
#if defined(ISOBUS_PROEMIONCANLINK_AVAILABLE)
		if ("proemion" == adapter)
		{
			return std::make_shared<isobus::ProemionCANLinkInterface>(channel);
		}
#endif
#if defined(ISOBUS_SOCKETCAN_AVAILABLE)
		if ("socketcan" == adapter)
		{
			return std::make_shared<isobus::SocketCANInterface>(channel.empty() ? "can0" : channel);
		}
#endif
		std::cout << "CAN adapter '" << adapter << "' is unknown or not in this build" << std::endl;
		return nullptr;
	}
} // namespace

int main(int argc, char **argv)
{
	std::string adapter;
	std::string channel;
	std::vector<std::pair<std::string, std::string>> sources; // ("ddop" | "preset", value)
	for (int i = 1; i < argc; i++)
	{
		const std::string arg = argv[i];
		const auto equals = arg.find('=');
		const std::string key = arg.substr(0, equals);
		const std::string value = (std::string::npos == equals) ? "" : arg.substr(equals + 1);
		if ("--can_adapter" == key)
		{
			adapter = value;
		}
		else if ("--can_channel" == key)
		{
			channel = value;
		}
		else if ("--first_identity" == key)
		{
			// Several processes on one bus need different NAMEs
			firstIdentity = static_cast<std::uint32_t>(std::stoul(value, nullptr, 0));
		}
		else if ("--section_delay_ms" == key)
		{
			sectionDelay = std::chrono::milliseconds(std::stoi(value));
		}
		else if ("--ddop" == key || "--preset" == key)
		{
			sources.emplace_back(key.substr(2), value);
		}
		else
		{
			std::cout << "Usage: aog_virtual_implement --can_adapter=<driver> --can_channel=<channel> [--section_delay_ms=<ms>] [--first_identity=<n>] (--ddop=<file> | --preset=amazone|artemis|fronttank|seeder)..." << std::endl;
			return 3;
		}
	}
	if (sources.empty())
	{
		std::cout << "Give at least one --ddop=<file> or --preset=<name>" << std::endl;
		return 3;
	}

	std::vector<std::unique_ptr<Implement>> implements;
	for (std::size_t i = 0; i < sources.size(); i++)
	{
		auto implement = std::make_unique<Implement>();
		const auto identity = static_cast<std::uint32_t>(firstIdentity + i);
		implement->label = sources[i].second;
		const bool ok = ("preset" == sources[i].first) ? build_preset(sources[i].second, *implement, identity) : load_ddop(sources[i].second, *implement, identity);
		if (!ok)
		{
			return 2;
		}
		implement->sectionControlElements = find_section_control_elements(*implement);
		implements.push_back(std::move(implement));
	}

	auto driver = create_can_driver(adapter, channel);
	if (!driver)
	{
		return 3;
	}
	isobus::CANHardwareInterface::set_number_of_can_channels(1);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, driver);
	if (!isobus::CANHardwareInterface::start())
	{
		std::cout << "Could not open the CAN adapter" << std::endl;
		return 1;
	}
	std::signal(SIGINT, stop);
	std::signal(SIGTERM, stop);

	const std::vector<isobus::NAMEFilter> tcFilters = {
		{ isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController) },
		{ isobus::NAME::NAMEParameters::FunctionInstance, 0 }
	};
	const auto tc = isobus::CANNetworkManager::CANNetwork.create_partnered_control_function(0, tcFilters);
	std::uint8_t preferredAddress = 0x90;
	for (auto &implement : implements)
	{
		implement->cf = isobus::CANNetworkManager::CANNetwork.create_internal_control_function(implement->name, 0, preferredAddress++);
		// One partner for all: the stack binds the TC to only the first of several partners with the same filters
		implement->tc = tc;
		implement->client = std::make_unique<isobus::TaskControllerClient>(implement->tc, implement->cf, nullptr);
		implement->client->configure(implement->pool, 3, 64, 0, false, false, false, false, true);
		implement->client->add_request_value_callback(on_request_value, implement.get());
		implement->client->add_value_command_callback(on_value_command, implement.get());
		implement->client->initialize(true);
		print_line((std::ostringstream() << "[" << implement->label << "] NAME " << std::hex << implement->name.get_full_name() << std::dec << ", waiting for a task controller").str());
	}

	std::vector<isobus::TaskControllerClient::StateMachineState> shown(implements.size(), isobus::TaskControllerClient::StateMachineState::Disconnected);
	while (running)
	{
		for (auto &implement : implements)
		{
			apply_due_actuals(*implement);
		}
		for (std::size_t i = 0; i < implements.size(); i++)
		{
			const auto state = implements[i]->client->get_state();
			if (state != shown[i])
			{
				shown[i] = state;
				print_line((std::ostringstream() << "[" << implements[i]->label << "] address " << static_cast<int>(implements[i]->cf->get_address()) << ", state " << static_cast<int>(state) << (implements[i]->client->get_is_connected() ? " (connected)" : "")).str());
			}
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}

	for (auto &implement : implements)
	{
		implement->client->terminate();
	}
	isobus::CANHardwareInterface::stop();
	return 0;
}
