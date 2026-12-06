/**
 * @brief Connects a stack TaskControllerClient to MyTCServer over a virtual CAN bus and checks the
 * process data commands the TC sends for each section control phase. Time is fake, so a run takes
 * well under a second.
 *
 * Usage: test_tc_virtual_implement <case>. Returns 0 when every phase matches, 1 on the first
 * mismatch, 2 for an unknown case.
 */

#include "task_controller.hpp"

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/utility/system_timing.hpp"
#include "isobus/utility/time_source.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
	using Properties = isobus::task_controller_object::DeviceProcessDataObject::PropertiesBit;
	using Trigger = isobus::task_controller_object::DeviceProcessDataObject::AvailableTriggerMethods;
	using Element = isobus::task_controller_object::DeviceElementObject;

	struct Command
	{
		std::uint16_t element;
		std::uint16_t ddi;
		std::uint32_t value;
		auto operator<=>(const Command &) const = default;
	};

	struct PoolCase
	{
		const char *name;
		std::uint8_t sections;
		bool condensedSetpoint;
		bool condensedActual;
		bool condensedActualSettable;
		bool perElement141;
		bool workState289;
		bool sectionControl160;
		std::set<Command> connect;
		std::set<Command> enable;
		std::set<Command> pattern;
		std::set<Command> disable;
	};

	const PoolCase CASES[] = {
		{ "condensed_18",
		  18,
		  true,
		  false,
		  false,
		  false,
		  true,
		  true,
		  {},
		  { { 1, 160, 1 }, { 1, 290, 0x00000000 }, { 1, 289, 0 }, { 1, 291, 0xFFFFFFF0 } },
		  { { 1, 290, 0x11111111 }, { 1, 289, 1 }, { 1, 291, 0xFFFFFFF1 } },
		  { { 1, 160, 0 } } },
	};

	constexpr std::uint16_t DEVICE_ELEMENT_ID = 1;
	constexpr std::uint16_t BOOM_ID = 2;
	constexpr std::uint16_t SECTION_ID = 10;
	constexpr std::uint16_t PROCESS_DATA_ID = 1000;
	constexpr std::uint8_t BOOM_ELEMENT_NUMBER = 1;
	constexpr std::uint8_t BLOCKS_PER_MESSAGE = NUMBER_SECTIONS_PER_CONDENSED_MESSAGE;

	std::shared_ptr<isobus::DeviceDescriptorObjectPool> build_pool(const PoolCase &c, const isobus::NAME &clientName)
	{
		auto pool = std::make_shared<isobus::DeviceDescriptorObjectPool>(3);
		const std::array<std::uint8_t, 7> localization = { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF };
		bool ok = pool->add_device("Test implement", "1.0", "1", "TEST1", localization, {}, clientName.get_full_name());
		ok = ok && pool->add_device_element("Device", 0, 0, Element::Type::Device, DEVICE_ELEMENT_ID);
		ok = ok && pool->add_device_element("Boom", BOOM_ELEMENT_NUMBER, DEVICE_ELEMENT_ID, Element::Type::Function, BOOM_ID);
		for (std::uint8_t i = 0; i < c.sections; i++)
		{
			ok = ok && pool->add_device_element("Section", static_cast<std::uint16_t>(BOOM_ELEMENT_NUMBER + 1 + i), BOOM_ID, Element::Type::Section, SECTION_ID + i);
		}

		std::uint16_t nextId = PROCESS_DATA_ID;
		auto add_process_data = [&](std::uint16_t ddi, bool settable, std::uint16_t parentId) {
			const std::uint16_t id = nextId++;
			const std::uint8_t properties = settable ? static_cast<std::uint8_t>(Properties::Settable) : 0;
			ok = ok && pool->add_device_process_data("PD", ddi, isobus::NULL_OBJECT_ID, properties, static_cast<std::uint8_t>(Trigger::OnChange), id);
			std::static_pointer_cast<Element>(pool->get_object_by_id(parentId))->add_reference_to_child_object(id);
		};

		if (c.sectionControl160)
		{
			add_process_data(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SectionControlState), true, BOOM_ID);
		}
		if (c.workState289)
		{
			add_process_data(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointWorkState), true, BOOM_ID);
		}
		for (std::uint8_t block = 0; block * BLOCKS_PER_MESSAGE < c.sections; block++)
		{
			if (c.condensedSetpoint)
			{
				add_process_data(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SetpointCondensedWorkState1_16) + block, true, BOOM_ID);
			}
			if (c.condensedActual)
			{
				add_process_data(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualCondensedWorkState1_16) + block, c.condensedActualSettable, BOOM_ID);
			}
		}
		if (c.perElement141)
		{
			for (std::uint8_t i = 0; i < c.sections; i++)
			{
				add_process_data(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkState), true, SECTION_ID + i);
			}
		}
		if (!ok)
		{
			std::cerr << "Could not build the pool for " << c.name << std::endl;
			std::exit(2);
		}
		return pool;
	}

	std::mutex commandsMutex;
	std::set<Command> recorded;
	std::map<std::pair<std::uint16_t, std::uint16_t>, std::int32_t> implementState;

	std::set<Command> take_commands()
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		return std::exchange(recorded, {});
	}

	void set_implement_state(std::uint16_t element, std::uint16_t ddi, std::int32_t value)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		implementState[{ element, ddi }] = value;
	}

	bool on_value_command(std::uint16_t element, std::uint16_t ddi, std::int32_t value, void *)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		recorded.insert({ element, ddi, static_cast<std::uint32_t>(value) });
		implementState[{ element, ddi }] = value;
		return true;
	}

	// Echoes what the TC set. Otherwise the client's first on-change report of DDI 160 = 0 can arrive after
	// the TC has enabled auto and flip the TC back to manual.
	bool on_request_value(std::uint16_t element, std::uint16_t ddi, std::int32_t &value, void *)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		auto it = implementState.find({ element, ddi });
		value = (it == implementState.end()) ? 0 : it->second;
		return true;
	}

	// The TC treats time 0 as "never", so the clock starts after 0.
	class FakeClock : public isobus::TimeSource
	{
	public:
		std::atomic<std::uint64_t> us{ 1000000 };

		std::uint32_t get_current_time_ms() const override
		{
			return static_cast<std::uint32_t>(us / 1000);
		}

		std::uint64_t get_current_time_us() const override
		{
			return us;
		}
	};

	FakeClock fakeClock;

	// The per-channel receive threads run in real time, so the sleep gives them a moment to move frames
	// into the stack queue before the next update.
	void step()
	{
		fakeClock.us += 10000;
		isobus::CANHardwareInterface::update();
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	void pump(MyTCServer &tc, isobus::TaskControllerClient &client, std::uint32_t ms)
	{
		for (std::uint32_t i = 0; i < ms / 10; i++)
		{
			step();
			tc.request_measurement_commands();
			tc.update();
			client.update();
		}
	}

	std::string format(const std::set<Command> &commands)
	{
		std::string text = "{";
		char buffer[64];
		for (const auto &c : commands)
		{
			std::snprintf(buffer, sizeof(buffer), " {element %u, DDI %u, value 0x%08X}", c.element, c.ddi, c.value);
			text += buffer;
		}
		return text + " }";
	}

	bool check(const char *phase, const std::set<Command> &expected)
	{
		const auto got = take_commands();
		if (got == expected)
		{
			return true;
		}
		std::cerr << "FAIL at phase '" << phase << "'\n  expected: " << format(expected) << "\n  got:      " << format(got) << std::endl;
		return false;
	}

	bool wait_for_addresses(const std::shared_ptr<isobus::InternalControlFunction> &tcCF, const std::shared_ptr<isobus::InternalControlFunction> &clientCF)
	{
		for (int i = 0; i < 500; i++)
		{
			if (tcCF->get_address_valid() && clientCF->get_address_valid())
			{
				return true;
			}
			step();
		}
		return false;
	}
} // namespace

int main(int argc, char **argv)
{
	const PoolCase *c = nullptr;
	for (const auto &candidate : CASES)
	{
		if (argc > 1 && std::string(argv[1]) == candidate.name)
		{
			c = &candidate;
		}
	}
	if (nullptr == c)
	{
		std::cerr << "Unknown case " << (argc > 1 ? argv[1] : "(none)") << std::endl;
		return 2;
	}

	isobus::SystemTiming::override_time_source(&fakeClock);

	isobus::CANHardwareInterface::set_number_of_can_channels(2);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<isobus::VirtualCANPlugin>("tc_virtual_implement"));
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(1, std::make_shared<isobus::VirtualCANPlugin>("tc_virtual_implement"));
	isobus::CANHardwareInterface::start(false);

	isobus::NAME tcNAME(0);
	tcNAME.set_arbitrary_address_capable(true);
	tcNAME.set_industry_group(2);
	tcNAME.set_device_class(0);
	tcNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	tcNAME.set_identity_number(1);
	tcNAME.set_ecu_instance(0);
	tcNAME.set_function_instance(0);
	tcNAME.set_device_class_instance(0);
	tcNAME.set_manufacturer_code(1407);

	isobus::NAME clientNAME(0);
	clientNAME.set_arbitrary_address_capable(true);
	clientNAME.set_industry_group(2);
	clientNAME.set_device_class(6);
	clientNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::RateControl));
	clientNAME.set_identity_number(2);
	clientNAME.set_ecu_instance(0);
	clientNAME.set_function_instance(0);
	clientNAME.set_device_class_instance(0);
	clientNAME.set_manufacturer_code(1407);

	auto &network = isobus::CANNetworkManager::CANNetwork;
	auto tcCF = network.create_internal_control_function(tcNAME, 0, 0xF7);
	auto clientCF = network.create_internal_control_function(clientNAME, 1, 0x80);
	const std::vector<isobus::NAMEFilter> tcFilters = {
		{ isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController) },
		{ isobus::NAME::NAMEParameters::FunctionInstance, 0 },
		{ isobus::NAME::NAMEParameters::IndustryGroup, static_cast<std::uint8_t>(isobus::NAME::IndustryGroup::AgriculturalAndForestryEquipment) },
		{ isobus::NAME::NAMEParameters::DeviceClass, static_cast<std::uint8_t>(isobus::NAME::DeviceClass::NonSpecific) }
	};
	auto partner = network.create_partnered_control_function(1, tcFilters);

	if (!wait_for_addresses(tcCF, clientCF))
	{
		std::cerr << "Control functions did not claim an address" << std::endl;
		return 1;
	}

	MyTCServer tc(tcCF);
	tc.initialize();

	isobus::TaskControllerClient client(partner, clientCF, nullptr);
	client.configure(build_pool(*c, clientNAME), 1, 64, 0, false, false, false, false, true);
	client.add_request_value_callback(on_request_value, nullptr);
	client.add_value_command_callback(on_value_command, nullptr);
	client.initialize(false);

	std::vector<bool> demand(64);
	for (std::size_t i = 0; i < demand.size(); i += 2)
	{
		demand[i] = true;
	}
	std::vector<bool> allOn(64, true);

	bool connected = false;
	for (int i = 0; i < 3000 && !connected; i++)
	{
		pump(tc, client, 10);
		const auto clients = tc.get_clients();
		connected = (1 == clients.size()) && (0 == c->sections || clients.begin()->second.are_measurement_commands_sent());
	}
	if (!connected)
	{
		std::cerr << "FAIL at phase 'connect': the client did not connect within 30 s" << std::endl;
		return 1;
	}
	pump(tc, client, 2000);
	if (!check("connect", c->connect))
	{
		return 1;
	}

	tc.update_section_control_enabled(true);
	pump(tc, client, 1000);
	if (!check("enable", c->enable))
	{
		return 1;
	}

	tc.update_section_states(demand);
	pump(tc, client, 1000);
	if (!check("pattern", c->pattern))
	{
		return 1;
	}

	tc.update_section_states(demand);
	pump(tc, client, 1000);
	if (!check("pattern repeated", {}))
	{
		return 1;
	}

	tc.update_section_control_enabled(false);
	pump(tc, client, 1000);
	if (!check("disable", c->disable))
	{
		return 1;
	}

	tc.update_section_states(allOn);
	pump(tc, client, 1000);
	if (!check("demand while manual", {}))
	{
		return 1;
	}

	if (c->sectionControl160)
	{
		tc.update_section_control_enabled(true);
		pump(tc, client, 1000);
		take_commands();
		set_implement_state(BOOM_ELEMENT_NUMBER, static_cast<std::uint16_t>(isobus::DataDescriptionIndex::SectionControlState), 0);
		pump(tc, client, 2000);
		tc.update_section_states(demand);
		pump(tc, client, 1000);
		if (!check("implement reported manual", {}))
		{
			return 1;
		}
	}

	std::cout << "PASS " << c->name << std::endl;
	return 0;
}
