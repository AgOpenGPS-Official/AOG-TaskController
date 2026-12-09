/**
 * @brief Integration tests for MyTCServer's section control, driving a stack TaskControllerClient over a virtual CAN bus on a fake clock.
 *
 * Takes a case name from CASES. Returns 0 when every check passes, 1 otherwise.
 */

#include "task_controller.hpp"

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/utility/system_timing.hpp"
#include "isobus/utility/time_source.hpp"

#include <algorithm>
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

	void force_off_scenario(MyTCServer &tc, isobus::TaskControllerClient &client);
	void all_off_scenario(MyTCServer &tc, isobus::TaskControllerClient &client);
	void short_demand_scenario(MyTCServer &tc, isobus::TaskControllerClient &client);

	struct PoolCase
	{
		const char *name;
		std::uint8_t sections;
		std::vector<std::uint16_t> boomSettable;
		std::vector<std::uint16_t> boomReadOnly;
		std::uint16_t perSection = 0;
		std::set<Command> enable;
		std::set<Command> pattern;
		std::set<Command> disable;
		void (*scenario)(MyTCServer &, isobus::TaskControllerClient &) = nullptr;
	};

	// Condensed work state values hold 2 bits per section, section 1 in the lowest bits: 0 off, 1 on, 3 not installed.
	const PoolCase CASES[] = {
		{ .name = "condensed_18",
		  .sections = 18,
		  .boomSettable = { 160, 289, 290, 291 },
		  .enable = { { 1, 160, 1 }, { 1, 290, 0x00000000 }, { 1, 289, 0 }, { 1, 291, 0xFFFFFFF0 } },
		  .pattern = { { 1, 290, 0x11111111 }, { 1, 289, 1 }, { 1, 291, 0xFFFFFFF1 } },
		  .disable = { { 1, 160, 0 } } },
		{ .name = "condensed_no_289_no_160",
		  .sections = 4,
		  .boomSettable = { 290 },
		  .enable = { { 1, 290, 0xFFFFFF00 } },
		  .pattern = { { 1, 290, 0xFFFFFF11 } } },
		{ .name = "legacy_161",
		  .sections = 6,
		  .boomSettable = { 160, 161 },
		  .enable = { { 1, 160, 1 }, { 1, 161, 0xFFFFF000 } },
		  .pattern = { { 1, 161, 0xFFFFF111 } },
		  .disable = { { 1, 160, 0 } } },
		{ .name = "legacy_161_not_settable",
		  .sections = 6,
		  .boomSettable = { 160 },
		  .boomReadOnly = { 161 },
		  .enable = { { 1, 160, 1 } },
		  .disable = { { 1, 160, 0 } } },
		{ .name = "per_element_141",
		  .sections = 3,
		  .boomSettable = { 160, 289 },
		  .perSection = 141,
		  .enable = { { 1, 160, 1 }, { 2, 141, 0 }, { 3, 141, 0 }, { 4, 141, 0 }, { 1, 289, 0 } },
		  .pattern = { { 2, 141, 1 }, { 3, 141, 0 }, { 4, 141, 1 }, { 1, 289, 1 } },
		  .disable = { { 1, 160, 0 } } },
		{ .name = "no_sections", .sections = 0, .boomSettable = { 160, 289 } },
		{ .name = "force_off", .sections = 18, .boomSettable = { 160, 289, 290, 291 }, .scenario = force_off_scenario },
		{ .name = "all_off", .sections = 18, .boomSettable = { 160, 289, 290, 291 }, .scenario = all_off_scenario },
		{ .name = "short_demand", .sections = 18, .boomSettable = { 160, 289, 290, 291 }, .scenario = short_demand_scenario },
	};

	constexpr std::uint16_t DEVICE_ELEMENT_ID = 1;
	constexpr std::uint16_t BOOM_ID = 2;
	constexpr std::uint16_t SECTION_ID = 10;
	constexpr std::uint16_t PROCESS_DATA_ID = 1000;
	constexpr std::uint8_t BOOM_ELEMENT_NUMBER = 1;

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

		for (const auto ddi : c.boomSettable)
		{
			add_process_data(ddi, true, BOOM_ID);
		}
		for (const auto ddi : c.boomReadOnly)
		{
			add_process_data(ddi, false, BOOM_ID);
		}
		if (0 != c.perSection)
		{
			for (std::uint8_t i = 0; i < c.sections; i++)
			{
				add_process_data(c.perSection, true, SECTION_ID + i);
			}
		}
		if (!ok)
		{
			std::cerr << "Could not build the pool for " << c.name << std::endl;
			std::exit(1);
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
		const auto it = implementState.find({ element, ddi });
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

	int failures = 0;

	void check(const char *phase, const std::set<Command> &expected)
	{
		const auto got = take_commands();
		if (got != expected)
		{
			std::cerr << "FAIL at phase '" << phase << "'\n  expected: " << format(expected) << "\n  got:      " << format(got) << std::endl;
			++failures;
		}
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

	int report_result(const char *name)
	{
		if (0 != failures)
		{
			std::cerr << failures << " phase(s) failed" << std::endl;
			return 1;
		}
		std::cout << "PASS " << name << std::endl;
		return 0;
	}

	const std::set<Command> ALL_ON = { { 1, 290, 0x55555555 }, { 1, 289, 1 }, { 1, 291, 0xFFFFFFF5 } };
	const std::set<Command> ALL_OFF = { { 1, 290, 0x00000000 }, { 1, 289, 0 }, { 1, 291, 0xFFFFFFF0 } };

	void demand_all_on(MyTCServer &tc, isobus::TaskControllerClient &client)
	{
		std::vector<bool> allOn(64, true);
		tc.update_section_states(allOn);
		pump(tc, client, 100);
	}

	void force_off_scenario(MyTCServer &tc, isobus::TaskControllerClient &client)
	{
		tc.update_section_control_enabled(true);
		pump(tc, client, 1000);
		take_commands();

		demand_all_on(tc, client);
		check("demand all on", ALL_ON);

		tc.toggle_section_forced_off(2);
		pump(tc, client, 100);
		check("section 3 forced off", { { 1, 290, 0x55555545 } });

		demand_all_on(tc, client);
		check("demand again with section 3 forced off", {});

		tc.toggle_section_forced_off(2);
		pump(tc, client, 100);
		check("section 3 released", { { 1, 290, 0x55555555 } });

		pump(tc, client, 2100);
		take_commands();
		tc.toggle_section_forced_off(5);
		pump(tc, client, 100);
		check("stale demand turns everything off", ALL_OFF);
		tc.toggle_section_forced_off(5);
		pump(tc, client, 100);
		check("release with stale demand", {});

		tc.toggle_section_forced_off(2);
		demand_all_on(tc, client);
		take_commands();
		tc.update_section_control_enabled(false);
		pump(tc, client, 100);
		take_commands();
		tc.update_section_control_enabled(true);
		pump(tc, client, 100);
		check("re-enable with section 3 forced off", { { 1, 160, 1 }, { 1, 290, 0x55555545 }, { 1, 289, 1 }, { 1, 291, 0xFFFFFFF5 } });

		if (0x4 != tc.get_forced_off_sections())
		{
			std::cerr << "FAIL at phase 'forced-off mask': got 0x" << std::hex << tc.get_forced_off_sections() << std::dec << std::endl;
			++failures;
		}
	}

	void all_off_scenario(MyTCServer &tc, isobus::TaskControllerClient &client)
	{
		tc.update_section_control_enabled(true);
		pump(tc, client, 1000);
		take_commands();

		demand_all_on(tc, client);
		check("demand all on", ALL_ON);

		tc.turn_all_sections_off();
		pump(tc, client, 100);
		check("all off", ALL_OFF);

		demand_all_on(tc, client);
		check("demand all on again", ALL_ON);

		tc.update_section_control_enabled(false);
		pump(tc, client, 100);
		take_commands();
		tc.turn_all_sections_off();
		pump(tc, client, 100);
		check("all off while manual", {});
	}

	void short_demand_scenario(MyTCServer &tc, isobus::TaskControllerClient &client)
	{
		tc.update_section_control_enabled(true);
		pump(tc, client, 1000);
		take_commands();

		std::vector<bool> demand = { true, true, true };
		tc.update_section_states(demand);
		pump(tc, client, 100);
		check("sections 1 to 3 on", { { 1, 290, 0x00000015 }, { 1, 289, 1 } });

		demand = { true };
		tc.update_section_states(demand);
		pump(tc, client, 100);
		check("sections missing from a shorter demand go off", { { 1, 290, 0x00000001 } });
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
		return 1;
	}

	isobus::SystemTiming::override_time_source(&fakeClock);

	isobus::CANHardwareInterface::set_number_of_can_channels(2);
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<isobus::VirtualCANPlugin>("tc_virtual_implement"));
	isobus::CANHardwareInterface::assign_can_channel_frame_handler(1, std::make_shared<isobus::VirtualCANPlugin>("tc_virtual_implement"));
	isobus::CANHardwareInterface::start(false);

	isobus::NAME tcNAME(0);
	tcNAME.set_arbitrary_address_capable(true);
	tcNAME.set_industry_group(2);
	tcNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
	tcNAME.set_identity_number(1);

	isobus::NAME clientNAME(0);
	clientNAME.set_arbitrary_address_capable(true);
	clientNAME.set_industry_group(2);
	clientNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::RateControl));
	clientNAME.set_identity_number(2);

	auto &network = isobus::CANNetworkManager::CANNetwork;
	const auto tcCF = network.create_internal_control_function(tcNAME, 0, 0xF7);
	const auto clientCF = network.create_internal_control_function(clientNAME, 1, 0x80);
	const std::vector<isobus::NAMEFilter> tcFilters = {
		{ isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController) },
		{ isobus::NAME::NAMEParameters::FunctionInstance, 0 },
		{ isobus::NAME::NAMEParameters::IndustryGroup, static_cast<std::uint8_t>(isobus::NAME::IndustryGroup::AgriculturalAndForestryEquipment) },
		{ isobus::NAME::NAMEParameters::DeviceClass, static_cast<std::uint8_t>(isobus::NAME::DeviceClass::NonSpecific) }
	};
	const auto partner = network.create_partnered_control_function(1, tcFilters);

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
	check("connect", {});

	if (nullptr != c->scenario)
	{
		c->scenario(tc, client);
		return report_result(c->name);
	}

	tc.update_section_control_enabled(true);
	pump(tc, client, 1000);
	check("enable", c->enable);

	tc.update_section_states(demand);
	pump(tc, client, 1000);
	check("pattern", c->pattern);

	tc.update_section_states(demand);
	pump(tc, client, 1000);
	check("pattern repeated", {});

	tc.update_section_control_enabled(false);
	pump(tc, client, 1000);
	check("disable", c->disable);

	tc.update_section_states(allOn);
	pump(tc, client, 1000);
	check("demand while manual", {});

	if (std::find(c->boomSettable.begin(), c->boomSettable.end(), 160) != c->boomSettable.end())
	{
		tc.update_section_control_enabled(true);
		pump(tc, client, 1000);
		take_commands();
		set_implement_state(BOOM_ELEMENT_NUMBER, 160, 0);
		pump(tc, client, 2000);
		tc.update_section_states(demand);
		pump(tc, client, 1000);
		check("implement reported manual", {});
	}

	// The stack client never re-uploads after a server-side timeout, so the hooks are called the way the stack server would.
	// The stale pool has one more section: the parser keeps the first object with a given ID, so a
	// leftover chunk would show up as that extra section.
	const auto partnerCF = tc.get_clients().begin()->first;
	PoolCase before = *c;
	before.sections++;
	std::vector<std::uint8_t> stalePool;
	std::vector<std::uint8_t> newPool;
	build_pool(before, clientNAME)->generate_binary_object_pool(stalePool);
	build_pool(*c, clientNAME)->generate_binary_object_pool(newPool);
	auto expect_sections_after_activation = [&](const char *phase) {
		isobus::TaskControllerServer::ObjectPoolActivationError activationError;
		isobus::TaskControllerServer::ObjectPoolErrorCodes poolError;
		std::uint16_t parentObject = 0;
		std::uint16_t faultyObject = 0;
		const bool activated = tc.activate_object_pool(partnerCF, activationError, poolError, parentObject, faultyObject);
		const auto sections = activated ? tc.get_clients().at(partnerCF).get_number_of_sections() : -1;
		if (sections != c->sections)
		{
			std::cerr << "FAIL at phase '" << phase << "': expected " << int(c->sections) << " sections, got " << sections << std::endl;
			++failures;
		}
	};

	tc.store_device_descriptor_object_pool(partnerCF, stalePool, false);
	tc.on_client_timeout(partnerCF);
	tc.store_device_descriptor_object_pool(partnerCF, newPool, false);
	expect_sections_after_activation("re-upload after timeout");

	const std::vector<std::uint8_t> overCap(MyTCServer::MAX_POOL_BYTES - stalePool.size() + 1);
	if (tc.get_is_enough_memory_available(MyTCServer::MAX_POOL_BYTES + 1) ||
	    !tc.get_is_enough_memory_available(static_cast<std::uint32_t>(newPool.size())) ||
	    !tc.store_device_descriptor_object_pool(partnerCF, stalePool, false) ||
	    tc.store_device_descriptor_object_pool(partnerCF, overCap, false))
	{
		std::cerr << "FAIL at phase 'upload over the cap': it was not refused" << std::endl;
		++failures;
	}
	tc.store_device_descriptor_object_pool(partnerCF, newPool, false);
	expect_sections_after_activation("upload after a refused one");

	return report_result(c->name);
}
