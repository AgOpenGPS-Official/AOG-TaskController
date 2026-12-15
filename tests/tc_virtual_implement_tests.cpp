/**
 * @brief Integration tests for MyTCServer's section control, track control, guidance data and rate channels, driving a stack TaskControllerClient over a virtual CAN bus on a fake clock.
 *
 * Section control: one test per pool shape in CASES, and the track control tests per shape in TRACK_CASES. Rate channels: each test builds its pool (bins, where 158 / 287
 * sit) and plays RateController. Each phase is a separate assertion naming what it checks.
 */

#include "task_controller.hpp"

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/utility/system_timing.hpp"
#include "isobus/utility/time_source.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <map>
#include <memory>
#include <mutex>
#include <ostream>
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

	void PrintTo(const Command &c, std::ostream *os)
	{
		char buffer[64];
		std::snprintf(buffer, sizeof(buffer), "{element %u, DDI %u, value 0x%08X}", c.element, c.ddi, c.value);
		*os << buffer;
	}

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
		// Track control cases only (TRACK_CASES)
		std::map<std::uint16_t, std::int32_t> boomValues; ///< Values the implement reports for boom DDIs from the start
		std::set<Command> negotiation; ///< What the TC writes while negotiating the track control level
		bool negotiated = false; ///< Whether the implement's echo completes the negotiation
	};

	void PrintTo(const PoolCase &c, std::ostream *os)
	{
		*os << c.name;
	}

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
	};

	const std::set<Command> ALL_ON = { { 1, 290, 0x55555555 }, { 1, 289, 1 }, { 1, 291, 0xFFFFFFF5 } };
	const std::set<Command> ALL_OFF = { { 1, 290, 0x00000000 }, { 1, 289, 0 }, { 1, 291, 0xFFFFFFF0 } };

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
		EXPECT_TRUE(ok) << "could not build the pool for " << c.name;
		return pool;
	}

	std::mutex commandsMutex;
	std::set<Command> recorded;
	std::vector<Command> recordedInOrder; // every command, repeats included, for counting
	std::map<std::pair<std::uint16_t, std::uint16_t>, std::int32_t> implementState;
	std::map<std::pair<std::uint16_t, std::uint16_t>, std::int32_t> implementKeeps; // values a command doesn't change

	std::set<Command> take_commands()
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		return std::exchange(recorded, {});
	}

	std::vector<Command> take_commands_in_order()
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		return std::exchange(recordedInOrder, {});
	}

	void set_implement_state(std::uint16_t element, std::uint16_t ddi, std::int32_t value)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		implementState[{ element, ddi }] = value;
	}

	// The implement takes the command but keeps this value (a refusal, or one that doesn't release); -1 ends it.
	void set_implement_keeps(std::uint16_t element, std::uint16_t ddi, std::int32_t value)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		if (value < 0)
		{
			implementKeeps.erase({ element, ddi });
			return;
		}
		implementKeeps[{ element, ddi }] = value;
		implementState[{ element, ddi }] = value;
	}

	bool on_value_command(std::uint16_t element, std::uint16_t ddi, std::int32_t value, void *)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		recorded.insert({ element, ddi, static_cast<std::uint32_t>(value) });
		recordedInOrder.push_back({ element, ddi, static_cast<std::uint32_t>(value) });
		const auto kept = implementKeeps.find({ element, ddi });
		implementState[{ element, ddi }] = (kept == implementKeeps.end()) ? value : kept->second;
		return true;
	}

	// Echoes what the TC set. Otherwise the client's first on-change report of DDI 160 = 0 can arrive after
	// the TC has enabled auto and flip the TC back to manual.
	std::set<std::pair<std::uint16_t, std::uint16_t>> implementSilent; // values the implement doesn't report yet

	void set_implement_silent(std::uint16_t element, std::uint16_t ddi, bool silent)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		if (silent)
		{
			implementSilent.insert({ element, ddi });
		}
		else
		{
			implementSilent.erase({ element, ddi });
		}
	}

	bool on_request_value(std::uint16_t element, std::uint16_t ddi, std::int32_t &value, void *)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		if (implementSilent.count({ element, ddi }) != 0)
		{
			return false; // no reply, and no on-change report
		}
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

// A stack TaskControllerClient on channel 1 talks to MyTCServer on channel 0 through the virtual CAN bus.
class ImplementOnBus : public testing::Test
{
protected:
	void SetUp() override
	{
		{
			std::lock_guard<std::mutex> lock(commandsMutex);
			recorded.clear();
			recordedInOrder.clear();
			implementState.clear();
			implementKeeps.clear();
			implementSilent.clear();
		}
		isobus::SystemTiming::override_time_source(&fakeClock);

		isobus::CANHardwareInterface::set_number_of_can_channels(2);
		isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<isobus::VirtualCANPlugin>("tc_virtual_implement"));
		isobus::CANHardwareInterface::assign_can_channel_frame_handler(1, std::make_shared<isobus::VirtualCANPlugin>("tc_virtual_implement"));
		isobus::CANHardwareInterface::start(false);
		isobus::CANHardwareInterface::get_can_frame_received_event_dispatcher().add_listener([this](const isobus::CANMessageFrame &frame) {
			on_frame(frame);
		});

		isobus::NAME tcNAME(0);
		tcNAME.set_arbitrary_address_capable(true);
		tcNAME.set_industry_group(2);
		tcNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::TaskController));
		tcNAME.set_identity_number(1);

		clientNAME.set_arbitrary_address_capable(true);
		clientNAME.set_industry_group(2);
		clientNAME.set_function_code(static_cast<std::uint8_t>(isobus::NAME::Function::RateControl));
		clientNAME.set_identity_number(2);

		auto &network = isobus::CANNetworkManager::CANNetwork;
		tcCF = network.create_internal_control_function(tcNAME, 0, 0xF7);
		clientCF = network.create_internal_control_function(clientNAME, 1, 0x80);
		const std::vector<isobus::NAMEFilter> tcFilters = {
			{ isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::TaskController) },
			{ isobus::NAME::NAMEParameters::FunctionInstance, 0 },
			{ isobus::NAME::NAMEParameters::IndustryGroup, static_cast<std::uint8_t>(isobus::NAME::IndustryGroup::AgriculturalAndForestryEquipment) },
			{ isobus::NAME::NAMEParameters::DeviceClass, static_cast<std::uint8_t>(isobus::NAME::DeviceClass::NonSpecific) }
		};
		partner = network.create_partnered_control_function(1, tcFilters);
		ASSERT_TRUE(wait_for_addresses(tcCF, clientCF)) << "control functions did not claim an address";

		tc = std::make_unique<MyTCServer>(tcCF);
		tc->initialize();
	}

	// Connects the client with this pool and waits until the TC has read it (sections: what the pool declares).
	void connect(const std::shared_ptr<isobus::DeviceDescriptorObjectPool> &pool, std::uint8_t sections)
	{
		client = std::make_unique<isobus::TaskControllerClient>(partner, clientCF, nullptr);
		client->configure(pool, 1, 64, 0, false, false, false, false, true);
		client->add_request_value_callback(on_request_value, nullptr);
		client->add_value_command_callback(on_value_command, nullptr);
		client->initialize(false);

		bool connected = false;
		for (int i = 0; i < 3000 && !connected; i++)
		{
			pump(10);
			const auto clients = tc->get_clients();
			connected = (1 == clients.size()) && (0 == sections || clients.begin()->second.are_measurement_commands_sent());
		}
		ASSERT_TRUE(connected) << "the client did not connect within 30 s";
		pump(2000);
	}

	void TearDown() override
	{
		if (client)
		{
			client->terminate();
		}
		if (tc)
		{
			tc->terminate();
		}
		client.reset();
		tc.reset();
		auto &network = isobus::CANNetworkManager::CANNetwork;
		if (partner)
		{
			network.deactivate_control_function(partner);
		}
		if (clientCF)
		{
			network.deactivate_control_function(clientCF);
		}
		if (tcCF)
		{
			network.deactivate_control_function(tcCF);
		}
		isobus::CANHardwareInterface::stop();
	}

	virtual void pump(std::uint32_t ms)
	{
		::pump(*tc, *client, ms);
	}

	// An implement stops all its measurements when the TC Status task totals active bit changes;
	// the stack's client does not, so this follows the frames the TC puts on the bus.
	void on_frame(const isobus::CANMessageFrame &frame)
	{
		constexpr std::uint8_t PF_PROCESS_DATA = 0xCB;
		constexpr std::uint8_t TC_ADDRESS = 0xF7;
		constexpr std::uint8_t COMMAND_TC_STATUS = 0x0E;
		if (1 != frame.channel || !frame.isExtendedFrame || 8 != frame.dataLength || PF_PROCESS_DATA != ((frame.identifier >> 16) & 0xFF) || TC_ADDRESS != (frame.identifier & 0xFF))
		{
			return;
		}
		const auto command = static_cast<std::uint8_t>(frame.data[0] & 0x0F);
		std::lock_guard<std::mutex> lock(commandsMutex);
		if (COMMAND_TC_STATUS == command)
		{
			const bool active = 0 != (frame.data[4] & 0x01);
			if (active != totalsActiveSeen)
			{
				totalsActiveSeen = active;
				runningMeasurements.clear();
			}
		}
		else if (command >= 4 && command <= 8)
		{
			std::array<std::uint8_t, 8> bytes{};
			std::copy(std::begin(frame.data), std::end(frame.data), bytes.begin());
			runningMeasurements.insert(bytes);
		}
	}

	std::set<std::array<std::uint8_t, 8>> running_measurements()
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		return runningMeasurements;
	}

	bool totals_active_seen()
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		return totalsActiveSeen;
	}

	std::set<std::array<std::uint8_t, 8>> runningMeasurements;
	bool totalsActiveSeen = false;
	isobus::NAME clientNAME{ 0 };
	std::shared_ptr<isobus::InternalControlFunction> tcCF;
	std::shared_ptr<isobus::InternalControlFunction> clientCF;
	std::shared_ptr<isobus::PartneredControlFunction> partner;
	std::unique_ptr<MyTCServer> tc;
	std::unique_ptr<isobus::TaskControllerClient> client;
};

// Section control, one parameterized case per pool shape in CASES.
class VirtualImplement : public ImplementOnBus
  , public testing::WithParamInterface<PoolCase>
{
protected:
	void SetUp() override
	{
		ImplementOnBus::SetUp();
		if (HasFatalFailure())
		{
			return;
		}
		{
			// Values the implement reports for boom DDIs from the start
			std::lock_guard<std::mutex> lock(commandsMutex);
			for (const auto &[ddi, value] : GetParam().boomValues)
			{
				implementState[{ BOOM_ELEMENT_NUMBER, ddi }] = value;
			}
		}
		connect(build_pool(GetParam(), clientNAME), GetParam().sections);
	}

	// Activates the stored pool and checks it came out with the case's section count.
	void expect_sections_after_activation(const std::shared_ptr<isobus::ControlFunction> &partnerCF, const char *phase)
	{
		isobus::TaskControllerServer::ObjectPoolActivationError activationError;
		isobus::TaskControllerServer::ObjectPoolErrorCodes poolError;
		std::uint16_t parentObject = 0;
		std::uint16_t faultyObject = 0;
		ASSERT_TRUE(tc->activate_object_pool(partnerCF, activationError, poolError, parentObject, faultyObject)) << phase << ": the pool did not activate";
		EXPECT_EQ(GetParam().sections, tc->get_clients().at(partnerCF).get_number_of_sections()) << phase;
	}
};

namespace
{
	// Every other section on.
	std::vector<bool> alternating_demand()
	{
		std::vector<bool> demand(64);
		for (std::size_t i = 0; i < demand.size(); i += 2)
		{
			demand[i] = true;
		}
		return demand;
	}
} // namespace

TEST_P(VirtualImplement, ConnectingSendsNoCommands)
{
	EXPECT_EQ(std::set<Command>{}, take_commands());
}

TEST_P(VirtualImplement, SectionControlFollowsAutoModeAndDemand)
{
	const auto &c = GetParam();
	auto demand = alternating_demand();
	std::vector<bool> allOn(64, true);
	take_commands();

	tc->update_section_control_enabled(true);
	pump(1000);
	EXPECT_EQ(c.enable, take_commands()) << "enable";

	tc->update_section_states(demand);
	pump(1000);
	EXPECT_EQ(c.pattern, take_commands()) << "pattern";

	tc->update_section_states(demand);
	pump(1000);
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "repeated pattern";

	tc->update_section_control_enabled(false);
	pump(1000);
	EXPECT_EQ(c.disable, take_commands()) << "disable";

	tc->update_section_states(allOn);
	pump(1000);
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "demand while manual";
}

TEST_P(VirtualImplement, ImplementReportingManualStopsCommands)
{
	const auto &c = GetParam();
	if (std::find(c.boomSettable.begin(), c.boomSettable.end(), 160) == c.boomSettable.end())
	{
		GTEST_SKIP() << "the pool has no settable DDI 160";
	}
	auto demand = alternating_demand();

	tc->update_section_control_enabled(true);
	pump(1000);
	take_commands();
	set_implement_state(BOOM_ELEMENT_NUMBER, 160, 0);
	pump(2000);
	tc->update_section_states(demand);
	pump(1000);
	EXPECT_EQ(std::set<Command>{}, take_commands());
}

TEST_P(VirtualImplement, FieldOpenAndCloseKeepTheMeasurements)
{
	const auto measurements = running_measurements();
	EXPECT_EQ(0 == GetParam().sections, measurements.empty());

	for (const bool active : { true, false })
	{
		const char *label = active ? "field open" : "field closed";
		tc->set_task_totals_active(active);
		pump(1000);
		EXPECT_EQ(active, totals_active_seen()) << label;
		EXPECT_EQ(measurements, running_measurements()) << label;
	}
}

// The stack client never re-uploads after a server-side timeout, so the hooks are called the way the stack server would.
// The stale pool has one more section: the parser keeps the first object with a given ID, so a
// leftover chunk would show up as that extra section.
TEST_P(VirtualImplement, ReuploadAfterTimeoutDropsTheStalePool)
{
	const auto partnerCF = tc->get_clients().begin()->first;
	PoolCase before = GetParam();
	before.sections++;
	std::vector<std::uint8_t> stalePool;
	std::vector<std::uint8_t> newPool;
	build_pool(before, clientNAME)->generate_binary_object_pool(stalePool);
	build_pool(GetParam(), clientNAME)->generate_binary_object_pool(newPool);

	tc->store_device_descriptor_object_pool(partnerCF, stalePool, false);
	tc->on_client_timeout(partnerCF);
	tc->store_device_descriptor_object_pool(partnerCF, newPool, false);
	expect_sections_after_activation(partnerCF, "re-upload after timeout");
}

TEST_P(VirtualImplement, UploadOverTheSizeCapIsRefused)
{
	const auto partnerCF = tc->get_clients().begin()->first;
	PoolCase before = GetParam();
	before.sections++;
	std::vector<std::uint8_t> stalePool;
	std::vector<std::uint8_t> newPool;
	build_pool(before, clientNAME)->generate_binary_object_pool(stalePool);
	build_pool(GetParam(), clientNAME)->generate_binary_object_pool(newPool);

	EXPECT_FALSE(tc->get_is_enough_memory_available(MyTCServer::MAX_POOL_BYTES + 1));
	EXPECT_TRUE(tc->get_is_enough_memory_available(static_cast<std::uint32_t>(newPool.size())));
	EXPECT_TRUE(tc->store_device_descriptor_object_pool(partnerCF, stalePool, false));
	const std::vector<std::uint8_t> overCap(MyTCServer::MAX_POOL_BYTES - stalePool.size() + 1);
	EXPECT_FALSE(tc->store_device_descriptor_object_pool(partnerCF, overCap, false)) << "a chunk that crosses the cap is refused";

	tc->store_device_descriptor_object_pool(partnerCF, newPool, false);
	expect_sections_after_activation(partnerCF, "upload after a refused one");
}

INSTANTIATE_TEST_SUITE_P(PoolShapes, VirtualImplement, testing::ValuesIn(CASES), [](const testing::TestParamInfo<PoolCase> &info) {
	return std::string(info.param.name);
});

namespace
{
	// DDI 505 (supported levels, a bitmask the implement reports), 506 (the level the TC writes, an enum the
	// implement echoes) and 515 (track control state the TC writes). The stack client reports 505 once the TC
	// subscribes, because it differs from the 0 it starts from; a 505 of 0 is never reported.
	const PoolCase TRACK_CASES[] = {
		{ .name = "level_1",
		  .sections = 4,
		  .boomSettable = { 290, 506, 515 },
		  .boomReadOnly = { 505 },
		  .boomValues = { { 505, 1 } },
		  .negotiation = { { 1, 506, 1 } },
		  .negotiated = true },
		{ .name = "levels_1_2_3",
		  .sections = 4,
		  .boomSettable = { 290, 506, 515 },
		  .boomReadOnly = { 505 },
		  .boomValues = { { 505, 7 } },
		  .negotiation = { { 1, 506, 1 } },
		  .negotiated = true },
		{ .name = "level_2_only",
		  .sections = 4,
		  .boomSettable = { 290, 506, 515 },
		  .boomReadOnly = { 505 },
		  .boomValues = { { 505, 2 } },
		  .negotiation = { { 1, 506, 0 } } },
		{ .name = "no_sections_level_1",
		  .sections = 0,
		  .boomSettable = { 506, 515 },
		  .boomReadOnly = { 505 },
		  .boomValues = { { 505, 1 } },
		  .negotiation = { { 1, 506, 1 } },
		  .negotiated = true },
		{ .name = "no_levels_reported", .sections = 4, .boomSettable = { 290, 506, 515 }, .boomReadOnly = { 505 } },
		{ .name = "no_ddi_506",
		  .sections = 4,
		  .boomSettable = { 290, 515 },
		  .boomReadOnly = { 505 },
		  .boomValues = { { 505, 1 } } },
	};
} // namespace

// Track control level negotiation (DDI 505/506) and track control state (DDI 515), on pools that declare them.
class TrackControl : public VirtualImplement
{
};

// The commands to one DDI
static std::set<Command> only_ddi(const std::set<Command> &commands, std::uint16_t ddi)
{
	std::set<Command> result;
	for (const auto &command : commands)
	{
		if (ddi == command.ddi)
		{
			result.insert(command);
		}
	}
	return result;
}

// Only Level 1 is implemented, so the TC asks for it whenever the implement supports it, and writes 0
// ("no common level") when it does not.
// The state goes out when the negotiation completes: off here, as section control on connect is off.
TEST_P(TrackControl, ConnectNegotiatesTheTrackControlLevel)
{
	const auto &c = GetParam();
	const auto commands = take_commands();
	std::set<Command> withoutState;
	for (const auto &command : commands)
	{
		if (515 != command.ddi)
		{
			withoutState.insert(command);
		}
	}
	EXPECT_EQ(c.negotiation, withoutState);
	const std::set<Command> stateOff = c.negotiated ? std::set<Command>{ { 1, 515, 0 } } : std::set<Command>{};
	EXPECT_EQ(stateOff, only_ddi(commands, 515));
	EXPECT_EQ(c.negotiated, tc->get_clients().begin()->second.is_track_negotiation_complete());
}

// DDI 515 follows DDI 160: AOG's Auto drives both, but only clients that negotiated a level get DDI 515.
TEST_P(TrackControl, TrackControlStateFollowsAutoOnlyAfterNegotiation)
{
	const auto &c = GetParam();
	const auto on = c.negotiated ? std::set<Command>{ { 1, 515, 1 } } : std::set<Command>{};
	const auto off = c.negotiated ? std::set<Command>{ { 1, 515, 0 } } : std::set<Command>{};
	take_commands();

	tc->update_section_control_enabled(true);
	pump(1000);
	EXPECT_EQ(on, only_ddi(take_commands(), 515)) << "enable";

	tc->update_section_control_enabled(false);
	pump(1000);
	EXPECT_EQ(off, only_ddi(take_commands(), 515)) << "disable";
}

// Auto can be on before the implement agrees on a level (section control on connect, a field opened): the TC
// writes DDI 515 when the echo completes the negotiation, so one press of AOG's SC button is never needed.
// It also covers DDI 505 changing while connected: the TC answers each change with a new DDI 506.
TEST_P(TrackControl, NegotiationCompletingWhileAutoIsOnWritesTheState)
{
	const auto &c = GetParam();
	if ((0 == c.boomValues.count(505)) || (0 == std::count(c.boomSettable.begin(), c.boomSettable.end(), 506)))
	{
		GTEST_SKIP() << "no level is negotiated with this implement";
	}
	take_commands();

	// Level 2 only: no common level
	set_implement_state(BOOM_ELEMENT_NUMBER, 505, 2);
	pump(1000);
	const auto dropped = c.negotiated ? std::set<Command>{ { 1, 506, 0 } } : std::set<Command>{};
	EXPECT_EQ(dropped, take_commands()) << "Level 1 withdrawn";
	EXPECT_FALSE(tc->get_clients().begin()->second.is_track_negotiation_complete());

	tc->update_section_control_enabled(true);
	pump(1000);
	EXPECT_EQ(std::set<Command>{}, only_ddi(take_commands(), 515)) << "Auto on without a common level";

	set_implement_state(BOOM_ELEMENT_NUMBER, 505, 1);
	pump(1000);
	const auto commands = take_commands();
	EXPECT_EQ((std::set<Command>{ { 1, 506, 1 } }), only_ddi(commands, 506)) << "Level 1 reported later";
	EXPECT_EQ((std::set<Command>{ { 1, 515, 1 } }), only_ddi(commands, 515)) << "the echo completes the negotiation while Auto is on";
	EXPECT_TRUE(tc->get_clients().begin()->second.is_track_negotiation_complete());
}

// Level 1 goes away, Auto is turned off meanwhile, and Level 1 comes back: the implement may still hold
// 515 = 1 from before, so the completed negotiation writes the off state.
TEST_P(TrackControl, LevelReturningAfterAutoWentOffWritesOff)
{
	const auto &c = GetParam();
	if (!c.negotiated)
	{
		GTEST_SKIP() << "no level is negotiated with this implement";
	}
	tc->update_section_control_enabled(true);
	pump(1000);
	take_commands();

	set_implement_state(BOOM_ELEMENT_NUMBER, 505, 2);
	pump(1000);
	tc->update_section_control_enabled(false);
	pump(1000);
	EXPECT_EQ(std::set<Command>{}, only_ddi(take_commands(), 515)) << "no common level while Auto goes off";

	set_implement_state(BOOM_ELEMENT_NUMBER, 505, 1);
	pump(1000);
	EXPECT_EQ((std::set<Command>{ { 1, 515, 0 } }), only_ddi(take_commands(), 515));
}

// AOG's Auto is on already, but section control on connect is off: an implement that connects now gets no
// DDI 160, so it must not get 515 = 1 either.
class TrackControlAutoOnBeforeConnect : public ImplementOnBus
  , public testing::WithParamInterface<PoolCase>
{
protected:
	void SetUp() override
	{
		ImplementOnBus::SetUp();
		if (HasFatalFailure())
		{
			return;
		}
		tc->update_section_control_enabled(true);
		{
			std::lock_guard<std::mutex> lock(commandsMutex);
			for (const auto &[ddi, value] : GetParam().boomValues)
			{
				implementState[{ BOOM_ELEMENT_NUMBER, ddi }] = value;
			}
		}
		connect(build_pool(GetParam(), clientNAME), GetParam().sections);
	}
};

TEST_P(TrackControlAutoOnBeforeConnect, SettingOffKeepsTrackControlOff)
{
	const auto &c = GetParam();
	const auto commands = take_commands();
	const std::set<Command> stateOff = c.negotiated ? std::set<Command>{ { 1, 515, 0 } } : std::set<Command>{};
	EXPECT_EQ(stateOff, only_ddi(commands, 515));
	EXPECT_EQ(std::set<Command>{}, only_ddi(commands, 160));
}

// A DDI 505 change that gives the same answer is not answered again.
TEST_P(TrackControl, LevelIsNotWrittenAgainForTheSameAnswer)
{
	const auto &c = GetParam();
	if (0 == c.boomValues.count(505))
	{
		GTEST_SKIP() << "the implement reports no levels";
	}
	take_commands();
	const bool level1 = (0 != (c.boomValues.at(505) & 1));
	set_implement_state(BOOM_ELEMENT_NUMBER, 505, level1 ? (c.boomValues.at(505) == 1 ? 3 : 1) : 6);
	pump(1000);
	EXPECT_EQ(std::set<Command>{}, take_commands());
}

// While the TC is quiet nothing goes to implements (#105); track control state included
TEST_P(TrackControl, NothingIsSentWhileQuiet)
{
	take_commands();
	tc->set_quiet(true);
	tc->update_section_control_enabled(true);
	pump(1000);

	EXPECT_EQ(std::set<Command>{}, take_commands());
}

// DDI 505 is subscribed to like the section feedback, so it is sent again after the task totals active bit changes.
TEST_P(TrackControl, FieldOpenAndCloseKeepTheTrackControlMeasurements)
{
	const auto measurements = running_measurements();
	ASSERT_TRUE(std::any_of(measurements.begin(), measurements.end(), [](const auto &bytes) { return 0xF9 == bytes[2] && 0x01 == bytes[3]; })) << "DDI 505 is subscribed to";

	for (const bool active : { true, false })
	{
		const char *label = active ? "field open" : "field closed";
		tc->set_task_totals_active(active);
		pump(1000);
		EXPECT_EQ(active, totals_active_seen()) << label;
		EXPECT_EQ(measurements, running_measurements()) << label;
	}
}

// A late main loop: the bit changed, but the stack has not sent the status yet when the TC runs again 400 ms later.
TEST_P(TrackControl, LateLoopSendsTheMeasurementsAfterTheStatus)
{
	const auto measurements = running_measurements();
	ASSERT_FALSE(measurements.empty());

	tc->set_task_totals_active(true);
	tc->request_measurement_commands();
	for (int i = 0; i < 40; i++)
	{
		step();
	}
	pump(1000);
	EXPECT_TRUE(totals_active_seen());
	EXPECT_EQ(measurements, running_measurements());
}

INSTANTIATE_TEST_SUITE_P(TrackShapes, TrackControl, testing::ValuesIn(TRACK_CASES), [](const testing::TestParamInfo<PoolCase> &info) {
	return std::string(info.param.name);
});

namespace
{
	// A pool that declares the guidance DDIs (507-513) settable on the boom, which the TC writes to.
	const PoolCase GUIDANCE_CASES[] = {
		{ .name = "condensed_4_guidance", .sections = 4, .boomSettable = { 290, 507, 508, 509, 510, 511, 512, 513 } },
	};

	GuidanceTrackContext valid_track()
	{
		GuidanceTrackContext ctx;
		ctx.guidanceReferenceLineId = 0x00030002;
		ctx.actualTrackNumber = 5;
		ctx.trackNumberRight = 6;
		ctx.trackNumberLeft = 4;
		ctx.swathWidthMm = 3000;
		ctx.valid = true;
		return ctx;
	}

	// The commands by DDI. DDI 507 is the TC's own sequence number, so only its presence is checked.
	std::map<std::uint16_t, std::uint32_t> by_ddi(const std::set<Command> &commands)
	{
		std::map<std::uint16_t, std::uint32_t> result;
		for (const auto &command : commands)
		{
			EXPECT_EQ(BOOM_ELEMENT_NUMBER, command.element) << "DDI " << command.ddi;
			result[command.ddi] = (507 == command.ddi) ? 0 : command.value;
		}
		return result;
	}
} // namespace

// Guidance track data (DDI 507-513) from MyTCServer::send_guidance_track_data().
class GuidanceData : public VirtualImplement
{
};

TEST_P(GuidanceData, ValidTrackIsSentToTheImplement)
{
	take_commands();
	tc->send_guidance_track_data(valid_track(), -250);
	pump(500);

	const std::map<std::uint16_t, std::uint32_t> expected = {
		{ 507, 0 }, { 508, 0x00030002 }, { 509, 5 }, { 510, 6 }, { 511, 4 }, { 512, 3000 }, { 513, static_cast<std::uint32_t>(-250) }
	};
	EXPECT_EQ(expected, by_ddi(take_commands()));
}

TEST_P(GuidanceData, NoLineDeviationSkipsDdi513)
{
	take_commands();
	tc->send_guidance_track_data(valid_track(), std::nullopt);
	pump(500);

	EXPECT_EQ(0u, by_ddi(take_commands()).count(513));
}

TEST_P(GuidanceData, InvalidTrackSendsNothing)
{
	take_commands();
	tc->send_guidance_track_data(GuidanceTrackContext{}, -250);
	pump(500);

	EXPECT_EQ(std::set<Command>{}, take_commands());
}

// While the TC is quiet nothing goes to implements (#105); guidance data included
TEST_P(GuidanceData, NothingIsSentWhileQuiet)
{
	take_commands();
	tc->set_quiet(true);
	tc->send_guidance_track_data(valid_track(), -250);
	pump(500);
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "quiet";

	tc->set_quiet(false);
	tc->send_guidance_track_data(valid_track(), -250);
	pump(500);
	EXPECT_FALSE(take_commands().empty()) << "after the quiet period";
}

INSTANTIATE_TEST_SUITE_P(GuidanceShapes, GuidanceData, testing::ValuesIn(GUIDANCE_CASES), [](const testing::TestParamInfo<PoolCase> &info) {
	return std::string(info.param.name);
});

// ---- Rate channels: RateController's setpoints, DDI 158 / 287 and the elements' states ----

namespace
{
	struct Bin
	{
		std::uint16_t ddi; ///< Settable rate DDI: 1, 6 or 11 (one per bin: a channel matches the one element of its type)
		bool own158 = false; ///< DDI 158 on the bin itself
		bool own287 = false; ///< DDI 287 on the bin itself
		std::int32_t defaultRate = -1; ///< Default rate (DDI 3 / 8 / 13), -1 = none
		bool liveDefault = false; ///< The default as process data the TC requests (else a DDOP property)
		std::uint16_t totalDdi = 0; ///< With an actual rate (DDI + 1) and this total, both reported on change; 0 = neither
	};

	struct RateShape
	{
		std::vector<Bin> bins;
		bool boom158 = false; ///< One 158 on the boom, above every bin without its own
		bool boom287 = false; ///< One 287 on the boom, above every bin without its own
		std::int32_t deviceMassDefault = -1; ///< A mass default rate (DDI 8) as process data on the device element (number 0), -1 = none
	};

	constexpr std::uint16_t RATE_SECTION_NUMBER = 2;
	constexpr std::uint16_t FIRST_BIN_NUMBER = 10; // bin i is element 10 + i
	constexpr std::uint16_t BIN_ID = 20;
	constexpr std::uint16_t DDI_RX_STATE = 158;
	constexpr std::uint16_t DDI_RX_SOURCE = 287;

	// Device > boom (element 1, maybe 158 / 287) > one section (rate elements are read once a pool has sections) and the bins.
	std::shared_ptr<isobus::DeviceDescriptorObjectPool> build_rate_pool(const RateShape &shape, const isobus::NAME &clientName)
	{
		auto pool = std::make_shared<isobus::DeviceDescriptorObjectPool>(3);
		const std::array<std::uint8_t, 7> localization = { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF };
		bool ok = pool->add_device("Rate implement", "1.0", "1", "TEST2", localization, {}, clientName.get_full_name());
		ok = ok && pool->add_device_element("Device", 0, 0, Element::Type::Device, DEVICE_ELEMENT_ID);
		ok = ok && pool->add_device_element("Boom", BOOM_ELEMENT_NUMBER, DEVICE_ELEMENT_ID, Element::Type::Function, BOOM_ID);
		ok = ok && pool->add_device_element("Section", RATE_SECTION_NUMBER, BOOM_ID, Element::Type::Section, SECTION_ID);

		std::uint16_t nextId = PROCESS_DATA_ID;
		auto add_process_data = [&](std::uint16_t ddi, std::uint16_t parentId) {
			const std::uint16_t id = nextId++;
			ok = ok && pool->add_device_process_data("PD", ddi, isobus::NULL_OBJECT_ID, static_cast<std::uint8_t>(Properties::Settable), static_cast<std::uint8_t>(Trigger::OnChange), id);
			std::static_pointer_cast<Element>(pool->get_object_by_id(parentId))->add_reference_to_child_object(id);
		};

		if (shape.boom158)
		{
			add_process_data(DDI_RX_STATE, BOOM_ID);
		}
		if (shape.boom287)
		{
			add_process_data(DDI_RX_SOURCE, BOOM_ID);
		}
		if (shape.deviceMassDefault >= 0)
		{
			add_process_data(8, DEVICE_ELEMENT_ID);
			set_implement_state(0, 8, shape.deviceMassDefault);
		}
		for (std::size_t i = 0; i < shape.bins.size(); i++)
		{
			const Bin &bin = shape.bins[i];
			const auto id = static_cast<std::uint16_t>(BIN_ID + i);
			const std::string name = "Bin " + std::to_string(i + 1);
			ok = ok && pool->add_device_element(name, static_cast<std::uint16_t>(FIRST_BIN_NUMBER + i), BOOM_ID, Element::Type::Bin, id);
			add_process_data(bin.ddi, id);
			if (bin.own158)
			{
				add_process_data(DDI_RX_STATE, id);
			}
			if (bin.own287)
			{
				add_process_data(DDI_RX_SOURCE, id);
			}
			if (bin.totalDdi != 0)
			{
				add_process_data(static_cast<std::uint16_t>(bin.ddi + 1), id);
				add_process_data(bin.totalDdi, id);
			}
			if (bin.defaultRate >= 0 && bin.liveDefault)
			{
				add_process_data(static_cast<std::uint16_t>(bin.ddi + 2), id);
				set_implement_state(static_cast<std::uint16_t>(FIRST_BIN_NUMBER + i), static_cast<std::uint16_t>(bin.ddi + 2), bin.defaultRate);
			}
			else if (bin.defaultRate >= 0)
			{
				const std::uint16_t propertyId = nextId++;
				ok = ok && pool->add_device_property("Default", bin.defaultRate, static_cast<std::uint16_t>(bin.ddi + 2), isobus::NULL_OBJECT_ID, propertyId);
				std::static_pointer_cast<Element>(pool->get_object_by_id(id))->add_reference_to_child_object(propertyId);
			}
		}
		EXPECT_TRUE(ok) << "could not build the rate pool";
		return pool;
	}

	std::uint16_t bin(std::size_t index)
	{
		return static_cast<std::uint16_t>(FIRST_BIN_NUMBER + index - 1); // bin(1) = element 10
	}

	std::size_t count(const std::vector<Command> &commands, std::uint16_t element, std::uint16_t ddi, std::int32_t value)
	{
		return static_cast<std::size_t>(std::count(commands.begin(), commands.end(), Command{ element, ddi, static_cast<std::uint32_t>(value) }));
	}

	std::size_t count_to(const std::vector<Command> &commands, std::uint16_t element, std::uint16_t ddi)
	{
		return static_cast<std::size_t>(std::count_if(commands.begin(), commands.end(), [&](const Command &c) {
			return c.element == element && c.ddi == ddi;
		}));
	}

	std::size_t count_containing(const std::vector<std::string> &texts, const std::string &part)
	{
		return static_cast<std::size_t>(std::count_if(texts.begin(), texts.end(), [&](const std::string &text) {
			return text.find(part) != std::string::npos;
		}));
	}
} // namespace

// RateController's side is played by the test: what it last sent per channel is repeated every second, as RC does.
class RateImplement : public ImplementOnBus
{
protected:
	struct RcChannel
	{
		std::uint16_t ddi = 0;
		std::int32_t value = 0;
		std::int32_t rx = -1; ///< -1 VR on (setpoints), 0 VR off, 2 OffMap: repeated as RC does
		bool silent = true; ///< Nothing for the channel: not used yet, or RC lost
	};

	// Connects an implement of this shape and gives bin i channel i (bin i's DDI), as RC's channel info.
	void start(const RateShape &shape)
	{
		connect(build_rate_pool(shape, clientNAME), 1);
		if (HasFatalFailure())
		{
			return;
		}
		ASSERT_EQ(shape.bins.size(), rate_elements().size()) << "the TC should list one rate element per bin";
		for (std::size_t i = 0; i < shape.bins.size(); i++)
		{
			const auto channel = static_cast<std::uint8_t>(i + 1);
			tc->update_rate_channel_info(channel, shape.bins[i].ddi, "Product " + std::to_string(channel));
			rc[channel].ddi = shape.bins[i].ddi;
		}
		pump(500);
		take_commands_in_order();
		tc->take_rate_alerts();
	}

	void set_rate(std::uint8_t channel, std::int32_t value)
	{
		rc[channel].value = value;
		rc[channel].rx = -1;
		rc[channel].silent = false;
		tc->update_rate_setpoint(channel, rc[channel].ddi, value);
	}

	void vr_off(std::uint8_t channel)
	{
		rc[channel].rx = 0;
		rc[channel].silent = false;
		tc->update_rate_rx_request(channel, 0);
	}

	void off_map(std::uint8_t channel)
	{
		rc[channel].rx = 2;
		rc[channel].silent = false;
		tc->update_rate_rx_request(channel, 2);
	}

	void set_quiet(bool isQuiet)
	{
		quiet = isQuiet;
		tc->set_quiet(isQuiet);
	}

	void pump(std::uint32_t ms) override
	{
		for (std::uint32_t i = 0; i < ms / 10; i++)
		{
			step();
			tc->request_measurement_commands();
			tc->update();
			if (!quiet)
			{
				tc->update_rate_setpoints(); // as the app's main loop: not while the TC is quiet
			}
			client->update();
			sinceRepeatMs += 10;
			if (sinceRepeatMs >= 1000)
			{
				sinceRepeatMs = 0;
				for (const auto &[channel, sent] : rc)
				{
					if (sent.silent || sent.ddi == 0)
					{
						continue;
					}
					if (sent.rx < 0)
					{
						tc->update_rate_setpoint(channel, sent.ddi, sent.value);
					}
					else
					{
						tc->update_rate_rx_request(channel, sent.rx);
					}
				}
			}
		}
	}

	std::vector<RateElement> rate_elements()
	{
		const auto clients = tc->get_clients();
		return clients.empty() ? std::vector<RateElement>{} : clients.begin()->second.get_rate_elements();
	}

	RxState state_of(std::uint16_t elementNumber)
	{
		for (const auto &element : rate_elements())
		{
			if (element.elementNumber == elementNumber)
			{
				return element.rxState;
			}
		}
		ADD_FAILURE() << "no rate element " << elementNumber;
		return RxState::Off;
	}

	RateChannelActuals actuals(std::uint8_t channel)
	{
		for (const auto &actual : tc->get_rate_channel_actuals())
		{
			if (actual.channel == channel)
			{
				return actual;
			}
		}
		return RateChannelActuals{};
	}

	// Lets the frames already on the bus (a setpoint resent on the last tick) arrive, then forgets them.
	void settle()
	{
		pump(30);
		take_commands_in_order();
	}

	// Both channels on RC's rate, their 158 confirmed.
	void both_active()
	{
		set_rate(1, 1000);
		set_rate(2, 500);
		pump(4000);
		ASSERT_EQ(RxState::Active, state_of(bin(1)));
		ASSERT_EQ(RxState::Active, state_of(bin(2)));
	}

	std::map<std::uint8_t, RcChannel> rc;
	std::uint32_t sinceRepeatMs = 0;
	bool quiet = false;
};

namespace
{
	// Bin 1 mass (DDI 6, default 800), bin 2 volume (DDI 1, default 300), one 158 and one 287 on the boom.
	RateShape shared_boom()
	{
		return { .bins = { { .ddi = 6, .defaultRate = 800 }, { .ddi = 1, .defaultRate = 300 } }, .boom158 = true, .boom287 = true };
	}
} // namespace

TEST_F(RateImplement, SharedBoom158BothActiveSendsOneCommand)
{
	start(shared_boom());
	set_rate(1, 1000);
	set_rate(2, 500);
	EXPECT_NE(0, actuals(1).states & RateChannelState::Confirming) << "158 waits for its answer";
	pump(4000);

	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE)) << "one 158 command for both bins";
	EXPECT_EQ(1u, count(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 1));
	EXPECT_EQ(1u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_SOURCE)) << "one 287 command for both bins";
	EXPECT_EQ(1u, count(commands, BOOM_ELEMENT_NUMBER, DDI_RX_SOURCE, 1));
	EXPECT_LE(1u, count(commands, bin(1), 6, 1000));
	EXPECT_LE(1u, count(commands, bin(2), 1, 500));
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(RxState::Active, state_of(bin(2)));
	EXPECT_EQ(0, actuals(1).states & RateChannelState::Confirming) << "confirmed";
}

// Under 158 = 1 the implement has no TC setpoint for a bin RC hasn't started, so it gets its default
// (else nothing: it holds its rate), never 0.
TEST_F(RateImplement, SharedBoom158BinNotStartedIsBlockedAtItsDefault)
{
	RateShape shape = shared_boom();
	shape.bins.push_back({ .ddi = 11 }); // bin 3: no default
	start(shape);

	set_rate(1, 1000);
	pump(3000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(RxState::Blocked, state_of(bin(2)));
	EXPECT_EQ(RxState::Blocked, state_of(bin(3)));
	EXPECT_EQ(1u, count(commands, bin(2), 1, 300)) << "its default rate, once";
	EXPECT_EQ(0u, count_to(commands, bin(3), 11)) << "no default: nothing";
	EXPECT_NE(0, actuals(3).states & RateChannelState::HeldRate);

	set_rate(2, 500);
	pump(500);
	EXPECT_EQ(RxState::Active, state_of(bin(2))) << "its product starts: active at once, the shared 158 is on";
}

TEST_F(RateImplement, SharedBoom158OneBinOffTheMapKeeps158On)
{
	start(shared_boom());
	both_active();
	settle();

	off_map(2);
	pump(4000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(RxState::Default, state_of(bin(2)));
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_LE(1u, count(commands, bin(2), 1, 300)) << "bin 2 gets its default rate";
	EXPECT_EQ(0u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE)) << "158 stays 1";
	EXPECT_EQ(0u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_SOURCE)) << "the shared 287 stays 1 while bin 1 is on RC's rate";
}

TEST_F(RateImplement, SharedBoom158OneBinVrOffIsBlockedAtItsDefault)
{
	start(shared_boom());
	both_active();
	settle();

	vr_off(2);
	pump(4000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(RxState::Blocked, state_of(bin(2)));
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(1u, count(commands, bin(2), 1, 300)) << "its default rate, once";
	EXPECT_EQ(0u, count(commands, bin(2), 1, 0)) << "never 0";
	EXPECT_EQ(0u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE)) << "158 stays 1 for bin 1";
	EXPECT_NE(0, actuals(2).states & RateChannelState::Blocked);
	EXPECT_EQ(0, actuals(2).states & RateChannelState::HeldRate) << "it has a default";
	EXPECT_EQ(0, actuals(1).states & RateChannelState::Blocked);

	set_rate(2, 600);
	pump(500);
	EXPECT_EQ(RxState::Active, state_of(bin(2))) << "VR on again: active at once, the shared 158 is on";
}

TEST_F(RateImplement, SharedBoom158BinLeavingItsChannelHoldsTheLastRate)
{
	RateShape shape = shared_boom();
	shape.bins[1].defaultRate = -1;
	start(shape);
	both_active();
	settle();

	tc->update_rate_channel_info(2, 0, "");
	rc[2].ddi = 0;
	pump(3000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(RxState::Blocked, state_of(bin(2)));
	EXPECT_EQ(0u, count_to(commands, bin(2), 1)) << "no default: nothing sent, the last rate holds";
	EXPECT_EQ(0u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE));
	const auto elements = rate_elements();
	const auto it = std::find_if(elements.begin(), elements.end(), [](const RateElement &e) { return e.elementNumber == bin(2); });
	ASSERT_NE(elements.end(), it);
	EXPECT_TRUE(it->heldRate);
}

TEST_F(RateImplement, SharedBoom158BothOutSendsOneOff)
{
	start(shared_boom());
	both_active();
	settle();

	vr_off(1);
	vr_off(2);
	pump(4000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 0)) << "one 158 = 0 for both";
	EXPECT_EQ(RxState::Off, state_of(bin(1)));
	EXPECT_EQ(RxState::Off, state_of(bin(2)));
	EXPECT_EQ(0u, count(commands, bin(1), 6, 0)) << "no 0 setpoint";
	EXPECT_EQ(0u, count(commands, bin(2), 1, 0)) << "no 0 setpoint";
	EXPECT_EQ(0, actuals(1).states & (RateChannelState::Blocked | RateChannelState::Confirming));
}

TEST_F(RateImplement, SharedBoom158RefusedMakesEveryBinRefusedWithOneAlert)
{
	start(shared_boom());
	set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 0);
	set_rate(1, 1000);
	set_rate(2, 500);
	pump(5000);

	EXPECT_EQ(RxState::Refused, state_of(bin(1)));
	EXPECT_EQ(RxState::Refused, state_of(bin(2)));
	const auto alerts = tc->take_rate_alerts();
	EXPECT_EQ(1u, count_containing(alerts, "prescription control")) << "one alert for the shared 158";
	EXPECT_EQ(1u, count_containing(alerts, "Bin 1, Bin 2")) << "naming both bins";

	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 1)) << "a refusal is an answer: not resent";
	EXPECT_EQ(0, actuals(1).flags & 0x20) << "not \"no reply\"";
}

// A bin blocked under a 158 = 1 that is refused isn't blocked any more: the implement is at 0, so it has its own rate.
TEST_F(RateImplement, SharedBoom158RefusedTakesABlockedBinOff)
{
	start(shared_boom());
	set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 0);
	set_rate(1, 1000);
	pump(5000);

	EXPECT_EQ(RxState::Refused, state_of(bin(1)));
	EXPECT_EQ(RxState::Off, state_of(bin(2))) << "not blocked by a 158 the implement refused";
	EXPECT_EQ(0, actuals(2).states & (RateChannelState::Blocked | RateChannelState::HeldRate));
	EXPECT_EQ(1u, count_containing(tc->take_rate_alerts(), "Bin 1")) << "the alert names only the bin that wanted RC's rate";
}

TEST_F(RateImplement, SharedBoom158NoReplyTakesABlockedBinOff)
{
	RateShape shape = shared_boom();
	shape.bins[1].defaultRate = -1; // bin 2 blocked holds the last rate
	start(shape);
	set_implement_silent(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, true);
	set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 0); // the command is taken but nothing is reported
	set_rate(1, 1000);
	pump(1000);
	ASSERT_EQ(RxState::Blocked, state_of(bin(2))) << "blocked while 158 = 1 waits for its answer";

	pump(8000);
	EXPECT_EQ(RxState::Refused, state_of(bin(1)));
	EXPECT_EQ(RxState::Off, state_of(bin(2))) << "not blocked by a 158 that never answered";
	EXPECT_EQ(0, actuals(2).states & (RateChannelState::Blocked | RateChannelState::HeldRate));
}

TEST_F(RateImplement, SharedBoom158TurnedOffOnTheImplementRefusesEveryBin)
{
	start(shared_boom());
	both_active();
	tc->take_rate_alerts();

	set_implement_state(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 0);
	pump(2000);
	EXPECT_EQ(RxState::Refused, state_of(bin(1)));
	EXPECT_EQ(RxState::Refused, state_of(bin(2)));
	EXPECT_EQ(1u, count_containing(tc->take_rate_alerts(), "turned prescription control off"));
}

TEST_F(RateImplement, SharedBoom158NotReleasedKeepsTheDefaults)
{
	start(shared_boom());
	both_active();
	settle();
	tc->take_rate_alerts();

	set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 1);
	vr_off(1);
	vr_off(2);
	pump(4000);
	EXPECT_EQ(RxState::NotReleased, state_of(bin(1)));
	EXPECT_EQ(RxState::NotReleased, state_of(bin(2)));
	EXPECT_NE(0, actuals(1).states & RateChannelState::NotReleased);
	EXPECT_EQ(0, actuals(1).flags & 0x20) << "an answer, not \"no reply\"";
	EXPECT_EQ(1u, count_containing(tc->take_rate_alerts(), "keeps prescription control"));
	auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 0)) << "the OFF isn't resent";
	EXPECT_EQ(0u, count(commands, bin(1), 6, 0));
	EXPECT_EQ(0u, count(commands, bin(2), 1, 0));

	set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, -1);
	set_implement_state(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 0);
	pump(2000);
	EXPECT_EQ(RxState::Off, state_of(bin(1))) << "released later";
	EXPECT_EQ(RxState::Off, state_of(bin(2)));
}

TEST_F(RateImplement, ThreeBinsOnOne158)
{
	RateShape shape = shared_boom();
	shape.bins.push_back({ .ddi = 11, .defaultRate = 50 });
	start(shape);
	set_rate(1, 1000);
	set_rate(2, 500);
	set_rate(3, 70);
	pump(4000);
	EXPECT_EQ(RxState::Active, state_of(bin(3)));
	auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE));

	vr_off(1);
	vr_off(2);
	pump(3000);
	EXPECT_EQ(RxState::Blocked, state_of(bin(1)));
	EXPECT_EQ(RxState::Blocked, state_of(bin(2)));
	EXPECT_EQ(RxState::Active, state_of(bin(3)));
	commands = take_commands_in_order();
	EXPECT_EQ(0u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE)) << "bin 3 still holds the 158";

	vr_off(3);
	pump(3000);
	commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 0));
	EXPECT_EQ(RxState::Off, state_of(bin(1)));
	EXPECT_EQ(RxState::Off, state_of(bin(2)));
	EXPECT_EQ(RxState::Off, state_of(bin(3)));
}

TEST_F(RateImplement, SeparateOwn158AreIndependent)
{
	start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true } } });
	both_active();
	settle();

	vr_off(2);
	pump(4000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(2), DDI_RX_STATE, 0));
	EXPECT_EQ(0u, count_to(commands, bin(1), DDI_RX_STATE));
	EXPECT_EQ(RxState::Off, state_of(bin(2)));
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(0, actuals(2).states & RateChannelState::Blocked);
}

// A refusal stays until RateController asks again (158 = 1 on 0xF2, once); then 158 = 1 goes out again.
TEST_F(RateImplement, AskAgainAfterARefusalStartsAgain)
{
	start({ .bins = { { .ddi = 6, .own158 = true, .own287 = true } } });
	set_implement_keeps(bin(1), DDI_RX_STATE, 0);
	set_rate(1, 1000);
	pump(4000);
	ASSERT_EQ(RxState::Refused, state_of(bin(1)));
	settle();

	pump(3000);
	auto commands = take_commands_in_order();
	EXPECT_EQ(0u, count_to(commands, bin(1), DDI_RX_STATE)) << "not asked again on its own";
	EXPECT_EQ(0u, count_to(commands, bin(1), 6)) << "no setpoint while refused";

	set_implement_keeps(bin(1), DDI_RX_STATE, -1); // the operator allows it now
	tc->update_rate_rx_request(1, 1); // "Ask again"
	pump(4000);
	commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 1)) << "asked again, once";
	EXPECT_LE(1u, count(commands, bin(1), 6, 1000)) << "RC's rate again";
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
}

// Off the map: 287 = 2 and the default rate, 158 stays 1. Back on the map: 287 = 1 and RC's rate, no new 158.
TEST_F(RateImplement, BackOnTheMapAfterOffMap)
{
	start({ .bins = { { .ddi = 6, .own158 = true, .own287 = true, .defaultRate = 800 } } });
	set_rate(1, 1000);
	pump(4000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));
	settle();

	off_map(1);
	pump(3000);
	auto commands = take_commands_in_order();
	EXPECT_EQ(RxState::Default, state_of(bin(1)));
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_SOURCE, 2));
	EXPECT_LE(1u, count(commands, bin(1), 6, 800)) << "its default rate";
	EXPECT_EQ(0u, count(commands, bin(1), 6, 1000)) << "not the last zone rate";
	EXPECT_EQ(0u, count_to(commands, bin(1), DDI_RX_STATE)) << "158 stays 1";

	set_rate(1, 1200);
	pump(3000);
	commands = take_commands_in_order();
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_SOURCE, 1));
	EXPECT_LE(1u, count(commands, bin(1), 6, 1200)) << "RC's rate again";
	EXPECT_EQ(0u, count_to(commands, bin(1), DDI_RX_STATE)) << "no new 158: it never went off";
}

// RC lost with 158 and a default: the default with 287 = 2, 158 stays 1, never 0; RC's return resumes its rate.
TEST_F(RateImplement, RcLostWith158AndADefaultUsesTheDefault)
{
	start({ .bins = { { .ddi = 6, .own158 = true, .own287 = true, .defaultRate = 800 } } });
	set_rate(1, 1000);
	pump(4000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));
	settle();
	tc->take_rate_alerts();

	rc[1].silent = true;
	pump(5000);
	auto commands = take_commands_in_order();
	EXPECT_EQ(RxState::Fallback, state_of(bin(1)));
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_SOURCE, 2));
	EXPECT_LE(1u, count(commands, bin(1), 6, 800)) << "its default rate";
	EXPECT_EQ(0u, count(commands, bin(1), 6, 0)) << "never 0";
	EXPECT_EQ(0u, count_to(commands, bin(1), DDI_RX_STATE)) << "158 stays 1";
	EXPECT_EQ(1u, count_containing(tc->take_rate_alerts(), "RC lost"));
	EXPECT_EQ(0, actuals(1).states & RateChannelState::No158LastRate);

	set_rate(1, 1000);
	pump(3000);
	commands = take_commands_in_order();
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_SOURCE, 1));
	EXPECT_LE(1u, count(commands, bin(1), 6, 1000)) << "RC's rate again";
}

TEST_F(RateImplement, Shared287WithSeparate158)
{
	start({ .bins = { { .ddi = 6, .own158 = true, .defaultRate = 800 }, { .ddi = 1, .own158 = true, .defaultRate = 300 } }, .boom287 = true });
	set_rate(1, 1000);
	set_rate(2, 500);
	pump(4000);
	auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, BOOM_ELEMENT_NUMBER, DDI_RX_SOURCE, 1)) << "one 287 for both";
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 1));
	EXPECT_EQ(1u, count(commands, bin(2), DDI_RX_STATE, 1));

	off_map(2);
	pump(3000);
	commands = take_commands_in_order();
	EXPECT_EQ(0u, count_to(commands, BOOM_ELEMENT_NUMBER, DDI_RX_SOURCE)) << "287 stays 1 while bin 1 is on RC's rate";
	EXPECT_EQ(0u, count_to(commands, bin(2), DDI_RX_STATE)) << "bin 2's 158 stays 1";
	EXPECT_LE(1u, count(commands, bin(2), 1, 300));

	off_map(1);
	pump(3000);
	commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, BOOM_ELEMENT_NUMBER, DDI_RX_SOURCE, 2)) << "287 = 2 once both are on their default";
}

TEST_F(RateImplement, No158HandedBackGetsNoZero)
{
	start({ .bins = { { .ddi = 6, .defaultRate = 800 }, { .ddi = 1 } } });
	both_active();
	settle();
	tc->take_rate_alerts();

	vr_off(1);
	vr_off(2);
	pump(4000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(1), 6, 800)) << "its default rate, once";
	EXPECT_EQ(0u, count(commands, bin(1), 6, 0));
	EXPECT_EQ(0u, count_to(commands, bin(2), 1)) << "no default: nothing, it keeps the last rate";
	const auto alerts = tc->take_rate_alerts();
	EXPECT_EQ(1u, count_containing(alerts, "keeps the last rate")) << "one alert, bin 2 only";
	EXPECT_EQ(1u, count_containing(alerts, "Bin 2"));
	EXPECT_NE(0, actuals(2).states & RateChannelState::No158LastRate);
	EXPECT_EQ(0, actuals(1).states & RateChannelState::No158LastRate);

	set_rate(2, 400);
	pump(500);
	EXPECT_EQ(RxState::Active, state_of(bin(2)));
	EXPECT_EQ(0, actuals(2).states & RateChannelState::No158LastRate) << "cleared on RC's rate again";
}

TEST_F(RateImplement, No158LeavingItsChannelGetsNoZero)
{
	start({ .bins = { { .ddi = 6 }, { .ddi = 1 } } });
	both_active();
	settle();

	tc->update_rate_channel_info(2, 0, "");
	rc[2].ddi = 0;
	pump(2000);
	EXPECT_EQ(0u, count_to(take_commands_in_order(), bin(2), 1));
	EXPECT_EQ(1u, count_containing(tc->take_rate_alerts(), "keeps the last rate"));
}

TEST_F(RateImplement, No158RcLostGetsNoZero)
{
	start({ .bins = { { .ddi = 6 }, { .ddi = 1 } } });
	both_active();
	settle();

	tc->update_rate_setpoint(2, rc[2].ddi, rc[2].value); // RC's last message: RATE_TIMEOUT_MS starts here, whatever the repeat phase
	rc[2].silent = true;
	pump(2500);
	EXPECT_NE(RxState::Fallback, state_of(bin(2))) << "RC's last rate is resent until RATE_TIMEOUT_MS";
	pump(1000);
	ASSERT_EQ(RxState::Fallback, state_of(bin(2)));
	const auto commands = take_commands_in_order();
	EXPECT_EQ(0u, count(commands, bin(2), 1, 0)) << "no 0 when RC is lost";
	settle();
	pump(3000);
	EXPECT_EQ(0u, count_to(take_commands_in_order(), bin(2), 1)) << "nothing after it: the implement keeps the last rate";
	EXPECT_NE(0, actuals(2).states & RateChannelState::No158LastRate);
}

TEST_F(RateImplement, ChannelDdiChangeHandsBackWithoutZero)
{
	start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true } } });
	both_active();
	settle();

	tc->update_rate_setpoint(1, 1, 700); // RC's product 1 changes to a volume rate before its channel info says so
	rc[1].ddi = 1;
	rc[1].value = 700;
	pump(3000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 0)) << "handed back as when it leaves its channel";
	EXPECT_EQ(0u, count(commands, bin(1), 6, 0)) << "no 0 setpoint";
	EXPECT_EQ(RxState::Off, state_of(bin(1)));
}

TEST_F(RateImplement, QuietPeriodSendsNothing)
{
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	set_quiet(true);
	set_rate(1, 1000);
	pump(2500);
	EXPECT_EQ(std::vector<Command>{}, take_commands_in_order()) << "nothing to the implement while quiet";
	EXPECT_NE(RxState::Fallback, state_of(bin(1)));

	set_quiet(false);
	pump(2500);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 1)) << "RC's next repeat starts it";
	EXPECT_LE(1u, count(commands, bin(1), 6, 1000));
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
}

// The default (process data) arrives after the element was handed back for want of one.
TEST_F(RateImplement, DefaultArrivingOffTheMapIsApplied)
{
	set_implement_silent(bin(1), 8, true);
	start({ .bins = { { .ddi = 6, .own158 = true, .defaultRate = 800, .liveDefault = true } } });
	set_rate(1, 1000);
	pump(3000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));

	off_map(1);
	pump(3000);
	EXPECT_EQ(RxState::Off, state_of(bin(1))) << "no default known yet: handed back";
	settle();

	set_implement_silent(bin(1), 8, false); // the implement reports its default now
	pump(3000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(RxState::Default, state_of(bin(1)));
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 1)) << "158 = 1 again, on its default";
	EXPECT_EQ(1u, count(commands, bin(1), 6, 800));
}

TEST_F(RateImplement, DefaultArrivingAfterRcLostIsApplied)
{
	set_implement_silent(bin(1), 8, true);
	start({ .bins = { { .ddi = 6, .defaultRate = 800, .liveDefault = true } } });
	set_rate(1, 1000);
	pump(2000);
	rc[1].silent = true;
	pump(4000);
	ASSERT_EQ(RxState::Fallback, state_of(bin(1)));
	EXPECT_NE(0, actuals(1).states & RateChannelState::No158LastRate);
	settle();

	set_implement_silent(bin(1), 8, false);
	pump(2000);
	EXPECT_EQ(1u, count(take_commands_in_order(), bin(1), 6, 800)) << "its default, once";
	EXPECT_EQ(0, actuals(1).states & RateChannelState::No158LastRate) << "on its default, not the last rate";
}

// An actual and a total reported on change only stay valid while the value doesn't change.
TEST_F(RateImplement, OnChangeActualsStayValid)
{
	set_implement_state(bin(1), 7, 950);
	set_implement_state(bin(1), 352, 123456);
	start({ .bins = { { .ddi = 6, .totalDdi = 352 } } });
	set_rate(1, 1000);
	pump(1000);
	set_implement_state(bin(1), 7, 960); // a change, so the implement reports it
	set_implement_state(bin(1), 352, 123500);
	pump(500);

	pump(6000); // steady: nothing reported for longer than RATE_ACTUAL_FRESH_MS
	const auto actual = actuals(1);
	EXPECT_NE(0, actual.flags & 0x01) << "rate still valid";
	EXPECT_EQ(960, actual.rate);
	EXPECT_NE(0, actual.flags & 0x02) << "total still valid";
	EXPECT_EQ(123500, actual.total);
}

// An AOG user without RateController gets no rate subscriptions and no rate messages; they start once RC is heard.
TEST_F(RateImplement, NothingForRatesUntilRcIsHeard)
{
	set_implement_state(bin(1), 7, 950);
	connect(build_rate_pool({ .bins = { { .ddi = 6, .totalDdi = 352 } } }, clientNAME), 1);
	ASSERT_FALSE(HasFatalFailure());
	auto actualSeen = [this]() {
		const auto elements = rate_elements();
		return !elements.empty() && elements.front().actualMs != 0;
	};
	set_implement_state(bin(1), 7, 960); // a change: reported only if subscribed
	pump(3000);
	EXPECT_FALSE(actualSeen()) << "no subscription without RC";
	EXPECT_EQ(0u, count_containing(tc->take_rate_messages(), "no RC product")) << "no message without RC";

	tc->update_rate_channel_info(1, 1, "Liquid"); // RC has only a volume product: the mass bin has no product
	pump(1000);
	EXPECT_EQ(0u, count_containing(tc->take_rate_messages(), "no RC product")) << "not before RC's channels are all known";
	set_implement_state(bin(1), 7, 970);
	pump(2500);
	EXPECT_TRUE(actualSeen()) << "subscribed once RC is heard";
	EXPECT_EQ(1u, count_containing(tc->take_rate_messages(), "no RC product")) << "reported once";
	pump(3000);
	EXPECT_EQ(0u, count_containing(tc->take_rate_messages(), "no RC product")) << "not repeated";
}

// A default rate on element 0 (the device element) is used (element 0 is not "none").
TEST_F(RateImplement, DefaultOnElementZeroIsUsed)
{
	start({ .bins = { { .ddi = 6, .own158 = true } }, .deviceMassDefault = 700 });
	set_rate(1, 1000);
	pump(3000);
	settle();

	off_map(1);
	pump(3000);
	EXPECT_EQ(RxState::Default, state_of(bin(1))) << "its default is known";
	EXPECT_EQ(1u, count(take_commands_in_order(), bin(1), 6, 700));
}

TEST_F(RateImplement, FieldOpenAndCloseKeepTheRateMeasurements)
{
	start({ .bins = { { .ddi = 6, .own158 = true, .totalDdi = 352 } } });
	ASSERT_FALSE(HasFatalFailure());
	set_rate(1, 1000);
	pump(4000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));
	const auto measurements = running_measurements();
	EXPECT_FALSE(measurements.empty());

	for (const bool active : { true, false })
	{
		const char *label = active ? "field open" : "field closed";
		tc->set_task_totals_active(active);
		pump(1000);
		EXPECT_EQ(active, totals_active_seen()) << label;
		EXPECT_EQ(measurements, running_measurements()) << label;
		EXPECT_EQ(RxState::Active, state_of(bin(1))) << label;
	}
}

// All-off and the developer-mode demand on the 18-section condensed pool.
class SectionOverrides : public VirtualImplement
{
protected:
	void enable_auto()
	{
		tc->update_section_control_enabled(true);
		pump(1000);
		take_commands();
	}

	void demand_all_on()
	{
		std::vector<bool> allOn(64, true);
		tc->update_section_states(allOn);
		pump(100);
	}
};

TEST_P(SectionOverrides, DeveloperDemandDrivesTheSections)
{
	std::vector<bool> demand(64, false);
	tc->update_section_states(demand);
	tc->update_section_control_enabled(true);
	pump(100);
	const std::set<Command> entering = take_commands();
	EXPECT_TRUE(entering.contains({ 1, 160, 1 })) << "entering: auto";
	EXPECT_TRUE(entering.contains({ 1, 290, 0x00000000 })) << "entering: all off";

	demand[2] = true;
	tc->update_section_states(demand);
	pump(100);
	EXPECT_EQ((std::set<Command>{ { 1, 290, 0x00000010 }, { 1, 289, 1 } }), take_commands()) << "tap section 3";

	demand.assign(64, false);
	tc->update_section_states(demand);
	tc->update_section_control_enabled(false);
	pump(100);
	const std::set<Command> leaving = take_commands();
	EXPECT_TRUE(leaving.contains({ 1, 290, 0x00000000 })) << "leaving: all off";
	EXPECT_TRUE(leaving.contains({ 1, 160, 0 })) << "leaving: manual";
}

TEST_P(SectionOverrides, AllOffTurnsEverySectionOff)
{
	enable_auto();

	demand_all_on();
	EXPECT_EQ(ALL_ON, take_commands()) << "demand all on";

	tc->turn_all_sections_off();
	pump(100);
	EXPECT_EQ(ALL_OFF, take_commands()) << "all off";
}

TEST_P(SectionOverrides, DemandAfterAllOffTurnsSectionsOnAgain)
{
	enable_auto();
	demand_all_on();
	tc->turn_all_sections_off();
	pump(100);
	take_commands();

	demand_all_on();
	EXPECT_EQ(ALL_ON, take_commands()) << "demand all on again";
}

TEST_P(SectionOverrides, AllOffWhileManualSendsNothing)
{
	enable_auto();
	tc->update_section_control_enabled(false);
	pump(100);
	take_commands();

	tc->turn_all_sections_off();
	pump(100);
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "all off while manual";
}

TEST_P(SectionOverrides, ShortDemandTurnsTheMissingSectionsOff)
{
	enable_auto();

	std::vector<bool> demand = { true, true, true };
	tc->update_section_states(demand);
	pump(100);
	EXPECT_EQ((std::set<Command>{ { 1, 290, 0x00000015 }, { 1, 289, 1 } }), take_commands()) << "sections 1 to 3 on";

	demand = { true };
	tc->update_section_states(demand);
	pump(100);
	EXPECT_EQ((std::set<Command>{ { 1, 290, 0x00000001 } }), take_commands()) << "sections missing from a shorter demand go off";
}

INSTANTIATE_TEST_SUITE_P(Condensed18, SectionOverrides, testing::Values(CASES[0]), [](const testing::TestParamInfo<PoolCase> &info) {
	return std::string(info.param.name);
});

INSTANTIATE_TEST_SUITE_P(TrackShapes, TrackControlAutoOnBeforeConnect, testing::ValuesIn(TRACK_CASES), [](const testing::TestParamInfo<PoolCase> &info) {
	return std::string(info.param.name);
});
