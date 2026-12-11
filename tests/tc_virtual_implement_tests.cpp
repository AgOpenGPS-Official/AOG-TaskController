/**
 * @brief Integration tests for MyTCServer's section control, track control and guidance data, driving a stack TaskControllerClient over a virtual CAN bus on a fake clock.
 *
 * One test per pool shape in CASES, and the track control tests per shape in TRACK_CASES; each phase is a separate assertion naming what it checks.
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
class VirtualImplement : public testing::TestWithParam<PoolCase>
{
protected:
	void SetUp() override
	{
		{
			std::lock_guard<std::mutex> lock(commandsMutex);
			recorded.clear();
			implementState.clear();
			for (const auto &[ddi, value] : GetParam().boomValues)
			{
				implementState[{ BOOM_ELEMENT_NUMBER, ddi }] = value;
			}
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

		client = std::make_unique<isobus::TaskControllerClient>(partner, clientCF, nullptr);
		client->configure(build_pool(GetParam(), clientNAME), 1, 64, 0, false, false, false, false, true);
		client->add_request_value_callback(on_request_value, nullptr);
		client->add_value_command_callback(on_value_command, nullptr);
		client->initialize(false);

		bool connected = false;
		for (int i = 0; i < 3000 && !connected; i++)
		{
			pump(10);
			const auto clients = tc->get_clients();
			connected = (1 == clients.size()) && (0 == GetParam().sections || clients.begin()->second.are_measurement_commands_sent());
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

	void pump(std::uint32_t ms)
	{
		::pump(*tc, *client, ms);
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

	isobus::NAME clientNAME{ 0 };
	std::shared_ptr<isobus::InternalControlFunction> tcCF;
	std::shared_ptr<isobus::InternalControlFunction> clientCF;
	std::shared_ptr<isobus::PartneredControlFunction> partner;
	std::unique_ptr<MyTCServer> tc;
	std::unique_ptr<isobus::TaskControllerClient> client;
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

// Only Level 1 is implemented, so the TC asks for it whenever the implement supports it, and writes 0
// ("no common level") when it does not.
TEST_P(TrackControl, ConnectNegotiatesTheTrackControlLevel)
{
	const auto &c = GetParam();
	EXPECT_EQ(c.negotiation, take_commands());
	EXPECT_EQ(c.negotiated, tc->get_clients().begin()->second.is_track_negotiation_complete());
}

TEST_P(TrackControl, TrackControlStateFollowsAutoOnlyAfterNegotiation)
{
	const auto &c = GetParam();
	const auto on = c.negotiated ? std::set<Command>{ { 1, 515, 1 } } : std::set<Command>{};
	const auto off = c.negotiated ? std::set<Command>{ { 1, 515, 0 } } : std::set<Command>{};
	take_commands();

	tc->update_track_control_enabled(true);
	pump(1000);
	EXPECT_EQ(on, take_commands()) << "enable";

	tc->update_track_control_enabled(false);
	pump(1000);
	EXPECT_EQ(off, take_commands()) << "disable";
}

TEST_P(TrackControl, SectionControlDoesNotWriteTrackControlState)
{
	take_commands();
	tc->update_section_control_enabled(true);
	pump(1000);

	for (const auto &command : take_commands())
	{
		EXPECT_NE(515, command.ddi) << "section control wrote DDI 515";
	}
}

// The TC only renegotiates when the client reconnects, so a level written once is not written again.
TEST_P(TrackControl, LevelIsWrittenOnce)
{
	const auto &c = GetParam();
	if (0 == c.boomValues.count(505))
	{
		GTEST_SKIP() << "the implement reports no levels";
	}
	take_commands();
	set_implement_state(BOOM_ELEMENT_NUMBER, 505, c.boomValues.at(505) == 1 ? 3 : 1);
	pump(1000);
	EXPECT_EQ(std::set<Command>{}, take_commands());
}

// While the TC is quiet nothing goes to implements (#105); track control state included
TEST_P(TrackControl, NothingIsSentWhileQuiet)
{
	take_commands();
	tc->set_quiet(true);
	tc->update_track_control_enabled(true);
	pump(1000);

	EXPECT_EQ(std::set<Command>{}, take_commands());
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

// Force-off and all-off on the 18-section condensed pool.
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

TEST_P(SectionOverrides, ForcedOffSectionGoesOffAndStaysOff)
{
	enable_auto();

	demand_all_on();
	EXPECT_EQ(ALL_ON, take_commands()) << "demand all on";

	tc->toggle_section_forced_off(2);
	pump(100);
	EXPECT_EQ((std::set<Command>{ { 1, 290, 0x55555545 } }), take_commands()) << "section 3 forced off";

	demand_all_on();
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "demand again with section 3 forced off";
}

TEST_P(SectionOverrides, ReleasingAForcedOffSectionFollowsDemandAgain)
{
	enable_auto();
	demand_all_on();
	take_commands();
	tc->toggle_section_forced_off(2);
	pump(100);
	take_commands();

	tc->toggle_section_forced_off(2);
	pump(100);
	EXPECT_EQ((std::set<Command>{ { 1, 290, 0x55555555 } }), take_commands()) << "section 3 released";
}

TEST_P(SectionOverrides, ForceOffWithStaleDemandTurnsEverythingOff)
{
	enable_auto();
	demand_all_on();
	pump(2100);
	take_commands();

	tc->toggle_section_forced_off(5);
	pump(100);
	EXPECT_EQ(ALL_OFF, take_commands()) << "stale demand turns everything off";

	tc->toggle_section_forced_off(5);
	pump(100);
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "release with stale demand";
}

TEST_P(SectionOverrides, ReEnableKeepsTheForcedOffSection)
{
	enable_auto();
	tc->toggle_section_forced_off(2);
	demand_all_on();
	take_commands();
	tc->update_section_control_enabled(false);
	pump(100);
	take_commands();

	tc->update_section_control_enabled(true);
	pump(100);
	EXPECT_EQ((std::set<Command>{ { 1, 160, 1 }, { 1, 290, 0x55555545 }, { 1, 289, 1 }, { 1, 291, 0xFFFFFFF5 } }), take_commands()) << "re-enable with section 3 forced off";
	EXPECT_EQ(0x4ull, tc->get_forced_off_sections());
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
