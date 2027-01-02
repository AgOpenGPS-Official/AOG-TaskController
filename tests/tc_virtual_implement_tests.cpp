/**
 * @brief Integration tests for MyTCServer's section control, track control, guidance data and rate channels, driving a stack TaskControllerClient over a virtual CAN bus on a fake clock.
 *
 * Section control: one test per pool shape in CASES, and the track control tests per shape in TRACK_CASES. Rate channels: each test builds its pool (bins, where 158 / 287
 * sit) and plays RateController. Each phase is a separate assertion naming what it checks.
 */

#include "settings.hpp"
#include "task_controller.hpp"
#include "task_totals.hpp"

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_task_controller_client.hpp"
#include "isobus/utility/system_timing.hpp"
#include "isobus/utility/time_source.hpp"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <random>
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
	std::set<std::pair<std::uint16_t, std::uint16_t>> taskTotals; ///< Reset to 0 by the implement when the task totals active bit goes to 1. Guarded by commandsMutex
	std::uint32_t noticeDelayMs = 0; ///< The implement acts on the task totals bit only this long after the status, as one that reads it in its own loop. Guarded by commandsMutex
	std::optional<std::uint32_t> resetDueMs; ///< Guarded by commandsMutex
	std::uint32_t statusFrames = 0; ///< Guarded by commandsMutex

	/// The caller holds commandsMutex
	void apply_due_reset()
	{
		if (resetDueMs && isobus::SystemTiming::get_timestamp_ms() >= *resetDueMs)
		{
			for (const auto &total : taskTotals)
			{
				implementState[total] = 0;
			}
			resetDueMs.reset();
		}
	}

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
		apply_due_reset();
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

	std::map<std::pair<std::uint16_t, std::uint16_t>, std::size_t> requestsSeen; // the implement asked for a value, by (element, DDI)

	std::size_t requests_seen(std::uint16_t element, std::uint16_t ddi)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		const auto it = requestsSeen.find({ element, ddi });
		return (it == requestsSeen.end()) ? 0 : it->second;
	}

	bool on_request_value(std::uint16_t element, std::uint16_t ddi, std::int32_t &value, void *)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		apply_due_reset();
		requestsSeen[{ element, ddi }]++;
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
			tc.update_task_totals();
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

// A settings folder of its own for each test process (stored rate assignments), so ctest -j can run the tests side by side.
class OwnConfigFolder : public testing::Environment
{
public:
	void SetUp() override
	{
		const char *base = std::getenv("XDG_CONFIG_HOME"); // set by CMakeLists.txt
		const std::filesystem::path parent = (base != nullptr) ? std::filesystem::path(base) : std::filesystem::temp_directory_path();
		folder = parent / ("run_" + std::to_string(std::random_device{}()));
		std::filesystem::create_directories(folder);
#if defined(_WIN32)
		_putenv_s("XDG_CONFIG_HOME", folder.string().c_str());
#else
		setenv("XDG_CONFIG_HOME", folder.string().c_str(), 1);
#endif
	}

	void TearDown() override
	{
		std::error_code ec;
		std::filesystem::remove_all(folder, ec);
	}

private:
	std::filesystem::path folder;
};

static testing::Environment *const ownConfigFolder = testing::AddGlobalTestEnvironment(new OwnConfigFolder);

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
			taskTotals.clear();
			noticeDelayMs = 0;
			resetDueMs.reset();
			statusFrames = 0;
			implementSilent.clear();
			requestsSeen.clear();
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
		tc->initialize_without_language_interface(); // as the app does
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
		constexpr std::uint8_t COMMAND_REQUEST_VALUE = 0x02;
		constexpr std::uint8_t COMMAND_TC_STATUS = 0x0E;
		if (1 != frame.channel || !frame.isExtendedFrame || 8 != frame.dataLength || PF_PROCESS_DATA != ((frame.identifier >> 16) & 0xFF) || TC_ADDRESS != (frame.identifier & 0xFF))
		{
			return;
		}
		const auto command = static_cast<std::uint8_t>(frame.data[0] & 0x0F);
		std::lock_guard<std::mutex> lock(commandsMutex);
		if (COMMAND_TC_STATUS == command)
		{
			statusFrames++;
			const bool active = 0 != (frame.data[4] & 0x01);
			if (active != totalsActiveSeen)
			{
				totalsActiveSeen = active;
				runningMeasurements.clear();
				if (active && noticeDelayMs != 0)
				{
					resetDueMs = isobus::SystemTiming::get_timestamp_ms() + noticeDelayMs;
				}
				else if (active)
				{
					for (const auto &total : taskTotals)
					{
						implementState[total] = 0;
					}
				}
			}
		}
		else if (COMMAND_REQUEST_VALUE == command)
		{
			valueRequests++;
		}
		else if (command >= 4 && command <= 8)
		{
			std::array<std::uint8_t, 8> bytes{};
			std::copy(std::begin(frame.data), std::end(frame.data), bytes.begin());
			runningMeasurements.insert(bytes);
		}
	}

	void set_notice_delay(std::uint32_t ms)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		noticeDelayMs = ms;
	}

	std::uint32_t status_frames()
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		return statusFrames;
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

	std::uint32_t value_requests()
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		return valueRequests;
	}

	std::set<std::array<std::uint8_t, 8>> runningMeasurements;
	bool totalsActiveSeen = false;
	std::uint32_t valueRequests = 0; ///< Request value commands from the TC. Guarded by commandsMutex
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

TEST_P(VirtualImplement, ConnectingIsToldOnce)
{
	EXPECT_TRUE(tc->take_client_connected());
	EXPECT_FALSE(tc->take_client_connected());

	tc->get_is_stored_device_descriptor_object_pool_by_structure_label(nullptr, {}, {});
	EXPECT_TRUE(tc->take_client_connected()) << "a client that doesn't answer our version request";
	EXPECT_FALSE(tc->take_client_connected());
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
		tc->set_open_field(active ? "North" : "");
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
		tc->set_open_field(active ? "North" : "");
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

	tc->set_open_field("North");
	tc->update_task_totals();
	tc->request_measurement_commands();
	for (int i = 0; i < 40; i++)
	{
		step();
	}
	pump(1000);
	EXPECT_TRUE(totals_active_seen());
	EXPECT_EQ(measurements, running_measurements());
}

// The implement declares DDI 505 as a property, in front of the boom's process data (#223)
static std::shared_ptr<isobus::DeviceDescriptorObjectPool> pool_with_levels_property(const PoolCase &c, const isobus::NAME &name, std::int32_t levels)
{
	constexpr std::uint16_t PROPERTY_ID = 900;
	auto pool = build_pool(c, name);
	EXPECT_TRUE(pool->add_device_property("Levels", levels, 505, isobus::NULL_OBJECT_ID, PROPERTY_ID));
	std::static_pointer_cast<Element>(pool->get_object_by_id(BOOM_ID))->add_reference_to_child_object(PROPERTY_ID);
	return pool;
}

TEST_F(ImplementOnBus, TrackLevelsAsPropertyAreNegotiated)
{
	const PoolCase plough = { .name = "levels_property", .sections = 2, .boomSettable = { 290, 506, 515 } };
	connect(pool_with_levels_property(plough, clientNAME, 1), plough.sections);
	EXPECT_EQ((std::set<Command>{ { 1, 506, 1 } }), only_ddi(take_commands(), 506));
	EXPECT_TRUE(tc->get_clients().begin()->second.is_track_negotiation_complete());

	tc->update_section_control_enabled(true);
	pump(1000);
	EXPECT_EQ((std::set<Command>{ { 1, 515, 1 } }), only_ddi(take_commands(), 515));
}

TEST_F(ImplementOnBus, TrackLevelsPropertyWithoutLevel1IsAnsweredWithNone)
{
	const PoolCase plough = { .name = "levels_property_2", .sections = 2, .boomSettable = { 290, 506, 515 } };
	connect(pool_with_levels_property(plough, clientNAME, 2), plough.sections);
	EXPECT_EQ((std::set<Command>{ { 1, 506, 0 } }), only_ddi(take_commands(), 506));
	EXPECT_FALSE(tc->get_clients().begin()->second.is_track_negotiation_complete());
}

TEST_F(ImplementOnBus, SentTrackLevelsReplaceTheProperty)
{
	const PoolCase plough = { .name = "levels_property_and_value", .sections = 2, .boomSettable = { 290, 506, 515 }, .boomReadOnly = { 505 } };
	set_implement_state(BOOM_ELEMENT_NUMBER, 505, 2);
	connect(pool_with_levels_property(plough, clientNAME, 1), plough.sections);
	const auto state = tc->get_clients().begin()->second;
	EXPECT_EQ(2, state.get_supported_track_control_levels());
	EXPECT_EQ(0, state.get_written_track_control_level());
	EXPECT_FALSE(state.is_track_negotiation_complete());
}

// Some seeders declare DDI 506 settable but without a trigger, so it is only reported when asked for
TEST_F(ImplementOnBus, TrackLevelWithoutTriggerIsAskedFor)
{
	constexpr std::uint16_t LEVEL_ID = 900;
	const PoolCase seeder = { .name = "level_without_trigger", .sections = 2, .boomSettable = { 290, 515 }, .boomReadOnly = { 505 } };
	auto pool = build_pool(seeder, clientNAME);
	ASSERT_TRUE(pool->add_device_process_data("Level", 506, isobus::NULL_OBJECT_ID, static_cast<std::uint8_t>(Properties::Settable), 0, LEVEL_ID));
	std::static_pointer_cast<Element>(pool->get_object_by_id(BOOM_ID))->add_reference_to_child_object(LEVEL_ID);
	set_implement_state(BOOM_ELEMENT_NUMBER, 505, 1);
	connect(pool, seeder.sections);
	EXPECT_EQ((std::set<Command>{ { 1, 506, 1 } }), only_ddi(take_commands(), 506));
	EXPECT_TRUE(tc->get_clients().begin()->second.is_track_negotiation_complete());
	const auto requests = [this]() {
		std::lock_guard<std::mutex> lock(commandsMutex);
		return requestsSeen[{ BOOM_ELEMENT_NUMBER, 506 }];
	};
	EXPECT_EQ(1u, requests()) << "not asked again after the answer";

	tc->update_section_control_enabled(true);
	pump(1000);
	EXPECT_EQ((std::set<Command>{ { 1, 515, 1 } }), only_ddi(take_commands(), 515));

	// An implement that never answers is not asked forever
	set_implement_silent(BOOM_ELEMENT_NUMBER, 506, true);
	set_implement_state(BOOM_ELEMENT_NUMBER, 505, 2);
	pump(1000);
	const auto before = requests();
	set_implement_state(BOOM_ELEMENT_NUMBER, 505, 1);
	pump(10000);
	EXPECT_EQ(before + 5, requests());
	EXPECT_FALSE(tc->get_clients().begin()->second.is_track_negotiation_complete());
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
		bool liveDefaultOnRequest = false; ///< The live default has no trigger: the TC can only ask for it (requests_seen counts only its asks)
		std::uint16_t totalDdi = 0; ///< With an actual rate (DDI + 1) and this total, both reported on change; 0 = neither
		std::string name; ///< The designator, empty = "Bin <n>"
		bool width = false; ///< DDI 67 (actual working width, mm) on the bin, reported on change
	};

	struct RateShape
	{
		std::vector<Bin> bins;
		bool boom158 = false; ///< One 158 on the boom, above every bin without its own
		bool boom287 = false; ///< One 287 on the boom, above every bin without its own
		std::int32_t deviceMassDefault = -1; ///< A mass default rate (DDI 8) as process data on the device element (number 0), -1 = none
		bool boom161 = false; ///< DDI 161 on the boom: the implement reports its section on / off (applying)
	};

	constexpr std::uint16_t RATE_SECTION_NUMBER = 2;
	constexpr std::uint16_t FIRST_BIN_NUMBER = 10; // bin i is element 10 + i
	constexpr std::uint16_t BIN_ID = 20;
	constexpr std::uint16_t DDI_RX_STATE = 158;
	constexpr std::uint16_t DDI_RX_SOURCE = 287;
	constexpr std::uint16_t DDI_CONDENSED_WORK_STATE = 161; // actual condensed work state, sections 1-16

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
		auto add_process_data = [&](std::uint16_t ddi, std::uint16_t parentId, std::uint8_t trigger = static_cast<std::uint8_t>(Trigger::OnChange)) {
			const std::uint16_t id = nextId++;
			ok = ok && pool->add_device_process_data("PD", ddi, isobus::NULL_OBJECT_ID, static_cast<std::uint8_t>(Properties::Settable), trigger, id);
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
		if (shape.boom161)
		{
			add_process_data(DDI_CONDENSED_WORK_STATE, BOOM_ID);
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
			const std::string name = bin.name.empty() ? "Bin " + std::to_string(i + 1) : bin.name;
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
			if (bin.width)
			{
				add_process_data(static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkingWidth), id);
			}
			if (bin.totalDdi != 0)
			{
				add_process_data(static_cast<std::uint16_t>(bin.ddi + 1), id);
				add_process_data(bin.totalDdi, id);
			}
			if (bin.defaultRate >= 0 && bin.liveDefault)
			{
				add_process_data(static_cast<std::uint16_t>(bin.ddi + 2), id, bin.liveDefaultOnRequest ? 0 : static_cast<std::uint8_t>(Trigger::OnChange));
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

	// Every test uses the same implement NAME, so a stored rate source choice would carry into the next test: each one
	// starts and ends with none stored.
	void SetUp() override
	{
		ImplementOnBus::SetUp();
		remove_stored_assignments();
	}

	void TearDown() override
	{
		ImplementOnBus::TearDown();
		remove_stored_assignments();
	}

	std::filesystem::path assignments_path() const
	{
		return std::filesystem::path(Settings::get_filename_path(std::to_string(clientNAME.get_full_name()) + "/rate_assignments.json"));
	}

	void remove_stored_assignments() const
	{
		const auto path = assignments_path();
		std::error_code ec;
		std::filesystem::remove(path, ec);
		std::filesystem::remove(path.parent_path(), ec); // the implement's folder, only when empty
	}

	void write_stored_assignments(const std::string &text) const
	{
		std::ofstream file(assignments_path());
		file << text;
	}

	// Connects an implement of this shape and gives bin i channel i (bin i's DDI), as RC's channel info.
	void start(const RateShape &shape)
	{
		lastShape = shape;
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
		for (std::size_t channel = shape.bins.size() + 1; channel <= MyTCServer::MAX_RATE_CHANNELS; channel++)
		{
			tc->update_rate_channel_info(static_cast<std::uint8_t>(channel), 0, ""); // RC announces every channel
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
				tc->update_task_totals();
			}
			if (client)
			{
				client->update(); // none before connect()
			}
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

	// ---- rate sources (part 2) ----

	RateAssignResult assign(std::uint16_t elementNumber, std::uint16_t ddi, RateAssignMode mode, std::uint8_t source = 0)
	{
		return tc->set_rate_assignment(clientNAME.get_full_name(), elementNumber, ddi, mode, source);
	}

	RateAssignmentRow row_of(std::uint16_t elementNumber, std::uint8_t vtUnits = 0xFF)
	{
		for (const auto &row : tc->get_rate_assignments(vtUnits).rows)
		{
			if (row.elementNumber == elementNumber)
			{
				return row;
			}
		}
		ADD_FAILURE() << "no row for element " << elementNumber;
		return RateAssignmentRow{};
	}

	std::string warning()
	{
		return tc->get_rate_assignments().warning;
	}

	// RC announces a second volume product (channel 2) beside the first.
	void second_volume_product()
	{
		tc->update_rate_channel_info(2, 1, "Product 2");
		rc[2].ddi = 1;
		pump(500);
		take_commands_in_order();
	}

	// The implement reports its section on (DDI 161) or off: a change of source is refused while it is on.
	void set_applying(bool applying)
	{
		if (applying)
		{
			set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_CONDENSED_WORK_STATE, 1); // a section command from the TC doesn't change it
		}
		else
		{
			set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_CONDENSED_WORK_STATE, -1);
			set_implement_state(BOOM_ELEMENT_NUMBER, DDI_CONDENSED_WORK_STATE, 0);
		}
		pump(1500);
	}

	// The TC loses the implement and it connects again with the same pool, as after a power cycle.
	void reconnect()
	{
		const auto partnerCF = tc->get_clients().begin()->first;
		std::vector<std::uint8_t> binaryPool;
		ASSERT_TRUE(build_rate_pool(lastShape, clientNAME)->generate_binary_object_pool(binaryPool));
		std::replace(binaryPool.begin(), binaryPool.end(), std::uint8_t{ '~' }, std::uint8_t{ 0xFC }); // the stack only generates valid UTF-8
		tc->on_client_timeout(partnerCF);
		ASSERT_TRUE(tc->store_device_descriptor_object_pool(partnerCF, binaryPool, false));
		isobus::TaskControllerServer::ObjectPoolActivationError activationError;
		isobus::TaskControllerServer::ObjectPoolErrorCodes poolError;
		std::uint16_t parentObject = 0;
		std::uint16_t faultyObject = 0;
		ASSERT_TRUE(tc->activate_object_pool(partnerCF, activationError, poolError, parentObject, faultyObject)) << "the pool did not activate again";
		pump(2500);
	}

	std::map<std::uint8_t, RcChannel> rc;
	std::uint32_t sinceRepeatMs = 0;
	bool quiet = false;
	RateShape lastShape;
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

// RC announces products with nothing on them too (VR off): RC lost is told only for a channel with elements.
TEST_F(RateImplement, RcLostIsNotToldForAChannelWithoutElements)
{
	start({ .bins = { { .ddi = 6, .own158 = true, .defaultRate = 800 } } });
	tc->update_rate_channel_info(2, 1, "Product 2");
	vr_off(1);
	vr_off(2);
	pump(4000);
	tc->take_rate_alerts();

	rc[1].silent = true;
	rc[2].silent = true;
	pump(5000);
	const auto alerts = tc->take_rate_alerts();
	EXPECT_EQ(1u, count_containing(alerts, "RC lost"));
	EXPECT_EQ(1u, count_containing(alerts, "Channel 1: RC lost"));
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

// Two elements on one channel are side by side, each at the full rate: the channel's rate is weighted by width
// (6 m at 1000 and 12 m at 1300 = 1200), the plain mean when a width is unknown (1150).
TEST_F(RateImplement, SideBySideRateIsWidthWeighted)
{
	start({ .bins = { { .ddi = 6, .totalDdi = 352, .width = true }, { .ddi = 6, .totalDdi = 352, .width = true } } });
	ASSERT_FALSE(HasFatalFailure());
	tc->update_rate_channel_info(2, 0, ""); // one mass source: both bins chosen onto it (a group)
	rc[2].ddi = 0;
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::Source, 1));
	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 6, RateAssignMode::Source, 1));
	set_rate(1, 1200);
	pump(2000);

	constexpr auto WIDTH = static_cast<std::uint16_t>(isobus::DataDescriptionIndex::ActualWorkingWidth);
	set_implement_state(bin(1), WIDTH, 6000);
	set_implement_state(bin(2), WIDTH, 12000);
	set_implement_state(bin(1), 7, 1000);
	set_implement_state(bin(2), 7, 1300);
	pump(1500);
	auto actual = actuals(1);
	EXPECT_EQ(2, actual.elements);
	EXPECT_NE(0, actual.flags & 0x01) << "rate valid";
	EXPECT_EQ(1200, actual.rate) << "width-weighted";

	set_implement_state(bin(2), WIDTH, 0); // a width not known (0)
	pump(1500);
	actual = actuals(1);
	EXPECT_EQ(1150, actual.rate) << "the plain mean";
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
		tc->set_open_field(active ? "North" : "");
		pump(1000);
		EXPECT_EQ(active, totals_active_seen()) << label;
		EXPECT_EQ(measurements, running_measurements()) << label;
		EXPECT_EQ(RxState::Active, state_of(bin(1))) << label;
	}
}

// ---- Rate sources (part 2): which source drives each element, the page's rows ----

// ---- Choosing a source ----

TEST_F(RateImplement, AutoWithOneSourceOfTheTypeMatches)
{
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	set_rate(1, 1000);
	pump(4000);

	const auto snapshot = tc->get_rate_assignments();
	ASSERT_EQ(1u, snapshot.rows.size());
	const auto &row = snapshot.rows.front();
	EXPECT_EQ(RateAssignMode::Auto, row.mode);
	EXPECT_EQ(1, row.resolved);
	EXPECT_EQ(1, row.autoCandidates);
	EXPECT_EQ("Bin 1", row.label) << "one implement: no \"(n)\"";
	EXPECT_EQ(RxState::Active, row.rxState);
	EXPECT_EQ("", snapshot.warning);
	ASSERT_EQ(MyTCServer::MAX_RATE_CHANNELS, snapshot.sources.size()) << "every source slot, in use or not";
	EXPECT_EQ("Product 1", snapshot.sources[0].name);
	EXPECT_EQ(6, snapshot.sources[0].ddi);
	EXPECT_TRUE(snapshot.sources[0].hasSetpoint);
	EXPECT_EQ(1000, snapshot.sources[0].setpoint);
	EXPECT_EQ(0, snapshot.sources[1].ddi) << "not in use";
}

TEST_F(RateImplement, AutoWithTwoSourcesOfTheTypeMatchesNone)
{
	start({ .bins = { { .ddi = 1, .own158 = true } } });
	second_volume_product();
	set_rate(1, 400);
	set_rate(2, 500);
	pump(4000);

	const auto commands = take_commands_in_order();
	EXPECT_EQ(0u, count_to(commands, bin(1), DDI_RX_STATE)) << "no source: prescription control not asked for";
	EXPECT_EQ(0u, count_to(commands, bin(1), 1)) << "no setpoint";
	const auto row = row_of(bin(1));
	EXPECT_EQ(0, row.resolved);
	EXPECT_EQ(2, row.autoCandidates);
	EXPECT_EQ("--", row.now);
	EXPECT_EQ("Bin 1: choose a source", warning());
}

TEST_F(RateImplement, SourcePicksOneOfTwoSourcesOfTheType)
{
	start({ .bins = { { .ddi = 1, .own158 = true } } });
	second_volume_product();
	EXPECT_EQ(RateAssignResult::Done, assign(bin(1), 1, RateAssignMode::Source, 2));
	set_rate(1, 400);
	set_rate(2, 500);
	pump(4000);

	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 1));
	EXPECT_LE(1u, count(commands, bin(1), 1, 500)) << "product 2's rate";
	EXPECT_EQ(0u, count(commands, bin(1), 1, 400)) << "not product 1's";
	const auto row = row_of(bin(1));
	EXPECT_EQ(RateAssignMode::Source, row.mode);
	EXPECT_EQ(2, row.source);
	EXPECT_EQ(2, row.resolved);
	EXPECT_EQ(RxState::Active, row.rxState);
	EXPECT_EQ("", warning());
}

TEST_F(RateImplement, NoneTakesTheElementOutOfItsChannel)
{
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	set_rate(1, 1000);
	pump(4000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));
	settle();

	EXPECT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::None));
	pump(3000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 0)) << "handed back, as when it leaves its channel";
	EXPECT_EQ(0u, count(commands, bin(1), 6, 0)) << "no 0 setpoint";
	EXPECT_EQ(RxState::Off, state_of(bin(1)));
	const auto row = row_of(bin(1));
	EXPECT_EQ(RateAssignMode::None, row.mode);
	EXPECT_EQ(0, row.resolved);
	EXPECT_EQ("--", row.now);
	EXPECT_EQ("", warning()) << "None is a normal state";
}

TEST_F(RateImplement, ChosenSourceNoLongerAnnouncedLeavesAndComesBack)
{
	start({ .bins = { { .ddi = 1, .own158 = true } } });
	second_volume_product();
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 1, RateAssignMode::Source, 2));
	set_rate(1, 400);
	set_rate(2, 500);
	pump(4000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));
	settle();

	tc->update_rate_channel_info(2, 0, "");
	rc[2].ddi = 0;
	pump(3000);
	auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 0)) << "leaves its channel: handed back";
	EXPECT_EQ(0u, count(commands, bin(1), 1, 400)) << "not moved to the other volume product";
	EXPECT_EQ(RxState::Off, state_of(bin(1)));
	EXPECT_EQ(0, row_of(bin(1)).resolved);
	EXPECT_EQ("Bin 1: Source 2 not available", warning());

	tc->update_rate_channel_info(2, 1, "Product 2");
	rc[2].ddi = 1;
	set_rate(2, 500);
	pump(4000);
	commands = take_commands_in_order();
	EXPECT_EQ(RxState::Active, state_of(bin(1))) << "back on its chosen source";
	EXPECT_LE(1u, count(commands, bin(1), 1, 500));
	EXPECT_EQ("", warning());
}

TEST_F(RateImplement, ChosenSourceOfAnotherTypeIsNotUsed)
{
	start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true } } });
	EXPECT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::Source, 2)) << "a valid choice, not usable now";
	set_rate(1, 1000);
	set_rate(2, 500);
	pump(4000);

	const auto commands = take_commands_in_order();
	EXPECT_EQ(0u, count_to(commands, bin(1), DDI_RX_STATE)) << "the mass bin doesn't follow the volume product";
	EXPECT_EQ(0, row_of(bin(1)).resolved);
	EXPECT_EQ(RxState::Active, state_of(bin(2))) << "bin 2 on Auto is unaffected";
	EXPECT_EQ("Bin 1: Source 2 not available", warning());
}

// ---- Locked while applying ----

TEST_F(RateImplement, SourceChangeWhileApplyingIsRefused)
{
	start({ .bins = { { .ddi = 6, .own158 = true } }, .boom161 = true });
	set_rate(1, 1000);
	pump(4000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));
	set_applying(true);
	ASSERT_TRUE(row_of(bin(1)).applying);
	settle();

	const auto result = assign(bin(1), 6, RateAssignMode::None);
	EXPECT_EQ(RateAssignResult::Applying, result);
	EXPECT_EQ("Stop applying to change the source", MyTCServer::rate_assign_result_text(result));
	pump(2000);
	EXPECT_EQ(0u, count_to(take_commands_in_order(), bin(1), DDI_RX_STATE)) << "nothing changed";
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(RateAssignMode::Auto, row_of(bin(1)).mode);
	EXPECT_FALSE(std::filesystem::exists(assignments_path())) << "nothing stored";

	set_applying(false);
	EXPECT_FALSE(row_of(bin(1)).applying);
	EXPECT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::None)) << "allowed once it stops applying";
}

TEST_F(RateImplement, UnchangedAndNotFoundResults)
{
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	EXPECT_EQ(RateAssignResult::Unchanged, assign(bin(1), 6, RateAssignMode::Auto));
	EXPECT_EQ(RateAssignResult::NotFound, assign(99, 6, RateAssignMode::None)) << "no such element";
	EXPECT_EQ(RateAssignResult::NotFound, assign(bin(1), 1, RateAssignMode::None)) << "the element has another rate DDI";
	EXPECT_EQ(RateAssignResult::NotFound, assign(bin(1), 6, RateAssignMode::Source, 0)) << "source 0";
	EXPECT_EQ(RateAssignResult::NotFound, assign(bin(1), 6, RateAssignMode::Source, MyTCServer::MAX_RATE_CHANNELS + 1));
	EXPECT_EQ(RateAssignResult::NotFound, tc->set_rate_assignment(clientNAME.get_full_name() + 1, bin(1), 6, RateAssignMode::None, 0)) << "another implement";
	EXPECT_EQ("", MyTCServer::rate_assign_result_text(RateAssignResult::Done));
	EXPECT_EQ("", MyTCServer::rate_assign_result_text(RateAssignResult::Unchanged));
}

// ---- Live default rate (DDI 3 / 8 / 13 as process data) ----

// Bench 2026-12-13: the Teensy stand-in answers no request for 3 s after its pool is activated, so the one request made
// at activation was lost. Asked again every 1 s until it arrives. The implement connects after the TC has been running
// a while: the asking starts at its activation.
TEST_F(RateImplement, LiveDefaultAnsweredLateIsAskedAgain)
{
	pump(5000); // the TC running before the implement connects
	set_implement_silent(bin(1), 8, true);
	start({ .bins = { { .ddi = 6, .own158 = true, .own287 = true, .defaultRate = 800, .liveDefault = true, .liveDefaultOnRequest = true } } });
	ASSERT_FALSE(HasFatalFailure());
	pump(1000);
	EXPECT_LE(2u, requests_seen(bin(1), 8)) << "asked again";
	EXPECT_FALSE(rate_elements()[0].hasDefault) << "not known yet";

	set_implement_silent(bin(1), 8, false); // it answers now
	pump(2000);
	EXPECT_TRUE(rate_elements()[0].hasDefault) << "arrived";
	const auto asked = requests_seen(bin(1), 8);
	pump(3000);
	EXPECT_EQ(asked, requests_seen(bin(1), 8)) << "no more asking once it arrived";

	set_rate(1, 1000);
	pump(3000);
	take_commands_in_order();
	off_map(1);
	pump(2000);
	EXPECT_LE(1u, count(take_commands_in_order(), bin(1), 6, 800)) << "off the map: the default it asked for";
}

// No cap: after 10 s it asks every 10 s, and a default that comes much later is still used.
TEST_F(RateImplement, LiveDefaultStillAskedAfterTenSeconds)
{
	set_implement_silent(bin(1), 8, true);
	start({ .bins = { { .ddi = 6, .own158 = true, .own287 = true, .defaultRate = 800, .liveDefault = true, .liveDefaultOnRequest = true } } });
	ASSERT_FALSE(HasFatalFailure());
	pump(10000); // past the fast 10 s from the first ask
	const auto fast = requests_seen(bin(1), 8);
	EXPECT_LE(8u, fast) << "about one a second at first";
	pump(19500);
	const auto slow = requests_seen(bin(1), 8) - fast;
	EXPECT_LE(1u, slow) << "still asking";
	EXPECT_GE(3u, slow) << "every 10 s now";

	set_implement_silent(bin(1), 8, false);
	pump(11000);
	EXPECT_TRUE(rate_elements()[0].hasDefault) << "used when it arrives, however late";
}

// Without RC nothing is asked (no rate traffic for an AOG user without RC).
TEST_F(RateImplement, LiveDefaultNotAskedWithoutRc)
{
	set_implement_silent(bin(1), 8, true);
	connect(build_rate_pool({ .bins = { { .ddi = 6, .own158 = true, .own287 = true, .defaultRate = 800, .liveDefault = true } } }, clientNAME), 1);
	ASSERT_FALSE(HasFatalFailure());
	pump(3000);
	EXPECT_EQ(0u, requests_seen(bin(1), 8));
}

// Implement A (a mass bin whose default never comes) is replaced by implement B (a volume bin): A's asking stops with
// it, and B asks for its own default.
TEST_F(RateImplement, NextImplementAsksForItsOwnDefault)
{
	set_implement_silent(bin(1), 8, true);
	start({ .bins = { { .ddi = 6, .own158 = true, .own287 = true, .defaultRate = 800, .liveDefault = true, .liveDefaultOnRequest = true } } });
	ASSERT_FALSE(HasFatalFailure());
	pump(2000);
	ASSERT_LE(2u, requests_seen(bin(1), 8)) << "A: asking";

	lastShape = { .bins = { { .ddi = 1, .own158 = true, .own287 = true, .defaultRate = 300, .liveDefault = true, .liveDefaultOnRequest = true } } };
	take_commands_in_order();
	reconnect();
	ASSERT_FALSE(HasFatalFailure());
	const auto askedA = requests_seen(bin(1), 8);
	pump(3000);
	EXPECT_EQ(askedA, requests_seen(bin(1), 8)) << "A's asking stopped with it";
	EXPECT_LE(1u, requests_seen(bin(1), 3)) << "B asked for its own";
	EXPECT_TRUE(rate_elements()[0].hasDefault) << "B's default arrived";
}

// A file written while shares existed: its "share" is not read, the element gets RC's full rate.
TEST_F(RateImplement, OldStoredShareIsIgnored)
{
	write_stored_assignments(R"({ "elements": [ { "element": 10, "ddi": 6, "mode": "source", "source": 1, "share": 60 } ] })");
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	ASSERT_FALSE(HasFatalFailure());
	EXPECT_EQ(RateAssignMode::Source, row_of(bin(1)).mode);
	set_rate(1, 1000);
	pump(4000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_LE(1u, count(commands, bin(1), 6, 1000)) << "the full rate";
	EXPECT_EQ(0u, count(commands, bin(1), 6, 600));
}

// ---- Stored per implement ----

TEST_F(RateImplement, ChoiceSurvivesAReconnect)
{
	start({ .bins = { { .ddi = 1, .own158 = true } } });
	second_volume_product();
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 1, RateAssignMode::Source, 2));
	EXPECT_TRUE(std::filesystem::exists(assignments_path()));

	reconnect();
	ASSERT_FALSE(HasFatalFailure());
	const auto row = row_of(bin(1));
	EXPECT_EQ(RateAssignMode::Source, row.mode);
	EXPECT_EQ(2, row.source);
	EXPECT_EQ(2, row.resolved);
}

// A choice for an element the pool doesn't have now is kept in the file (a tank removed and added later comes back with
// its choice, not Auto); the element itself is on Auto meanwhile.
TEST_F(RateImplement, StoredChoiceForAGoneOrChangedElementIsKeptForLater)
{
	write_stored_assignments(R"({ "elements": [ { "element": 10, "ddi": 6, "mode": "none" }, { "element": 99, "ddi": 1, "mode": "source", "source": 1 } ] })");
	start({ .bins = { { .ddi = 1, .own158 = true } } }); // element 10 is a volume bin now; element 99 is gone
	const auto row = row_of(bin(1));
	EXPECT_EQ(RateAssignMode::Auto, row.mode);
	EXPECT_EQ(1, row.resolved);

	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 1, RateAssignMode::None)); // a save
	std::ifstream file(assignments_path());
	ASSERT_TRUE(file.is_open());
	const auto stored = nlohmann::json::parse(file).value("elements", nlohmann::json::array());
	ASSERT_EQ(3u, stored.size()) << "the new choice and both absent ones";
	bool keptGone = false;
	bool keptOtherDdi = false;
	for (const auto &entry : stored)
	{
		keptGone = keptGone || (entry.value("element", 0) == 99 && entry.value("source", 0) == 1);
		keptOtherDdi = keptOtherDdi || (entry.value("element", 0) == 10 && entry.value("ddi", 0) == 6);
	}
	EXPECT_TRUE(keptGone) << "element 99 with its source 1";
	EXPECT_TRUE(keptOtherDdi) << "element 10 as a mass bin";
}

TEST_F(RateImplement, StoredChoiceComesBackWithItsElement)
{
	write_stored_assignments(R"({ "elements": [ { "element": 11, "ddi": 1, "mode": "source", "source": 2 } ] })");
	start({ .bins = { { .ddi = 6, .own158 = true } } }); // no element 11
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::None)); // a save without element 11 in the pool

	lastShape = { .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true } } }; // the tank is back
	reconnect();
	ASSERT_FALSE(HasFatalFailure());
	const auto row = row_of(bin(2));
	EXPECT_EQ(RateAssignMode::Source, row.mode);
	EXPECT_EQ(2, row.source);
}

// A designator that isn't valid UTF-8 (Latin-1 "Dünger") must not leave the file empty.
TEST_F(RateImplement, Latin1DesignatorIsStored)
{
	start({ .bins = { { .ddi = 1, .own158 = true, .name = "D~nger" } } });
	reconnect(); // sends the ~ as Latin-1 \xFC
	ASSERT_FALSE(HasFatalFailure());
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 1, RateAssignMode::None));

	std::ifstream file(assignments_path());
	ASSERT_TRUE(file.is_open());
	const auto stored = nlohmann::json::parse(file).value("elements", nlohmann::json::array());
	ASSERT_EQ(1u, stored.size());
	EXPECT_EQ("none", stored[0].value("mode", std::string()));
	EXPECT_FALSE(std::filesystem::exists(assignments_path().string() + ".tmp"));

	reconnect();
	ASSERT_FALSE(HasFatalFailure());
	EXPECT_EQ(RateAssignMode::None, row_of(bin(1)).mode);
}

TEST_F(RateImplement, UnreadableStoredFileIsAllAuto)
{
	write_stored_assignments("{ not json");
	start({ .bins = { { .ddi = 1, .own158 = true } } });
	EXPECT_EQ(RateAssignMode::Auto, row_of(bin(1)).mode);
	set_rate(1, 500);
	pump(4000);
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
}

// ---- What a page shows ----

TEST_F(RateImplement, GenerationChangesOnlyWhenWhatIsShownChanges)
{
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	set_rate(1, 1000);
	pump(4000);
	const auto first = tc->get_rate_assignments().generation;
	pump(2500);
	EXPECT_EQ(first, tc->get_rate_assignments().generation) << "RC repeating the same rate";

	set_rate(1, 1200);
	pump(500);
	const auto newRate = tc->get_rate_assignments().generation;
	EXPECT_NE(first, newRate) << "a new rate (shown in \"Now\")";

	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::None));
	pump(2000);
	EXPECT_NE(newRate, tc->get_rate_assignments().generation) << "a new source choice";
}

// RC's list asks without units (0xFF) and the page asks with the VT's: their texts differ, but nothing changed.
TEST_F(RateImplement, GenerationStaysWhenAskedInDifferentUnits)
{
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	set_rate(1, 1000);
	pump(4000);
	tc->get_rate_assignments(0xFF);
	const auto first = tc->get_rate_assignments(0x11).generation; // lb, acres
	EXPECT_EQ(first, tc->get_rate_assignments(0xFF).generation);
	EXPECT_EQ(first, tc->get_rate_assignments(0x11).generation) << "nothing changed";
}

TEST_F(RateImplement, AskAgainAllRestartsRefusedAndNoReplyOnly)
{
	start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true }, { .ddi = 11, .own158 = true } } });
	set_implement_keeps(bin(1), DDI_RX_STATE, 0); // refuses
	set_implement_silent(bin(2), DDI_RX_STATE, true); // no reply
	set_implement_keeps(bin(2), DDI_RX_STATE, 0);
	set_rate(1, 1000);
	set_rate(2, 500);
	set_rate(3, 7);
	pump(9000);

	ASSERT_EQ(RxState::Refused, state_of(bin(1)));
	ASSERT_EQ(RxState::Refused, state_of(bin(2)));
	ASSERT_EQ(RxState::Active, state_of(bin(3)));
	auto row = row_of(bin(1));
	EXPECT_TRUE(row.canAskAgain);
	EXPECT_EQ("Refused", row.now);
	EXPECT_EQ("Bin 1: the implement turned rate control off and uses its own rate. Turn it on at the implement, then press Ask again.", row.hint);
	row = row_of(bin(2));
	EXPECT_TRUE(row.canAskAgain);
	EXPECT_TRUE(row.noReply);
	EXPECT_EQ("No reply", row.now);
	EXPECT_EQ("Bin 2: the implement doesn't answer. Check its connection, then press Ask again.", row.hint);
	EXPECT_FALSE(row_of(bin(3)).canAskAgain);

	set_implement_keeps(bin(1), DDI_RX_STATE, -1); // the operator allows it now
	set_implement_keeps(bin(2), DDI_RX_STATE, -1);
	set_implement_silent(bin(2), DDI_RX_STATE, false);
	settle();
	EXPECT_EQ(2u, tc->ask_again_all());
	pump(4000);
	const auto commands = take_commands_in_order();
	EXPECT_EQ(1u, count(commands, bin(1), DDI_RX_STATE, 1)) << "asked again, once";
	EXPECT_EQ(1u, count(commands, bin(2), DDI_RX_STATE, 1)) << "asked again, once";
	EXPECT_EQ(0u, count_to(commands, bin(3), DDI_RX_STATE)) << "the active bin is left alone";
	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(RxState::Active, state_of(bin(2)));
	EXPECT_EQ(0u, tc->ask_again_all()) << "nothing left to ask";
}

TEST_F(RateImplement, NowForMapDefaultAndOwnRate)
{
	start({ .bins = { { .ddi = 6, .own158 = true, .own287 = true, .defaultRate = 800 } } });
	set_rate(1, 1000);
	pump(4000);
	auto row = row_of(bin(1));
	EXPECT_EQ("Map 10.0 kg/ha", row.now);
	EXPECT_EQ("", row.hint);
	EXPECT_EQ("Map 8.92 lb/ac", row_of(bin(1), 0x11).now) << "the VT's units: lb, acres";

	off_map(1);
	pump(3000);
	row = row_of(bin(1));
	EXPECT_EQ("Default 8.00 kg/ha", row.now);
	EXPECT_EQ("", row.hint) << "off the map is normal";

	vr_off(1);
	pump(3000);
	row = row_of(bin(1));
	EXPECT_EQ("Own rate", row.now);
	EXPECT_EQ("", row.hint) << "VR off is normal";
}

TEST_F(RateImplement, NowAndHintForARateControlError)
{
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	set_implement_keeps(bin(1), DDI_RX_STATE, 2); // 158 = 2: error
	set_rate(1, 1000);
	pump(5000);
	ASSERT_EQ(RxState::Refused, state_of(bin(1)));
	const auto row = row_of(bin(1));
	EXPECT_TRUE(row.rxError);
	EXPECT_EQ("Error", row.now);
	EXPECT_EQ("Bin 1: the implement reports a rate control error. Check its screen.", row.hint);
}

TEST_F(RateImplement, NowAndHintForBlockedAndNotReleased)
{
	RateShape shape = shared_boom();
	shape.bins[1].defaultRate = -1; // bin 2 holds the last rate
	start(shape);
	both_active();
	settle();

	vr_off(2);
	pump(3000);
	ASSERT_EQ(RxState::Blocked, state_of(bin(2)));
	auto row = row_of(bin(2));
	EXPECT_EQ("Last 0.05 L/ha", row.now);
	EXPECT_EQ("Bin 2: shares rate control with Bin 1, so it keeps the last rate. To use the implement's own rate, set Bin 1 to None too.", row.hint);

	set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 1);
	vr_off(1);
	pump(4000);
	ASSERT_EQ(RxState::NotReleased, state_of(bin(1)));
	ASSERT_EQ(RxState::NotReleased, state_of(bin(2)));
	row = row_of(bin(1));
	EXPECT_EQ("Default 8.00 kg/ha", row.now);
	EXPECT_EQ("Bin 1: the implement kept rate control. Turn it off on its screen.", row.hint);
	row = row_of(bin(2));
	EXPECT_EQ("Last 0.05 L/ha", row.now);
	EXPECT_EQ("Bin 2: the implement kept rate control and keeps the last rate. Turn it off on its screen.", row.hint);
}

// An element without a source still shows that the implement isn't on its own rate (a shared 158, or one not released).
TEST_F(RateImplement, NoneShowsBlockedAndNotReleased)
{
	start(shared_boom());
	both_active();
	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 1, RateAssignMode::None));
	pump(3000);
	ASSERT_EQ(RxState::Blocked, state_of(bin(2)));
	auto row = row_of(bin(2));
	EXPECT_EQ("Default 0.03 L/ha", row.now);
	EXPECT_EQ("Bin 2: shares rate control with Bin 1, so it stays on its default rate. To use the implement's own rate, set Bin 1 to None too.", row.hint);

	// for want of a source: choosing one is what helps
	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 1, RateAssignMode::Source, 4));
	row = row_of(bin(2));
	EXPECT_EQ("Default 0.03 L/ha", row.now);
	EXPECT_EQ("Bin 2: Source 4 not available", row.hint);
	EXPECT_EQ(row.hint, warning());
	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 1, RateAssignMode::None));

	set_implement_keeps(BOOM_ELEMENT_NUMBER, DDI_RX_STATE, 1);
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::None));
	pump(4000);
	ASSERT_EQ(RxState::NotReleased, state_of(bin(1)));
	row = row_of(bin(1));
	EXPECT_EQ("Default 8.00 kg/ha", row.now);
	EXPECT_EQ("Bin 1: the implement kept rate control. Turn it off on its screen.", row.hint);
}

// RC can name a product after the element on it: the texts have the product's number.
TEST_F(RateImplement, TextsHaveTheProductNumberNotItsName)
{
	start({ .bins = { { .ddi = 6, .own158 = true } } });
	tc->take_rate_messages();
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::None));
	tc->update_rate_channel_info(1, 6, "Bin 1");
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::Auto));
	const auto messages = tc->take_rate_messages();
	EXPECT_EQ(1u, count_containing(messages, "Bin 1 -> Source 1"));
	EXPECT_EQ(0u, count_containing(messages, "-> Bin 1"));

	set_rate(1, 1000);
	pump(3000);
	rc[1].silent = true;
	pump(5000);
	ASSERT_EQ(RxState::Fallback, state_of(bin(1)));
	EXPECT_EQ("Bin 1: no rate from Source 1, so it uses its own rate. Check the rate source.", row_of(bin(1)).hint);
}

TEST_F(RateImplement, NowAndHintForFallbackWith158)
{
	start({ .bins = { { .ddi = 6, .own158 = true, .own287 = true, .defaultRate = 800 }, { .ddi = 1, .own158 = true } } });
	both_active();
	settle();

	rc[1].silent = true;
	rc[2].silent = true;
	pump(5000);
	ASSERT_EQ(RxState::Fallback, state_of(bin(1)));
	ASSERT_EQ(RxState::Fallback, state_of(bin(2)));
	auto row = row_of(bin(1));
	EXPECT_EQ("Default 8.00 kg/ha", row.now);
	EXPECT_EQ("Bin 1: no rate from Source 1, so it's on its default rate. Check the rate source.", row.hint);
	row = row_of(bin(2));
	EXPECT_EQ("Own rate", row.now) << "158 and no default: handed back";
	EXPECT_EQ("Bin 2: no rate from Source 2, so it uses its own rate. Check the rate source.", row.hint);
}

TEST_F(RateImplement, NowAndHintForNo158)
{
	start({ .bins = { { .ddi = 1 } } });
	set_rate(1, 50000); // 5 L/ha
	pump(3000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));
	settle();

	rc[1].silent = true;
	pump(5000);
	ASSERT_EQ(RxState::Fallback, state_of(bin(1)));
	auto row = row_of(bin(1));
	EXPECT_EQ("Last 5.00 L/ha", row.now);
	EXPECT_EQ("Bin 1: no rate from Source 1, so it keeps the last rate. Check the rate source.", row.hint);

	set_rate(1, 50000);
	pump(2000);
	vr_off(1);
	pump(3000);
	row = row_of(bin(1));
	EXPECT_EQ("Last 5.00 L/ha", row.now) << "handed back without a 158 or a default";
	EXPECT_EQ("Bin 1: the implement can't turn rate control off, so it keeps the last rate. Set its rate on its screen.", row.hint);
}

TEST_F(RateImplement, FormatRateInTheVtUnits)
{
	EXPECT_EQ("100 kg/ha", MyTCServer::format_rate(6, 10000, 0xFF));
	EXPECT_EQ("89.2 lb/ac", MyTCServer::format_rate(6, 10000, 0x11)) << "mass lb, area acres";
	EXPECT_EQ("150 L/ha", MyTCServer::format_rate(1, 1500000, 0xFF));
	EXPECT_EQ("16.0 gal/ac", MyTCServer::format_rate(1, 1500000, 0x18)) << "volume US gal, area acres";
	EXPECT_EQ("13.4 imp gal/ac", MyTCServer::format_rate(1, 1500000, 0x14)) << "volume imperial gal, area acres";
	EXPECT_EQ("0.50 L/ha", MyTCServer::format_rate(1, 5000, 0x00)) << "metric";
	EXPECT_EQ("1.00 L/ha", MyTCServer::format_rate(1, 10000, 0xFF)) << "PROTOCOL.md: 1 L/ha = 10000";
	EXPECT_EQ("70000/ha", MyTCServer::format_rate(11, 7000, 0xFF)) << "count, 0.001 /m2 per bit";
	EXPECT_EQ("28328/ac", MyTCServer::format_rate(11, 7000, 0x10)) << "count, acres";
}

// The warning line names the first problem; once it's fixed, the next one shows.
TEST_F(RateImplement, WarningLineShowsTheFirstProblem)
{
	start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true } } });
	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 1, RateAssignMode::Source, 3)); // source 3 isn't announced
	set_implement_keeps(bin(1), DDI_RX_STATE, 0);
	set_rate(1, 1000);
	pump(5000);
	ASSERT_EQ(RxState::Refused, state_of(bin(1)));
	EXPECT_EQ(row_of(bin(1)).hint, warning()) << "a row's hint first";

	set_implement_keeps(bin(1), DDI_RX_STATE, -1);
	EXPECT_TRUE(tc->ask_again(clientNAME.get_full_name(), bin(1), 6));
	pump(4000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ("Bin 2: Source 3 not available", warning()) << "then the setup problem";

	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 1, RateAssignMode::Auto));
	EXPECT_EQ("", warning());
}

// An element turned off on the implement (158 = 3, not installed) is "Disabled", not "Refused": Ask again can't undo it.
TEST_F(RateImplement, NotInstalledShowsDisabled)
{
	start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true } } });
	set_implement_keeps(bin(2), DDI_RX_STATE, 3);
	set_rate(1, 1000);
	set_rate(2, 500);
	pump(5000);
	ASSERT_EQ(RxState::Active, state_of(bin(1)));

	const auto row = row_of(bin(2));
	EXPECT_TRUE(row.notInstalled);
	EXPECT_EQ("Disabled", row.now);
	EXPECT_EQ("Bin 2: turned off on the implement. Turn it on there.", row.hint);
	EXPECT_FALSE(row.canAskAgain);
	EXPECT_EQ(row.hint, warning());
	EXPECT_EQ(0u, tc->ask_again_all()) << "nothing to ask again";

	set_implement_keeps(bin(2), DDI_RX_STATE, -1); // turned on again on the implement
	set_implement_state(bin(2), DDI_RX_STATE, 0);
	pump(3000);
	EXPECT_NE("Disabled", row_of(bin(2)).now);
}

// #168: a page shows a pressed row's hint, so a row that needs a source has its own, while the warning line keeps its
// order (Bin 1's refusal first).
TEST_F(RateImplement, RowWithASetupProblemHasItsOwnHint)
{
	start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true } } });
	tc->update_rate_channel_info(3, 1, "Product 3"); // a second volume source: Bin 2 on Auto finds two
	rc[3].ddi = 1;
	set_implement_keeps(bin(1), DDI_RX_STATE, 0);
	set_rate(1, 1000);
	pump(5000);
	ASSERT_EQ(RxState::Refused, state_of(bin(1)));

	EXPECT_EQ("Bin 2: choose a source", row_of(bin(2)).hint);
	EXPECT_EQ(row_of(bin(1)).hint, warning()) << "the refusal still comes first";
	EXPECT_NE(row_of(bin(1)).hint, row_of(bin(2)).hint);

	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 1, RateAssignMode::Source, 4)); // source 4 isn't announced
	EXPECT_EQ("Bin 2: Source 4 not available", row_of(bin(2)).hint);
	EXPECT_EQ(row_of(bin(1)).hint, warning()) << "the refusal still comes first";

	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 1, RateAssignMode::Source, 3));
	EXPECT_EQ("", row_of(bin(2)).hint) << "an available source chosen: no hint";
}

// ---- The Auto rule: Auto never puts two elements of one type on one source ----

class RateAutoRule : public RateImplement
{
protected:
	// Two mass bins and only one mass source (channel 1): start() announced channel 2 too, so take it away.
	void two_mass_bins_one_source()
	{
		start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 6, .own158 = true } } });
		ASSERT_FALSE(HasFatalFailure());
		tc->update_rate_channel_info(2, 0, "");
		rc[2].ddi = 0;
		set_rate(1, 1000);
		pump(4000);
	}
};

TEST_F(RateAutoRule, TwoSameTypeBinsOnAutoWithOneSourceMatchNone)
{
	two_mass_bins_one_source();
	ASSERT_FALSE(HasFatalFailure());

	const auto commands = take_commands_in_order();
	EXPECT_EQ(0u, count_to(commands, bin(1), 6)) << "no setpoint for bin 1";
	EXPECT_EQ(0u, count_to(commands, bin(2), 6)) << "no setpoint for bin 2";
	for (std::size_t i = 1; i <= 2; i++)
	{
		const auto row = row_of(bin(i));
		EXPECT_EQ(0, row.resolved) << "bin " << i;
		EXPECT_EQ(1, row.autoCandidates) << "bin " << i << ": one source of its type";
		EXPECT_EQ(AutoBlock::SameTypeAuto, row.autoBlock) << "bin " << i;
		EXPECT_EQ("Bin " + std::to_string(i) + ": choose a source", row.hint);
	}
	EXPECT_EQ("Bin 1: choose a source", warning());
}

TEST_F(RateAutoRule, SecondSourceOfTheTypeKeepsThemUnassigned)
{
	two_mass_bins_one_source();
	ASSERT_FALSE(HasFatalFailure());
	tc->update_rate_channel_info(2, 6, "Product 2");
	rc[2].ddi = 6;
	set_rate(2, 500);
	pump(3000);

	const auto commands = take_commands_in_order();
	EXPECT_EQ(0u, count_to(commands, bin(1), 6));
	EXPECT_EQ(0u, count_to(commands, bin(2), 6));
	for (std::size_t i = 1; i <= 2; i++)
	{
		const auto row = row_of(bin(i));
		EXPECT_EQ(0, row.resolved) << "bin " << i;
		EXPECT_EQ(AutoBlock::SeveralSources, row.autoBlock) << "bin " << i;
		EXPECT_EQ("Bin " + std::to_string(i) + ": choose a source", row.hint);
	}
}

TEST_F(RateAutoRule, OneBinChosenLeavesTheOtherWithAlreadyFeeds)
{
	two_mass_bins_one_source();
	ASSERT_FALSE(HasFatalFailure());
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::Source, 1));
	pump(4000);

	EXPECT_EQ(RxState::Active, state_of(bin(1))) << "the chosen bin gets the source";
	const auto commands = take_commands_in_order();
	EXPECT_LE(1u, count(commands, bin(1), 6, 1000));
	EXPECT_EQ(0u, count_to(commands, bin(2), 6)) << "the other stays without a source";

	const auto row = row_of(bin(2));
	EXPECT_EQ(0, row.resolved);
	EXPECT_EQ(AutoBlock::SourceTaken, row.autoBlock);
	EXPECT_EQ("Bin 1", row.takenBy);
	EXPECT_EQ("Bin 2: Source 1 already feeds Bin 1", row.hint);
	EXPECT_EQ("Bin 2: Source 1 already feeds Bin 1", warning());
	EXPECT_EQ("", row_of(bin(1)).hint);
}

TEST_F(RateAutoRule, OtherBinSetToNoneLetsTheAutoBinMatch)
{
	two_mass_bins_one_source();
	ASSERT_FALSE(HasFatalFailure());
	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 6, RateAssignMode::None));
	pump(4000);

	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	const auto row = row_of(bin(1));
	EXPECT_EQ(RateAssignMode::Auto, row.mode);
	EXPECT_EQ(1, row.resolved);
	EXPECT_EQ(AutoBlock::None, row.autoBlock);
	EXPECT_EQ("", warning());
}

TEST_F(RateAutoRule, ChoosingBothOnOneSourceIsTaken)
{
	two_mass_bins_one_source();
	ASSERT_FALSE(HasFatalFailure());
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::Source, 1));
	ASSERT_EQ(RateAssignResult::Done, assign(bin(2), 6, RateAssignMode::Source, 1)) << "the operator's group: never refused";
	pump(4000);

	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(RxState::Active, state_of(bin(2)));
	EXPECT_EQ(1, row_of(bin(2)).resolved);
	EXPECT_EQ("", warning());
}

// ---- Auto while applying, and two implements ----

// The front tank is the implement on the bus; the seeder is a second one the TC knows by its pool only (it answers nothing).
class RateAutoApplying : public RateAutoRule
{
protected:
	void TearDown() override
	{
		if (seederCF)
		{
			isobus::CANNetworkManager::CANNetwork.deactivate_control_function(seederCF);
			std::error_code ec;
			const std::filesystem::path path(Settings::get_filename_path(std::to_string(seeder_name()) + "/rate_assignments.json"));
			std::filesystem::remove(path, ec);
			std::filesystem::remove(path.parent_path(), ec);
		}
		RateAutoRule::TearDown();
	}

	// One mass bin on Auto, on the only mass source's rate, its section on.
	void tank_applying()
	{
		start({ .bins = { { .ddi = 6, .own158 = true } }, .boom161 = true });
		ASSERT_FALSE(HasFatalFailure());
		set_rate(1, 1000);
		pump(4000);
		ASSERT_EQ(RxState::Active, tank().rxState);
		set_applying(true);
		ASSERT_TRUE(tank().applying);
		settle();
	}

	void connect_seeder()
	{
		isobus::NAME name = clientNAME;
		name.set_identity_number(3);
		auto &network = isobus::CANNetworkManager::CANNetwork;
		if (!seederCF)
		{
			seederCF = network.create_internal_control_function(name, 1, 0x81);
			for (int i = 0; i < 500 && !seederCF->get_address_valid(); i++)
			{
				step();
			}
		}
		ASSERT_TRUE(seederCF->get_address_valid());
		std::vector<std::uint8_t> binaryPool;
		build_rate_pool({ .bins = { { .ddi = 6, .own158 = true, .name = "Seeder" } } }, name)->generate_binary_object_pool(binaryPool);
		ASSERT_TRUE(tc->store_device_descriptor_object_pool(seederCF, binaryPool, false));
		isobus::TaskControllerServer::ObjectPoolActivationError activationError;
		isobus::TaskControllerServer::ObjectPoolErrorCodes poolError;
		std::uint16_t parentObject = 0;
		std::uint16_t faultyObject = 0;
		ASSERT_TRUE(tc->activate_object_pool(seederCF, activationError, poolError, parentObject, faultyObject));
		pump(2500);
		ASSERT_EQ(2u, tc->get_rate_assignments().rows.size());
	}

	std::uint64_t seeder_name() const
	{
		return seederCF->get_NAME().get_full_name();
	}

	RateAssignmentRow row_for(std::uint64_t name)
	{
		for (const auto &row : tc->get_rate_assignments().rows)
		{
			if (row.clientName == name)
			{
				return row;
			}
		}
		ADD_FAILURE() << "no row for " << name;
		return RateAssignmentRow{};
	}

	RateAssignmentRow tank()
	{
		return row_for(clientNAME.get_full_name());
	}

	std::shared_ptr<isobus::InternalControlFunction> seederCF;
};

TEST_F(RateAutoApplying, SecondImplementConnectingKeepsTheSourceUntilStopped)
{
	tank_applying();
	ASSERT_FALSE(HasFatalFailure());
	connect_seeder();
	ASSERT_FALSE(HasFatalFailure());

	EXPECT_EQ(1, tank().resolved) << "applying: keeps its source";
	EXPECT_EQ(RxState::Active, tank().rxState);
	EXPECT_EQ(0u, count_to(take_commands_in_order(), bin(1), DDI_RX_STATE)) << "nothing sent to 158";
	EXPECT_EQ("Bin 1 (1): choose a source. It keeps Source 1 until it stops applying", tank().hint);
	EXPECT_EQ(0, row_for(seeder_name()).resolved) << "never two on one source";
	EXPECT_EQ("Seeder (2): choose a source", row_for(seeder_name()).hint);

	set_applying(false);
	EXPECT_EQ(0, tank().resolved) << "stopped: the Auto rule again";
	EXPECT_EQ("Bin 1 (1): choose a source", tank().hint);
	EXPECT_EQ(1u, count(take_commands_in_order(), bin(1), DDI_RX_STATE, 0)) << "handed back";
}

TEST_F(RateAutoApplying, NotApplyingLeavesTheSourceAtOnce)
{
	tank_applying();
	ASSERT_FALSE(HasFatalFailure());
	set_applying(false);
	connect_seeder();
	ASSERT_FALSE(HasFatalFailure());
	EXPECT_EQ(0, tank().resolved);
	EXPECT_EQ(0, row_for(seeder_name()).resolved);

	tc->on_client_timeout(seederCF);
	pump(2000);
	EXPECT_EQ(1, tank().resolved) << "alone again: the only mass element";
	EXPECT_EQ(RxState::Active, tank().rxState);
}

TEST_F(RateAutoApplying, SecondImplementGoneWhileApplyingChangesNothing)
{
	tank_applying();
	ASSERT_FALSE(HasFatalFailure());
	connect_seeder();
	ASSERT_FALSE(HasFatalFailure());
	tc->on_client_timeout(seederCF);
	pump(1000);
	EXPECT_EQ("", tank().hint);
	set_applying(false);
	EXPECT_EQ(1, tank().resolved);
	EXPECT_EQ(0u, count_to(take_commands_in_order(), bin(1), DDI_RX_STATE)) << "on its source all the time";
}

TEST_F(RateAutoApplying, SourceChosenForAnotherElementIsGivenUp)
{
	tank_applying();
	ASSERT_FALSE(HasFatalFailure());
	connect_seeder();
	ASSERT_FALSE(HasFatalFailure());
	ASSERT_EQ(1, tank().resolved);
	ASSERT_EQ(RateAssignResult::Done, tc->set_rate_assignment(seeder_name(), bin(1), 6, RateAssignMode::Source, 1));
	pump(1000);
	EXPECT_EQ(0, tank().resolved) << "both would get its rate";
	EXPECT_EQ(1, row_for(seeder_name()).resolved);
	EXPECT_EQ("Bin 1 (1): Source 1 already feeds Seeder (2)", tank().hint);
}

TEST_F(RateAutoApplying, SecondSourceOfTheTypeKeepsTheSourceUntilStopped)
{
	tank_applying();
	ASSERT_FALSE(HasFatalFailure());
	tc->update_rate_channel_info(2, 6, "Product 2");
	pump(2000);
	EXPECT_EQ(1, tank().resolved);
	EXPECT_EQ(0u, count_to(take_commands_in_order(), bin(1), DDI_RX_STATE));

	set_applying(false);
	EXPECT_EQ(0, tank().resolved);
	EXPECT_EQ("Bin 1: choose a source", tank().hint);
}

TEST_F(RateAutoApplying, SourceGoneIsNotKept)
{
	tank_applying();
	ASSERT_FALSE(HasFatalFailure());
	rc[1].silent = true;
	tc->update_rate_channel_info(1, 0, "");
	pump(1000);
	EXPECT_EQ(0, tank().resolved);
}

TEST_F(RateAutoApplying, SourceIsTakenWhileApplying)
{
	start({ .bins = { { .ddi = 6, .own158 = true } }, .boom161 = true });
	ASSERT_FALSE(HasFatalFailure());
	tc->update_rate_channel_info(1, 0, "");
	set_applying(true);
	ASSERT_EQ(0, tank().resolved);
	tc->update_rate_channel_info(1, 6, "Product 1"); // RC started in the middle of a pass
	set_rate(1, 1000);
	pump(3000);
	EXPECT_EQ(1, tank().resolved);
	EXPECT_EQ(RxState::Active, tank().rxState);
}

// ---- Auto after RC or the TC has restarted ----

// RC's first words after it starts are "channel 1 not in use"; every channel's info follows once it has the implement list.
class RateAutoRestart : public RateAutoApplying
{
protected:
	// The five channels' types, as RC announces them in one go.
	void announce(const std::array<std::uint16_t, MyTCServer::MAX_RATE_CHANNELS> &ddis)
	{
		for (std::size_t i = 0; i < ddis.size(); i++)
		{
			const auto channel = static_cast<std::uint8_t>(i + 1);
			tc->update_rate_channel_info(channel, ddis[i], ddis[i] != 0 ? "Product " + std::to_string(channel) : "");
		}
	}

	// RC closes; nothing from it for 5 s.
	void rc_closes()
	{
		for (auto &channel : rc)
		{
			channel.second.silent = true;
		}
		pump(5000);
	}

	void rc_first_words()
	{
		tc->update_rate_channel_info(1, 0, "");
		EXPECT_EQ(0, tank().resolved) << "only channel 1 has been heard";
		pump(200);
		EXPECT_EQ(0, tank().resolved);
	}

	void rc_restart_with_two_sources(bool applying)
	{
		start({ .bins = { { .ddi = 6, .own158 = true } }, .boom161 = true });
		ASSERT_FALSE(HasFatalFailure());
		announce({ 6, 6, 0, 0, 0 });
		set_applying(applying);
		ASSERT_EQ(applying, tank().applying);
		ASSERT_EQ(0, tank().resolved);
		rc_closes();
		settle();

		rc_first_words();
		announce({ 6, 6, 0, 0, 0 });
		EXPECT_EQ(0, tank().resolved);
		pump(4000);
		EXPECT_EQ(0, tank().resolved);
		EXPECT_EQ("Bin 1: choose a source", tank().hint);
		EXPECT_EQ(0u, count_to(take_commands_in_order(), bin(1), DDI_RX_STATE)) << "left on its own rate";
	}

	// One mass bin on Auto, its section on; RC not heard yet (the TC has just started).
	void tank_applying_without_rc()
	{
		connect(build_rate_pool({ .bins = { { .ddi = 6, .own158 = true } }, .boom161 = true }, clientNAME), 1);
		ASSERT_FALSE(HasFatalFailure());
		set_applying(true);
		ASSERT_TRUE(tank().applying);
		ASSERT_EQ(0, tank().resolved);
	}
};

TEST_F(RateAutoRestart, RcRestartWithTwoSourcesOfTheTypeTakesNeitherWhileApplying)
{
	rc_restart_with_two_sources(true);
}

TEST_F(RateAutoRestart, RcRestartWithTwoSourcesOfTheTypeTakesNeitherWhenStopped)
{
	rc_restart_with_two_sources(false);
}

TEST_F(RateAutoRestart, RcRestartWithOneSourceGetsItBackWhileApplying)
{
	tank_applying();
	ASSERT_FALSE(HasFatalFailure());
	rc_closes();
	rc_first_words();
	announce({ 6, 1, 0, 0, 0 });
	EXPECT_EQ(1, tank().resolved) << "at once, when the last channel is in";
	set_rate(1, 1000);
	pump(3000);
	EXPECT_EQ(RxState::Active, tank().rxState);
}

// A type RC had before it closed (or from before its settings were changed) is not a source any more.
TEST_F(RateAutoRestart, ChannelNotAnnouncedAgainIsForgotten)
{
	start({ .bins = { { .ddi = 6, .own158 = true } }, .boom161 = true });
	ASSERT_FALSE(HasFatalFailure());
	announce({ 6, 6, 0, 0, 0 });
	rc_closes();
	rc_first_words();
	pump(4000);
	EXPECT_EQ(0, tank().resolved) << "channel 2 is from before the restart";
	EXPECT_EQ(0, tank().autoCandidates);
}

// Too quick to be seen by its silence: the app sees the new port.
TEST_F(RateAutoRestart, QuickRcRestartWaitsToo)
{
	start({ .bins = { { .ddi = 6, .own158 = true } }, .boom161 = true });
	ASSERT_FALSE(HasFatalFailure());
	announce({ 6, 6, 0, 0, 0 });
	ASSERT_EQ(0, tank().resolved);
	tc->on_rate_controller_restarted();
	rc_first_words();
	announce({ 6, 6, 0, 0, 0 });
	pump(3000);
	EXPECT_EQ(0, tank().resolved);
}

TEST_F(RateAutoRestart, TcRestartWithTwoSourcesOfTheTypeTakesNeither)
{
	tank_applying_without_rc();
	ASSERT_FALSE(HasFatalFailure());
	tc->update_rate_channel_info(1, 6, "Product 1");
	EXPECT_EQ(0, tank().resolved) << "the other channels aren't known yet";
	pump(1000); // RC repeats its channels at different times
	EXPECT_EQ(0, tank().resolved);
	tc->update_rate_channel_info(2, 6, "Product 2");
	tc->update_rate_channel_info(3, 0, "");
	tc->update_rate_channel_info(4, 0, "");
	tc->update_rate_channel_info(5, 0, "");
	pump(3000);
	EXPECT_EQ(0, tank().resolved);
	EXPECT_EQ("Bin 1: choose a source", tank().hint);
}

TEST_F(RateAutoRestart, TcRestartWithOneSourceTakesItWhileApplying)
{
	tank_applying_without_rc();
	ASSERT_FALSE(HasFatalFailure());
	announce({ 6, 1, 1, 0, 0 });
	EXPECT_EQ(1, tank().resolved);
}

// A sender that announces only the channels it uses.
TEST_F(RateAutoRestart, SenderWithoutAllChannelsIsTakenAfterTheWait)
{
	tank_applying_without_rc();
	ASSERT_FALSE(HasFatalFailure());
	tc->update_rate_channel_info(1, 6, "Product 1");
	pump(2000);
	EXPECT_EQ(0, tank().resolved);
	pump(1000);
	EXPECT_EQ(1, tank().resolved);
}

TEST_F(RateAutoRestart, ChosenSourceDoesNotWait)
{
	start({ .bins = { { .ddi = 6, .own158 = true } }, .boom161 = true });
	ASSERT_FALSE(HasFatalFailure());
	announce({ 6, 6, 0, 0, 0 });
	ASSERT_EQ(RateAssignResult::Done, assign(bin(1), 6, RateAssignMode::Source, 2));
	rc_closes();
	tc->update_rate_channel_info(1, 0, "");
	EXPECT_EQ(2, tank().resolved);
	announce({ 6, 6, 0, 0, 0 });
	EXPECT_EQ(2, tank().resolved);
}

TEST_F(RateAutoRule, OtherTypeIsNotCounted)
{
	start({ .bins = { { .ddi = 6, .own158 = true }, { .ddi = 1, .own158 = true } } });
	ASSERT_FALSE(HasFatalFailure());
	set_rate(1, 1000);
	set_rate(2, 400);
	pump(4000);

	EXPECT_EQ(RxState::Active, state_of(bin(1)));
	EXPECT_EQ(RxState::Active, state_of(bin(2)));
	EXPECT_EQ(AutoBlock::None, row_of(bin(1)).autoBlock);
	EXPECT_EQ("", warning());
}

// One implement with DDI 116 (settable) and DDI 271 (not settable) as totals on its boom, collected per AgOpenGPS field.
class TotalsImplement : public ImplementOnBus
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
			std::lock_guard<std::mutex> lock(commandsMutex);
			taskTotals = { { BOOM_ELEMENT_NUMBER, 116 } };
		}
		connect(build_totals_pool(), 2);
	}

	std::shared_ptr<isobus::DeviceDescriptorObjectPool> build_totals_pool()
	{
		auto pool = std::make_shared<isobus::DeviceDescriptorObjectPool>(3);
		const std::array<std::uint8_t, 7> localization = { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF };
		bool ok = pool->add_device("Test implement", "1.0", "1", "TEST1", localization, {}, clientNAME.get_full_name());
		ok = ok && pool->add_device_element("Device", 0, 0, Element::Type::Device, DEVICE_ELEMENT_ID);
		ok = ok && pool->add_device_element("Boom", BOOM_ELEMENT_NUMBER, DEVICE_ELEMENT_ID, Element::Type::Function, BOOM_ID);
		for (std::uint8_t i = 0; i < 2; i++)
		{
			ok = ok && pool->add_device_element("Section", static_cast<std::uint16_t>(BOOM_ELEMENT_NUMBER + 1 + i), BOOM_ID, Element::Type::Section, SECTION_ID + i);
		}

		std::uint16_t nextId = PROCESS_DATA_ID;
		auto add_process_data = [&](std::uint16_t ddi, bool settable, Trigger trigger) {
			const std::uint16_t id = nextId++;
			const std::uint8_t properties = settable ? static_cast<std::uint8_t>(Properties::Settable) : 0;
			ok = ok && pool->add_device_process_data("PD", ddi, isobus::NULL_OBJECT_ID, properties, static_cast<std::uint8_t>(trigger), id);
			std::static_pointer_cast<Element>(pool->get_object_by_id(BOOM_ID))->add_reference_to_child_object(id);
		};
		add_process_data(160, true, Trigger::OnChange);
		add_process_data(290, true, Trigger::OnChange);
		add_process_data(116, true, Trigger::Total);
		add_process_data(271, false, Trigger::Total);
		EXPECT_TRUE(ok) << "could not build the pool";
		return pool;
	}

	std::int32_t implement_state(std::uint16_t element, std::uint16_t ddi)
	{
		std::lock_guard<std::mutex> lock(commandsMutex);
		apply_due_reset();
		return implementState[{ element, ddi }];
	}

	// Picks an office task on the open field that has this DDI 116 total for the implement
	void pick_office_task(std::int32_t total)
	{
		const TaskDevice device = tc->get_task_store().devices.front();
		tc->set_office_folder("0001_a");
		const auto visit = tc->current_visit();
		ASSERT_TRUE(visit.has_value());
		ASSERT_TRUE(tc->move_visit(*visit, OfficeLink{ "0001_a", "TSK1", "Spraying", { { device.name, device.structureLabel, BOOM_ELEMENT_NUMBER, 116, total } } }));
	}

	// What the store holds for DDI 116 on the boom in the last period of the last task.
	std::int32_t stored_116()
	{
		const auto tasks = tc->get_task_store().tasks;
		if (tasks.empty())
		{
			return -1;
		}
		for (const auto &total : tasks.back().periods.back().values)
		{
			if (BOOM_ELEMENT_NUMBER == total.element && 116 == total.ddi)
			{
				return total.value;
			}
		}
		return -1;
	}
};

TEST_F(TotalsImplement, TheTcAnnouncesDocumentation)
{
	EXPECT_TRUE(client->get_connected_tc_option_supported(isobus::TaskControllerClient::ServerOptions::SupportsDocumentation));
}

TEST_F(TotalsImplement, TotalsFollowTheField)
{
	tc->set_open_field("North");
	pump(1500);
	set_implement_state(BOOM_ELEMENT_NUMBER, 116, 1234);
	tc->set_open_field("");
	pump(1500);
	EXPECT_EQ(1234, stored_116()) << "the total at the end of the field";
	const TaskPeriod period = tc->get_task_store().tasks.front().periods.front();
	ASSERT_EQ(1u, period.allocations.size());
	EXPECT_EQ(0u, period.allocations[0].device);
	EXPECT_EQ(period.stop, period.allocations[0].stop);

	set_implement_state(BOOM_ELEMENT_NUMBER, 116, 0);
	tc->set_open_field("North");
	pump(2000);
	EXPECT_EQ(1234, implement_state(BOOM_ELEMENT_NUMBER, 116)) << "put back when the field is opened again";
	for (const auto &command : take_commands_in_order())
	{
		EXPECT_NE(271, command.ddi) << "a total that can't be set is never commanded";
	}
}

TEST_F(TotalsImplement, AnImplementThatLeavesEndsItsAllocation)
{
	tc->set_open_field("North");
	pump(1500);
	TaskPeriod period = tc->get_task_store().tasks.front().periods.front();
	ASSERT_EQ(1u, period.allocations.size());
	EXPECT_TRUE(period.allocations[0].stop.empty());

	const auto partnerCF = tc->get_clients().begin()->first;
	tc->on_client_timeout(partnerCF);
	period = tc->get_task_store().tasks.front().periods.front();
	ASSERT_EQ(1u, period.allocations.size());
	EXPECT_FALSE(period.allocations[0].stop.empty());
	EXPECT_TRUE(period.stop.empty());
}

// A late main loop: the bit changed, but the stack has not sent the status yet, so no final request may go out.
TEST_F(TotalsImplement, FinalRequestsWaitForTheStatus)
{
	tc->set_open_field("North");
	pump(1500);
	tc->set_open_field("");
	tc->update_task_totals();
	tc->request_measurement_commands();
	const std::uint32_t before = value_requests();
	for (int i = 0; i < 150; i++)
	{
		step();
		tc->update_task_totals();
	}
	EXPECT_EQ(before, value_requests());
	EXPECT_TRUE(totals_active_seen());

	pump(2500);
	EXPECT_GT(value_requests(), before);
	EXPECT_FALSE(totals_active_seen());
	EXPECT_FALSE(tc->get_task_store().tasks.front().periods.back().stop.empty());
}

TEST_F(TotalsImplement, TheTotalsBitCanStayOnWithAClosedField)
{
	tc->set_open_field("");
	pump(1000);
	ASSERT_FALSE(totals_active_seen());
	tc->set_totals_active_without_task(true);
	pump(1000);
	EXPECT_TRUE(totals_active_seen());
	tc->set_totals_active_without_task(false);
	pump(1000);
	EXPECT_FALSE(totals_active_seen());
}

TEST_F(TotalsImplement, AReconnectedImplementGetsItsTotalBack)
{
	tc->set_open_field("North");
	pump(1500);
	set_implement_state(BOOM_ELEMENT_NUMBER, 116, 1234);
	pump(TaskTotals::POLL_INTERVAL_MS + 1000);
	ASSERT_EQ(1234, stored_116()) << "the poll took the total";

	const auto partnerCF = tc->get_clients().begin()->first;
	std::vector<std::uint8_t> binaryPool;
	build_totals_pool()->generate_binary_object_pool(binaryPool);
	isobus::TaskControllerServer::ObjectPoolActivationError activationError;
	isobus::TaskControllerServer::ObjectPoolErrorCodes poolError;
	std::uint16_t parentObject = 0;
	std::uint16_t faultyObject = 0;
	tc->on_client_timeout(partnerCF);
	set_implement_state(BOOM_ELEMENT_NUMBER, 116, 0);
	tc->store_device_descriptor_object_pool(partnerCF, binaryPool, false);
	ASSERT_TRUE(tc->activate_object_pool(partnerCF, activationError, poolError, parentObject, faultyObject));
	pump(2000);
	EXPECT_EQ(1234, implement_state(BOOM_ELEMENT_NUMBER, 116));
}

// The changed status waits the stack's interval after the last one; an implement that reads the bit in a 100 ms loop still has to get its set after it acts on the bit.
TEST_F(TotalsImplement, AnImplementThatReadsTheBitLateGetsItsTotalBack)
{
	tc->set_open_field("North");
	pump(1500);
	set_implement_state(BOOM_ELEMENT_NUMBER, 116, 1234);
	tc->set_open_field("");
	pump(1500);
	ASSERT_EQ(1234, stored_116());

	set_notice_delay(100);
	const std::uint32_t frames = status_frames();
	for (int i = 0; i < 300 && status_frames() == frames; i++)
	{
		pump(10);
	}
	ASSERT_NE(frames, status_frames());
	tc->set_open_field("North");
	pump(2000);
	EXPECT_EQ(1234, implement_state(BOOM_ELEMENT_NUMBER, 116));
	EXPECT_TRUE(tc->take_refused_restores().empty());
	pump(TaskTotals::POLL_INTERVAL_MS + 1000);
	EXPECT_EQ(1234, stored_116());
}

// Busy statuses go out every 200 ms while the stack handles another client's commands; they must not hold the totals back.
TEST_F(TotalsImplement, BusyStatusesDontHoldTheTotalBack)
{
	tc->set_open_field("North");
	pump(1500);
	set_implement_state(BOOM_ELEMENT_NUMBER, 116, 1234);
	tc->set_open_field("");
	pump(1500);
	ASSERT_EQ(1234, stored_116());

	tc->set_open_field("North");
	for (int i = 0; i < 15; i++)
	{
		pump(200);
		tc->set_command_busy(i % 2 == 0);
	}
	EXPECT_EQ(1234, implement_state(BOOM_ELEMENT_NUMBER, 116));
	tc->set_command_busy(false);
	pump(500);
	EXPECT_TRUE(tc->take_refused_restores().empty());
}

TEST_F(TotalsImplement, PickingAnOfficeTaskMidWorkSendsNothing)
{
	tc->set_open_field("North");
	pump(2000);
	set_implement_state(BOOM_ELEMENT_NUMBER, 116, 300);
	const auto measurements = running_measurements();
	EXPECT_FALSE(measurements.empty());
	take_commands_in_order();

	pick_office_task(1000);
	ASSERT_FALSE(HasFatalFailure());
	pump(5000);
	for (const Command &command : take_commands_in_order())
	{
		EXPECT_NE(116, command.ddi);
	}
	EXPECT_EQ(300, implement_state(BOOM_ELEMENT_NUMBER, 116));
	EXPECT_EQ(1300, stored_116());
	EXPECT_TRUE(totals_active_seen());
	EXPECT_EQ(measurements, running_measurements());
}

TEST_F(TotalsImplement, PickingAnOfficeTaskBeforeTheWorkSetsItsTotals)
{
	tc->set_open_field("North");
	pump(2000);
	const auto measurements = running_measurements();
	take_commands_in_order();

	pick_office_task(1000);
	ASSERT_FALSE(HasFatalFailure());
	pump(5000);
	EXPECT_EQ(1u, count(take_commands_in_order(), BOOM_ELEMENT_NUMBER, 116, 1000));
	EXPECT_EQ(1000, implement_state(BOOM_ELEMENT_NUMBER, 116));
	EXPECT_EQ(1000, stored_116());
	EXPECT_TRUE(totals_active_seen());
	EXPECT_EQ(measurements, running_measurements());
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

// The operator switches the implement to automatic on its own terminal
TEST_P(SectionOverrides, ImplementGoingToAutomaticGetsTheDemand)
{
	enable_auto();
	set_implement_state(BOOM_ELEMENT_NUMBER, 160, 0);
	pump(2000);
	demand_all_on();
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "demand while the implement is in manual";

	set_implement_state(BOOM_ELEMENT_NUMBER, 160, 1);
	client->on_value_changed_trigger(BOOM_ELEMENT_NUMBER, 160);
	pump(100);
	EXPECT_EQ(ALL_ON, take_commands()) << "the unchanged demand";
}

TEST_P(SectionOverrides, LostDemandTurnsEverySectionOffOnce)
{
	const auto pump_checked = [this](std::uint32_t ms) {
		for (std::uint32_t i = 0; i < ms / 10; i++)
		{
			tc->check_section_demand_lost();
			pump(10);
		}
	};
	enable_auto();
	demand_all_on();
	pump_checked(1500);
	EXPECT_EQ(ALL_ON, take_commands()) << "a short gap changes nothing";
	demand_all_on();
	pump_checked(1500);
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "the demand still arrives";

	pump_checked(1000);
	EXPECT_EQ(ALL_OFF, take_commands()) << "2 s without demand";
	pump_checked(3000);
	EXPECT_EQ(std::set<Command>{}, take_commands()) << "only once";

	demand_all_on();
	EXPECT_EQ(ALL_ON, take_commands()) << "the demand is back";
}

TEST_P(SectionOverrides, StoppingTurnsSectionsOffThenGoesToManual)
{
	enable_auto();
	demand_all_on();
	take_commands_in_order();

	EXPECT_TRUE(tc->release_implements());
	pump(100);
	const std::vector<Command> commands = take_commands_in_order();
	std::set<Command> expected = ALL_OFF;
	expected.insert({ 1, 160, 0 });
	EXPECT_EQ(expected, std::set<Command>(commands.begin(), commands.end()));
	ASSERT_FALSE(commands.empty());
	EXPECT_EQ((Command{ 1, 160, 0 }), commands.back()) << "manual comes last";
}

TEST_P(SectionOverrides, StoppingWhileManualSendsNothing)
{
	enable_auto();
	tc->update_section_control_enabled(false);
	pump(100);
	take_commands();

	EXPECT_FALSE(tc->release_implements());
	pump(100);
	EXPECT_EQ(std::set<Command>{}, take_commands());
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

// The plough and the spreader report DDI 161 on their device element: that must not take the sections off their own
// elements, which the per-element setpoints (DDI 141) and the Sections page use
TEST(SectionElements, ConditionReportedOnTheDeviceKeepsTheSectionElements)
{
	ClientState state;
	state.set_number_of_sections(3);
	state.set_element_number_for_section(0, 2);
	state.set_element_number_for_section(1, 3);
	for (std::uint8_t section = 0; section < 3; ++section)
	{
		state.note_section_reported_by(section, 0);
	}
	EXPECT_EQ(2, state.get_element_number_for_section(0));
	EXPECT_EQ(3, state.get_element_number_for_section(1));
	EXPECT_EQ(0, state.get_element_number_for_section(2)) << "no element of its own: the reporting one";

	state.note_section_reported_by(2, 7);
	EXPECT_EQ(7, state.get_element_number_for_section(2)) << "a section without its own element takes the reporting boom";
}

// ISO 11783-10 6.8 b): the next request goes only after the answer to the previous one
TEST(GeometryRequests, OneRequestAtATime)
{
	ClientState state;
	state.queue_geometry_command({ 67, 0, false });
	state.queue_geometry_command({ 67, 1, false });
	const auto first = state.next_geometry_command(10000);
	ASSERT_TRUE(first.send);
	EXPECT_EQ((GeometryCommand{ 67, 0, false }), *first.send);
	EXPECT_FALSE(state.next_geometry_command(10010).send);
	EXPECT_TRUE(state.on_geometry_answer(67, 0));
	const auto second = state.next_geometry_command(10011);
	ASSERT_TRUE(second.send);
	EXPECT_EQ((GeometryCommand{ 67, 1, false }), *second.send);
	EXPECT_FALSE(second.retry);
}

// A refusal (PDACK) answers a request too, so the next one goes without waiting for the timeout
TEST(GeometryRequests, RefusalLetsTheNextOneGo)
{
	ClientState state;
	state.queue_geometry_command({ 134, 0, false });
	state.queue_geometry_command({ 135, 0, false });
	state.next_geometry_command(10000);
	EXPECT_TRUE(state.on_geometry_answer(134, 0));
	EXPECT_TRUE(state.next_geometry_command(10001).send);
}

// ISO 11783-3 5.12.2: asked again after T3 (1.25 s), three times in all, then given up
TEST(GeometryRequests, UnansweredRequestIsSentThreeTimesThenGivenUp)
{
	ClientState state;
	state.queue_geometry_command({ 67, 0, false });
	state.queue_geometry_command({ 68, 0, false });
	state.next_geometry_command(10000);
	EXPECT_FALSE(state.next_geometry_command(11249).send);
	const auto second = state.next_geometry_command(11250);
	ASSERT_TRUE(second.send);
	EXPECT_TRUE(second.retry);
	EXPECT_TRUE(state.next_geometry_command(12500).retry);
	const auto giveUp = state.next_geometry_command(13750);
	ASSERT_TRUE(giveUp.abandoned);
	EXPECT_EQ((GeometryCommand{ 67, 0, false }), *giveUp.abandoned);
	ASSERT_TRUE(giveUp.send);
	EXPECT_EQ((GeometryCommand{ 68, 0, false }), *giveUp.send);
	EXPECT_EQ(1u, state.get_unanswered_geometry_requests());
}

// Version 3 clients acknowledge only a refused measurement command, so silence means it was taken: not repeated
TEST(GeometryRequests, ChangeThresholdIsNotRepeated)
{
	ClientState state;
	state.queue_geometry_command({ 67, 0, true });
	state.queue_geometry_command({ 68, 0, true });
	state.next_geometry_command(10000);
	const auto next = state.next_geometry_command(11250);
	EXPECT_FALSE(next.retry);
	EXPECT_FALSE(next.abandoned);
	ASSERT_TRUE(next.send);
	EXPECT_EQ((GeometryCommand{ 68, 0, true }), *next.send);
	EXPECT_EQ(0u, state.get_unanswered_geometry_requests());
}

// The connect message waits for the answers, but at most 2 s from the first message
TEST(GeometryRequests, ConnectMessageWaitsAtMostTwoSeconds)
{
	ClientState state;
	EXPECT_TRUE(state.is_geometry_settled(10000));
	state.queue_geometry_command({ 67, 0, false });
	state.queue_geometry_command({ 68, 0, false });
	EXPECT_FALSE(state.is_geometry_settled(10000));
	state.next_geometry_command(10000);
	EXPECT_FALSE(state.is_geometry_settled(11999));
	EXPECT_TRUE(state.is_geometry_settled(12000));
}

TEST(GeometryRequests, AllAnswersSettleAtOnce)
{
	ClientState state;
	state.queue_geometry_command({ 67, 0, false });
	state.queue_geometry_command({ 67, 0, true });
	state.next_geometry_command(10000);
	state.on_geometry_answer(67, 0);
	EXPECT_TRUE(state.is_geometry_settled(10001));
}

// An implement stops its measurements when a field opens or closes: every change threshold goes again, but one still
// in the queue goes only once, and the values are not asked for again
TEST(GeometryRequests, ChangeThresholdsAreQueuedAgain)
{
	ClientState state;
	state.queue_geometry_command({ 67, 0, false });
	state.queue_geometry_command({ 67, 0, true });
	state.queue_geometry_command({ 68, 0, true });
	state.next_geometry_command(10000);
	state.on_geometry_answer(67, 0);
	ASSERT_EQ((GeometryCommand{ 67, 0, true }), *state.next_geometry_command(10001).send);

	state.requeue_geometry_change_thresholds();
	EXPECT_EQ(0u, state.get_unanswered_geometry_requests());
	const auto second = state.next_geometry_command(11251);
	ASSERT_TRUE(second.send);
	EXPECT_EQ((GeometryCommand{ 68, 0, true }), *second.send);
	const auto third = state.next_geometry_command(12501);
	ASSERT_TRUE(third.send);
	EXPECT_EQ((GeometryCommand{ 67, 0, true }), *third.send);
	EXPECT_FALSE(state.next_geometry_command(13751).send);
}

// A width change is still followed after a field opens or closes
TEST_F(ImplementOnBus, FieldOpenAndCloseKeepTheWidthMeasurements)
{
	const PoolCase plough = { .name = "width_on_change", .sections = 2, .boomSettable = { 160, 290 }, .boomReadOnly = { 67, 161 }, .perSection = 67 };
	connect(build_pool(plough, clientNAME), plough.sections);
	pump(6000); // the thresholds go one at a time, 1.25 s apart when the client doesn't acknowledge them
	const auto measurements = running_measurements();
	const auto widths = std::count_if(measurements.begin(), measurements.end(), [](const auto &bytes) { return 67 == (bytes[2] | (bytes[3] << 8)); });
	EXPECT_EQ(3, widths) << "the boom and both sections";

	for (const bool active : { true, false })
	{
		tc->set_open_field(active ? "North" : "");
		pump(6000);
		EXPECT_EQ(active, totals_active_seen());
		EXPECT_EQ(measurements, running_measurements()) << (active ? "field open" : "field closed");
	}
}

// The boom reports the section states, which must not make its own width the last section's
TEST_F(ImplementOnBus, BoomWidthIsNotTheLastSectionsWidth)
{
	const PoolCase plough = { .name = "boom_width", .sections = 2, .boomSettable = { 160, 290 }, .boomReadOnly = { 67, 161 }, .perSection = 67 };
	set_implement_state(1, 67, 6000);
	set_implement_state(2, 67, 3000);
	set_implement_state(3, 67, 3000);
	connect(build_pool(plough, clientNAME), plough.sections);
	client->on_value_changed_trigger(1, 161);
	pump(500);
	set_implement_state(1, 67, 5000);
	client->on_value_changed_trigger(1, 67);
	pump(500);
	const auto state = tc->get_clients().begin()->second;
	EXPECT_EQ(5000, state.get_geometry_value(67, 1));
	EXPECT_EQ(3000, state.get_section_width_mm(0));
	EXPECT_EQ(3000, state.get_section_width_mm(1));
}

// The Kverneland plough sends its -2000 mm X offset as 63536
TEST(GeometryRequests, OffsetSentAsSixteenBitsIsReadWithItsSign)
{
	EXPECT_EQ(-2000, read_geometry_value(134, 63536));
	EXPECT_EQ(-2000, read_geometry_value(135, 63536));
	EXPECT_EQ(-2000, read_geometry_value(134, -2000));
	EXPECT_EQ(18000, read_geometry_value(135, 18000));
	EXPECT_EQ(65536, read_geometry_value(134, 65536));
	EXPECT_EQ(63536, read_geometry_value(67, 63536));
}

// Sections on the device itself (the PSD) are one boom: the device. Sections under a sub-boom belong to the
// top-level boom (the spreader).
TEST(GeometryRequests, BoomOfSection)
{
	using Element = isobus::task_controller_object::DeviceElementObject;
	isobus::DeviceDescriptorObjectPool pool(3);
	const std::array<std::uint8_t, 7> localization = { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF };
	ASSERT_TRUE(pool.add_device("Test", "1.0", "1", "TEST1", localization, {}, 0));
	ASSERT_TRUE(pool.add_device_element("Device", 0, 0, Element::Type::Device, 1));
	ASSERT_TRUE(pool.add_device_element("Section", 1, 1, Element::Type::Section, 2));
	ASSERT_TRUE(pool.add_device_element("Boom", 2, 1, Element::Type::Function, 3));
	ASSERT_TRUE(pool.add_device_element("Sub-boom", 3, 3, Element::Type::Function, 4));
	ASSERT_TRUE(pool.add_device_element("Section", 4, 4, Element::Type::Section, 5));
	const auto element = [&pool](std::uint16_t id) { return std::dynamic_pointer_cast<Element>(pool.get_object_by_id(id)); };
	ASSERT_TRUE(boom_of_section(pool, element(2)));
	EXPECT_EQ(1, boom_of_section(pool, element(2))->get_object_id());
	ASSERT_TRUE(boom_of_section(pool, element(5)));
	EXPECT_EQ(3, boom_of_section(pool, element(5))->get_object_id());
}
