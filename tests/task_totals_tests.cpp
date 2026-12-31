/**
 * @brief Unit tests for TaskTotals: when totals are asked for, and what is kept per field.
 */

#include "isobus/isobus/can_constants.hpp"
#include "task_totals.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <cstdio>
#include <limits>
#include <set>
#include <utility>

constexpr std::uint32_t STEP_MS = 10;
constexpr std::uint32_t POLL_MS = TaskTotals::POLL_INTERVAL_MS;
constexpr std::uint32_t TIMEOUT_MS = TaskTotals::RESPONSE_TIMEOUT_MS;
constexpr std::uint32_t CLOSE_MS = 2 * TIMEOUT_MS + 500;
constexpr std::uint64_t SPRAYER = 0xA00C8400073FFFC7;
constexpr std::uint64_t SPREADER = 0xA00C8400073FFFC8;
constexpr std::uint64_t SEEDER = 0xA00C8400073FFFC9;
constexpr std::uint16_t REQUEST_DEFAULT_DATA = 0xDFFF;
constexpr std::uint16_t MANUFACTURER_DDI = 0xE000;
constexpr const char *OFFICE_FOLDER = "0001_a";
constexpr const char *SPRAYER_LABEL = "31303054534554"; ///< Of "TEST001", as connect() gives it

class TaskTotalsTest : public testing::Test
{
protected:
	using Element = isobus::task_controller_object::DeviceElementObject;
	using ProcessData = isobus::task_controller_object::DeviceProcessDataObject;

	struct Total
	{
		std::uint16_t ddi;
		bool settable;
		std::uint8_t triggers = static_cast<std::uint8_t>(ProcessData::AvailableTriggerMethods::Total);
	};

	struct Implement
	{
		std::map<std::uint16_t, std::int32_t> totals; ///< By DDI, on element 1
		std::set<std::uint16_t> settable;
		bool silent = false; ///< Takes sets but doesn't answer
		bool ignoresSets = false;
		bool setsFail = false; ///< The stack can't send it a set
		std::set<std::uint16_t> unsupported; ///< Not answered
	};

	struct Sent
	{
		std::uint32_t timeMs;
		TaskTotals::Message message;
	};

	void SetUp() override
	{
		directory = std::filesystem::path(testing::TempDir()) / "task_totals_tests" / testing::UnitTest::GetInstance()->current_test_info()->name();
		std::filesystem::remove_all(directory);
		std::filesystem::create_directories(directory);
	}

	void connect(std::uint64_t name, const std::vector<Total> &totals, const std::string &label = "TEST001", const std::vector<std::uint8_t> &extension = {})
	{
		isobus::DeviceDescriptorObjectPool pool(3);
		bool ok = pool.add_device("Implement", "1.0", "SN1", label, { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF }, extension, name);
		ok = ok && pool.add_device_element("Device", 0, 0, Element::Type::Device, 1);
		ok = ok && pool.add_device_element("Boom", 1, 1, Element::Type::Function, 2);
		ok = ok && pool.add_device_process_data("Speed", 134, isobus::NULL_OBJECT_ID, 0, static_cast<std::uint8_t>(ProcessData::AvailableTriggerMethods::OnChange), 900);
		EXPECT_TRUE(ok) << "pool builds";
		std::dynamic_pointer_cast<Element>(pool.get_object_by_id(1))->add_reference_to_child_object(900);

		Implement &implement = implements[name];
		implement = Implement();
		std::uint16_t objectId = 1000;
		for (const Total &total : totals)
		{
			const auto properties = total.settable ? static_cast<std::uint8_t>(ProcessData::PropertiesBit::Settable) : std::uint8_t(0);
			EXPECT_TRUE(pool.add_device_process_data("Total", total.ddi, isobus::NULL_OBJECT_ID, properties, total.triggers, objectId)) << "DDI " << total.ddi;
			std::dynamic_pointer_cast<Element>(pool.get_object_by_id(2))->add_reference_to_child_object(objectId++);
			implement.totals[total.ddi] = 0;
			if (total.settable)
			{
				implement.settable.insert(total.ddi);
			}
		}
		taskTotals.client_connected(name, pool);
	}

	void run(std::uint32_t ms)
	{
		for (std::uint32_t done = 0; done < ms; done += STEP_MS)
		{
			const auto messages = taskTotals.update(nowMs);
			const bool active = taskTotals.is_active();
			if (active != wasActive)
			{
				edges.push_back({ nowMs, active });
			}
			if (active && !wasActive)
			{
				for (auto &[name, implement] : implements)
				{
					for (const std::uint16_t ddi : implement.settable)
					{
						implement.totals[ddi] = 0;
					}
				}
			}
			wasActive = active;

			for (const TaskTotals::Message &message : messages)
			{
				sent.push_back({ nowMs, message });
				if (message.setValue && implements[message.client].setsFail)
				{
					taskTotals.set_not_sent(message.client, message.element, message.ddi);
					continue;
				}
				if (holding)
				{
					held.push_back(message);
				}
				else
				{
					deliver(message);
				}
			}
			nowMs += STEP_MS;
		}
	}

	void deliver(const TaskTotals::Message &message)
	{
		Implement &implement = implements[message.client];
		if (message.setValue)
		{
			if (!implement.ignoresSets && implement.settable.count(message.ddi))
			{
				implement.totals[message.ddi] = *message.setValue;
			}
		}
		else if (!implement.silent && implement.unsupported.count(message.ddi) == 0)
		{
			taskTotals.on_value(message.client, message.element, message.ddi, implement.totals.at(message.ddi));
		}
	}

	/// Hands the held messages over in one update, requests first, as AgIsoStack's client does
	void release_held()
	{
		holding = false;
		std::stable_partition(held.begin(), held.end(), [](const TaskTotals::Message &m) { return !m.setValue; });
		for (const TaskTotals::Message &message : std::exchange(held, {}))
		{
			deliver(message);
		}
	}

	std::optional<std::int32_t> total(std::uint64_t name, std::uint16_t ddi) const
	{
		const TaskStore &store = taskTotals.get_store();
		const auto device = std::find_if(store.devices.begin(), store.devices.end(), [&](const TaskDevice &d) { return d.name == name; });
		if (device == store.devices.end() || store.tasks.empty() || store.tasks.back().periods.empty())
		{
			return std::nullopt;
		}
		for (const TotalValue &value : store.tasks.back().periods.back().values)
		{
			if (value.device == static_cast<std::size_t>(device - store.devices.begin()) && value.ddi == ddi)
			{
				return value.value;
			}
		}
		return std::nullopt;
	}

	std::vector<std::uint32_t> times_sent(std::uint16_t ddi) const
	{
		std::vector<std::uint32_t> times;
		for (const Sent &s : sent)
		{
			if (s.message.ddi == ddi)
			{
				times.push_back(s.timeMs);
			}
		}
		return times;
	}

	std::vector<std::int32_t> sets(std::uint16_t ddi) const
	{
		std::vector<std::int32_t> values;
		for (const Sent &s : sent)
		{
			if (s.message.ddi == ddi && s.message.setValue)
			{
				values.push_back(*s.message.setValue);
			}
		}
		return values;
	}

	std::optional<std::int32_t> period_total(std::size_t period, std::uint16_t ddi) const
	{
		for (const TotalValue &value : last_task().periods.at(period).values)
		{
			if (value.ddi == ddi)
			{
				return value.value;
			}
		}
		return std::nullopt;
	}

	/// Opens "North", lets the implement count to `value` and closes it again
	void close_field_at(std::uint16_t ddi, std::int32_t value)
	{
		taskTotals.set_open_field("North");
		run(2000);
		implements[SPRAYER].totals[ddi] = value;
		taskTotals.set_open_field("");
		run(2 * TIMEOUT_MS + 500);
	}

	/// Opens "North" again and, once the implement has reset its totals, leaves it at `value`
	void reopen_with_implement_at(std::uint16_t ddi, std::int32_t value)
	{
		taskTotals.set_open_field("North");
		run(STEP_MS);
		implements[SPRAYER].totals[ddi] = value;
	}

	void open_field(const std::string &name)
	{
		taskTotals.set_open_field(name);
		run(1000);
	}

	void close_field()
	{
		taskTotals.set_open_field("");
		run(CLOSE_MS);
	}

	/// Loads a file in which the task for "North" was still running
	void load_interrupted_task()
	{
		TaskStore stored;
		stored.tasks.push_back({ "North", false, { { "T1", "", {} } } });
		ASSERT_TRUE(stored.save(directory / "tasks.json", "T2"));
		taskTotals.load(directory);
	}

	const Task &last_task() const
	{
		return taskTotals.get_store().tasks.back();
	}

	std::string next_time()
	{
		char text[16];
		std::snprintf(text, sizeof(text), "T%05u", ++clockCalls);
		return text;
	}

	std::filesystem::path directory;
	std::uint32_t nowMs = 0;
	std::uint32_t clockCalls = 0;
	bool wasActive = true;
	bool holding = false; ///< Messages wait in held, as for an implement whose update loop runs late
	std::vector<TaskTotals::Message> held;
	std::vector<std::pair<std::uint32_t, bool>> edges;
	std::vector<Sent> sent;
	std::map<std::uint64_t, Implement> implements;
	TaskTotals taskTotals{ [this] { return next_time(); } };
};

TEST_F(TaskTotalsTest, TheFirstFieldGivesAStartEdge)
{
	connect(SPRAYER, { { 116, true } });
	EXPECT_TRUE(taskTotals.is_active());

	taskTotals.set_open_field("North");
	run(1000);
	ASSERT_EQ(2u, edges.size());
	EXPECT_EQ(std::make_pair(0u, false), edges[0]);
	EXPECT_EQ(std::make_pair(TaskTotals::STATUS_SENT_MS, true), edges[1]);
	ASSERT_FALSE(sent.empty());
	EXPECT_GE(sent.front().timeMs, 2 * TaskTotals::STATUS_SENT_MS);
}

TEST_F(TaskTotalsTest, AFieldOpenedRightAfterAClosedOneWaitsForTheStatus)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("");
	run(STEP_MS);
	taskTotals.set_open_field("North");
	run(1000);
	ASSERT_EQ(2u, edges.size());
	EXPECT_EQ(std::make_pair(0u, false), edges[0]);
	EXPECT_EQ(std::make_pair(TaskTotals::STATUS_SENT_MS, true), edges[1]);
}

TEST_F(TaskTotalsTest, TotalsArePolledOneAtATime)
{
	connect(SPRAYER, { { 116, true }, { 119, true }, { 271, false } });
	implements[SPRAYER].totals[271] = 7000;
	taskTotals.set_open_field("North");
	run(1500);
	for (const std::uint16_t ddi : { 116, 119, 271 })
	{
		EXPECT_EQ(1u, times_sent(ddi).size()) << "DDI " << ddi;
	}
	EXPECT_EQ(7000, total(SPRAYER, 271));

	run(POLL_MS);
	for (const std::uint16_t ddi : { 116, 119, 271 })
	{
		const auto times = times_sent(ddi);
		ASSERT_EQ(2u, times.size()) << "DDI " << ddi;
		EXPECT_EQ(POLL_MS, times[1] - times[0]) << "DDI " << ddi;
	}
	for (const Sent &s : sent)
	{
		EXPECT_FALSE(s.message.setValue.has_value()) << "DDI " << s.message.ddi;
	}
}

TEST_F(TaskTotalsTest, ARequestWaitsForTheOpenOne)
{
	connect(SPRAYER, { { 116, true }, { 119, true }, { 271, false } });
	implements[SPRAYER].silent = true;
	taskTotals.set_open_field("North");
	run(5000);
	ASSERT_EQ(2u, sent.size());
	EXPECT_GE(sent[1].timeMs - sent[0].timeMs, TIMEOUT_MS);

	run(POLL_MS - 5000);
	EXPECT_EQ(2u, sent.size());
}

TEST_F(TaskTotalsTest, ASilentImplementDoesntHoldUpTheOthers)
{
	std::vector<Total> sprayer;
	for (std::uint16_t ddi = 1000; ddi < 1100; ddi++)
	{
		sprayer.push_back({ ddi, false });
	}
	taskTotals.load(directory);
	connect(SPRAYER, sprayer);
	connect(SPREADER, { { 116, false } });
	implements[SPRAYER].silent = true;
	implements[SPREADER].totals[116] = 300;
	taskTotals.set_open_field("North");
	run(POLL_MS + 5000);
	EXPECT_EQ(2u, times_sent(116).size());
	EXPECT_TRUE(std::filesystem::exists(directory / "tasks.json"));

	taskTotals.set_open_field("South");
	run(3 * TIMEOUT_MS + 500);
	ASSERT_EQ(2u, taskTotals.get_store().tasks.size());
	EXPECT_FALSE(taskTotals.get_store().tasks[0].periods.back().stop.empty());
}

TEST_F(TaskTotalsTest, TotalsThatAnswerAreRequestedFirst)
{
	connect(SPRAYER, { { 1000, false }, { 1001, false }, { 116, false } });
	implements[SPRAYER].unsupported = { 1000, 1001 };
	implements[SPRAYER].totals[116] = 300;
	taskTotals.set_open_field("North");
	run(5000);
	EXPECT_TRUE(times_sent(116).empty());

	run(POLL_MS);
	EXPECT_EQ(1u, times_sent(116).size());
	EXPECT_EQ(300, total(SPRAYER, 116));

	taskTotals.set_open_field("");
	run(5000);
	EXPECT_EQ(2u, times_sent(116).size());
	EXPECT_FALSE(last_task().periods.back().stop.empty());
}

TEST_F(TaskTotalsTest, AMissedTotalGetsItsTurnAgain)
{
	connect(SPRAYER, { { 1000, false }, { 1001, false }, { 116, false } });
	implements[SPRAYER].unsupported = { 1000, 1001 };
	taskTotals.set_open_field("North");
	run(POLL_MS + 5000);
	ASSERT_EQ(0, total(SPRAYER, 116));

	implements[SPRAYER].unsupported = { 1000, 1001, 116 };
	run(POLL_MS);
	implements[SPRAYER].unsupported = { 1000, 1001 };
	implements[SPRAYER].totals[116] = 800;
	run(2 * POLL_MS);
	EXPECT_EQ(800, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, ALateAnswerIsStillAnAnswer)
{
	connect(SPRAYER, { { 1000, false }, { 1001, false }, { 1002, false }, { 1003, false } });
	implements[SPRAYER].silent = true;
	taskTotals.set_open_field("North");
	while (sent.size() < 2)
	{
		run(STEP_MS);
	}
	taskTotals.on_value(SPRAYER, 1, 1000, 5);

	run(2 * TIMEOUT_MS);
	EXPECT_EQ(1u, times_sent(1002).size());
}

TEST_F(TaskTotalsTest, ClosingCollectsTheFinalTotals)
{
	taskTotals.load(directory);
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	const std::uint32_t closedMs = nowMs;
	taskTotals.set_open_field("");
	run(STEP_MS);
	EXPECT_FALSE(taskTotals.is_active());
	EXPECT_EQ(0, total(SPRAYER, 116));

	run(2000);
	EXPECT_EQ(500, total(SPRAYER, 116));
	EXPECT_GE(sent.back().timeMs, closedMs + TIMEOUT_MS);
	EXPECT_FALSE(last_task().periods.back().stop.empty());
	EXPECT_TRUE(std::filesystem::exists(directory / "tasks.json"));
	EXPECT_TRUE(std::filesystem::exists(directory / "TASKDATA" / "TASKDATA.XML"));
}

TEST_F(TaskTotalsTest, ASilentImplementDoesntHoldUpClosing)
{
	connect(SPRAYER, { { 116, true }, { 119, true } });
	connect(SPREADER, { { 116, true } });
	implements[SPRAYER].silent = true;
	taskTotals.set_open_field("North");
	run(1000);
	implements[SPREADER].totals[116] = 300;
	taskTotals.set_open_field("");
	run(3 * TIMEOUT_MS + 100);
	EXPECT_FALSE(last_task().periods.back().stop.empty());
	EXPECT_EQ(300, total(SPREADER, 116));
}

TEST_F(TaskTotalsTest, AnotherFieldWaitsForTheFinalTotals)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	taskTotals.set_open_field("South");
	run(2 * TIMEOUT_MS + 500);

	const TaskStore &store = taskTotals.get_store();
	ASSERT_EQ(2u, store.tasks.size());
	EXPECT_EQ("North", store.tasks[0].field);
	EXPECT_EQ(500, store.tasks[0].periods.back().values.front().value);
	EXPECT_FALSE(store.tasks[0].periods.back().stop.empty());
	EXPECT_LE(store.tasks[0].periods.back().stop, store.tasks[1].periods.front().start);
	EXPECT_EQ("South", store.tasks[1].field);
	EXPECT_EQ(0, total(SPRAYER, 116));
	EXPECT_TRUE(taskTotals.is_active());
}

TEST_F(TaskTotalsTest, AnImplementBackWhilePausingIsAskedAgain)
{
	connect(SPRAYER, { { 116, false }, { 271, false } });
	taskTotals.set_open_field("North");
	run(5000);
	taskTotals.set_open_field("");
	run(TIMEOUT_MS + STEP_MS);
	ASSERT_EQ(2u, times_sent(116).size());
	ASSERT_EQ(1u, times_sent(271).size());

	connect(SPRAYER, { { 116, false }, { 271, false } });
	implements[SPRAYER].totals[271] = 7000;
	run(2000);
	EXPECT_EQ(7000, total(SPRAYER, 271));
	EXPECT_FALSE(last_task().periods.back().stop.empty());
}

TEST_F(TaskTotalsTest, OnlyTheImplementThatIsBackIsAskedAgain)
{
	connect(SPRAYER, { { 116, false }, { 271, false } });
	connect(SPREADER, { { 119, false } });
	taskTotals.set_open_field("North");
	run(5000);
	taskTotals.set_open_field("");
	run(TIMEOUT_MS + STEP_MS);
	ASSERT_EQ(2u, times_sent(119).size());

	connect(SPRAYER, { { 116, false }, { 271, false } });
	run(2000);
	EXPECT_EQ(3u, times_sent(116).size());
	EXPECT_EQ(2u, times_sent(119).size());
}

TEST_F(TaskTotalsTest, NoFinalRequestGoesOutWhenItsAnswerCouldComeAfterTheClosing)
{
	std::vector<Total> totals;
	for (std::uint16_t ddi = 1000; ddi < 2500; ddi++)
	{
		totals.push_back({ ddi, false });
	}
	connect(SPRAYER, totals);
	taskTotals.set_open_field("North");
	run(1000);
	const std::uint32_t closedMs = nowMs;
	taskTotals.set_open_field("");
	run(TaskTotals::CLOSING_LIMIT_MS + 2000);

	ASSERT_FALSE(sent.empty());
	for (const Sent &s : sent)
	{
		if (s.timeMs >= closedMs)
		{
			EXPECT_LT(s.timeMs - closedMs, TaskTotals::CLOSING_LIMIT_MS - TIMEOUT_MS + STEP_MS);
		}
	}
	EXPECT_FALSE(taskTotals.get_store().tasks[0].periods.back().stop.empty());
}

TEST_F(TaskTotalsTest, AnImplementThatKeepsReconnectingDoesntBlockTheNextField)
{
	connect(SPRAYER, { { 116, false } });
	connect(SPREADER, { { 116, false } });
	taskTotals.set_open_field("North");
	run(5000);
	implements[SPREADER].totals[116] = 300;
	taskTotals.set_open_field("South");
	for (std::uint32_t ms = 0; ms < TaskTotals::CLOSING_LIMIT_MS + 1000; ms += 1000)
	{
		connect(SPRAYER, { { 116, false } });
		implements[SPRAYER].silent = true;
		run(1000);
	}

	const TaskStore &store = taskTotals.get_store();
	ASSERT_EQ(2u, store.tasks.size());
	EXPECT_FALSE(store.tasks[0].periods.back().stop.empty());
	EXPECT_EQ(300, store.tasks[0].periods.back().values.back().value);
	EXPECT_TRUE(taskTotals.is_active());
}

TEST_F(TaskTotalsTest, AFieldClosedRightAwayIsPaused)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(300);
	taskTotals.set_open_field("");
	run(2000);
	EXPECT_FALSE(taskTotals.is_active());
	ASSERT_EQ(1u, taskTotals.get_store().tasks.size());
	EXPECT_FALSE(last_task().periods.back().stop.empty());
}

TEST_F(TaskTotalsTest, ClosedBeforeTheStartNoTask)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(100);
	taskTotals.set_open_field("");
	run(1000);
	EXPECT_FALSE(taskTotals.is_active());
	EXPECT_TRUE(taskTotals.get_store().tasks.empty());
}

TEST_F(TaskTotalsTest, AFinishedTaskIsNotResumed)
{
	TaskStore stored;
	stored.tasks.push_back({ "North", true, { { "T1", "T2", {} } } });
	ASSERT_TRUE(stored.save(directory / "tasks.json", "T2"));
	taskTotals.load(directory);
	connect(SPRAYER, { { 116, true } });

	taskTotals.set_open_field("North");
	run(1000);
	ASSERT_EQ(2u, taskTotals.get_store().tasks.size());
	EXPECT_EQ(1u, taskTotals.get_store().tasks[0].periods.size());
	EXPECT_EQ("North", last_task().field);
}

TEST_F(TaskTotalsTest, AnOpenTaskIsResumedWithItsLastValues)
{
	TaskStore stored;
	stored.devices.push_back({ SPRAYER, "31303054534554", "<DVC/>" });
	stored.tasks.push_back({ "North", false, { { "T1", "T2", { { 0, 1, 116, 800 } } } } });
	ASSERT_TRUE(stored.save(directory / "tasks.json", "T2"));
	taskTotals.load(directory);
	connect(SPRAYER, { { 116, true } });
	ASSERT_EQ(1u, taskTotals.get_store().devices.size());

	taskTotals.set_open_field("North");
	run(400);
	ASSERT_EQ(1u, taskTotals.get_store().tasks.size());
	ASSERT_EQ(2u, last_task().periods.size());
	EXPECT_TRUE(last_task().periods.back().stop.empty());
	EXPECT_EQ(800, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, OutsideATaskNothingIsStored)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.on_value(SPRAYER, 1, 116, 5);
	EXPECT_TRUE(taskTotals.get_store().tasks.empty());

	taskTotals.set_open_field("North");
	run(2000);
	taskTotals.set_open_field("");
	run(2000);
	taskTotals.on_value(SPRAYER, 1, 116, 999);
	EXPECT_EQ(0, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, TheBitCanStayOnWithoutATask)
{
	taskTotals.set_open_field("");
	run(1000);
	ASSERT_FALSE(taskTotals.is_active());

	taskTotals.set_active_without_task(true);
	run(1000);
	EXPECT_TRUE(taskTotals.is_active());
	EXPECT_TRUE(taskTotals.get_store().tasks.empty());

	edges.clear();
	taskTotals.set_open_field("North");
	run(1000);
	ASSERT_EQ(2u, edges.size()) << "off and on again, so the implements reset their totals";
	EXPECT_FALSE(edges[0].second);
	EXPECT_TRUE(edges[1].second);
	EXPECT_EQ("North", last_task().field);

	edges.clear();
	taskTotals.set_open_field("");
	run(3000);
	ASSERT_EQ(2u, edges.size()) << "off for the final totals, then on again";
	EXPECT_TRUE(taskTotals.is_active());
	EXPECT_FALSE(last_task().periods.back().stop.empty());

	taskTotals.set_active_without_task(false);
	run(1000);
	EXPECT_FALSE(taskTotals.is_active());
}

TEST_F(TaskTotalsTest, ADeviceKeepsItsPlaceUntilItsStructureChanges)
{
	connect(SPRAYER, { { 116, true } });
	connect(SPREADER, { { 116, true } });
	connect(SPRAYER, { { 116, true } });
	EXPECT_EQ(2u, taskTotals.get_store().devices.size());
	EXPECT_EQ(SPRAYER, taskTotals.get_store().devices[0].name);

	connect(SPRAYER, { { 116, true } }, "TEST002");
	EXPECT_EQ(3u, taskTotals.get_store().devices.size());
}

TEST_F(TaskTotalsTest, TimersSurviveTheClockWrapping)
{
	nowMs = std::numeric_limits<std::uint32_t>::max() - 1000;
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(1000 + POLL_MS + 2000);
	EXPECT_EQ(2u, times_sent(116).size()) << "a request in each poll";
}

TEST_F(TaskTotalsTest, TheDefaultDataRequestAndManufacturerDdisAreNotTotals)
{
	connect(SPRAYER, { { 116, false }, { REQUEST_DEFAULT_DATA, false, 0x1F }, { MANUFACTURER_DDI, true } });
	implements[SPRAYER].totals[116] = 5000;
	taskTotals.set_open_field("North");
	run(1000 + POLL_MS + 2000);
	EXPECT_EQ(5000, total(SPRAYER, 116));
	for (const std::uint16_t ddi : { REQUEST_DEFAULT_DATA, MANUFACTURER_DDI })
	{
		EXPECT_TRUE(times_sent(ddi).empty()) << "DDI " << ddi;
		EXPECT_FALSE(total(SPRAYER, ddi).has_value()) << "DDI " << ddi;
	}
}

TEST_F(TaskTotalsTest, AnImplementTheFileCantDescribeIsNotCollected)
{
	isobus::DeviceDescriptorObjectPool pool(3);
	bool ok = pool.add_device("Implement", "1.0", "SN1", "TEST001", { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF }, {}, SPRAYER);
	ok = ok && pool.add_device_element("Device", 0, 0, Element::Type::Device, 1);
	ok = ok && pool.add_device_element("Boom", 1, 1, Element::Type::Function, 2);
	ok = ok && pool.add_device_element("Boom again", 1, 1, Element::Type::Function, 3);
	ok = ok && pool.add_device_process_data("Area", 116, isobus::NULL_OBJECT_ID, 0, static_cast<std::uint8_t>(ProcessData::AvailableTriggerMethods::Total), 1000);
	ASSERT_TRUE(ok) << "pool builds";
	std::dynamic_pointer_cast<Element>(pool.get_object_by_id(2))->add_reference_to_child_object(1000);

	taskTotals.client_connected(SPRAYER, pool);
	taskTotals.set_open_field("North");
	run(POLL_MS + 2000);
	EXPECT_TRUE(sent.empty());
	EXPECT_TRUE(taskTotals.get_store().devices.empty());
}

TEST_F(TaskTotalsTest, ResumingRestoresTheTotals)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);

	reopen_with_implement_at(116, 0);
	run(2000);
	ASSERT_EQ(1u, sets(116).size());
	EXPECT_EQ(500, sets(116).front());
	const auto set = std::find_if(sent.begin(), sent.end(), [](const Sent &s) { return s.message.setValue.has_value(); });
	ASSERT_NE(sent.end(), set);
	EXPECT_GE(set->timeMs, edges.back().first + TaskTotals::STATUS_SENT_MS);
	ASSERT_NE(sent.end(), set + 1);
	EXPECT_FALSE((set + 1)->message.setValue.has_value());
	EXPECT_GE((set + 1)->timeMs - set->timeMs, TaskTotals::SET_APPLIED_MS);
	EXPECT_EQ(116, (set + 1)->message.ddi);

	implements[SPRAYER].totals[116] += 120;
	taskTotals.set_open_field("");
	run(2000);
	ASSERT_EQ(2u, last_task().periods.size());
	EXPECT_EQ(500, period_total(0, 116));
	EXPECT_EQ(620, period_total(1, 116));
}

TEST_F(TaskTotalsTest, ALifetimeTotalIsStoredButNeverSet)
{
	connect(SPRAYER, { { 116, true }, { 271, false } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals = { { 116, 500 }, { 271, 7000 } };
	taskTotals.set_open_field("");
	run(2000);
	ASSERT_EQ(7000, total(SPRAYER, 271));

	reopen_with_implement_at(271, 3);
	run(2000);
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
	EXPECT_EQ(3, total(SPRAYER, 271));

	connect(SPRAYER, { { 116, true }, { 271, false } });
	implements[SPRAYER].totals[271] = 2;
	run(POLL_MS);
	EXPECT_EQ(2, total(SPRAYER, 271));
	EXPECT_TRUE(sets(271).empty());
}

TEST_F(TaskTotalsTest, AllRestoresAreSentBeforeAnyIsChecked)
{
	connect(SPRAYER, { { 116, true }, { 117, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	implements[SPRAYER].totals[117] = 700;
	taskTotals.set_open_field("");
	run(2 * TIMEOUT_MS + 500);

	reopen_with_implement_at(116, 0);
	run(TaskTotals::STATUS_SENT_MS);
	ASSERT_EQ(std::vector<std::int32_t>{ 700 }, sets(117)) << "sent with the first";
	implements[SPRAYER].totals[117] += 7;
	run(2000);
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
	EXPECT_EQ(std::vector<std::int32_t>{ 700 }, sets(117));
	EXPECT_EQ(500, total(SPRAYER, 116));
	EXPECT_EQ(707, total(SPRAYER, 117));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(TaskTotalsTest, AnAbsentImplementKeepsItsTotals)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);

	taskTotals.client_left(SPRAYER);
	const std::size_t sentBefore = sent.size();
	taskTotals.set_open_field("North");
	run(2000);
	EXPECT_EQ(sentBefore, sent.size());
	EXPECT_EQ(500, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, AReconnectDoesntLoseTheTotal)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	run(POLL_MS);
	ASSERT_EQ(500, total(SPRAYER, 116));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	taskTotals.on_value(SPRAYER, 1, 116, 0);
	EXPECT_EQ(500, total(SPRAYER, 116));
	run(500);
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
	EXPECT_EQ(500, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, AReconnectKeepsTheImplementsOwnCount)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	run(POLL_MS);
	ASSERT_EQ(500, total(SPRAYER, 116));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	implements[SPRAYER].totals[116] = 560;
	run(500);
	EXPECT_TRUE(sets(116).empty());
	EXPECT_EQ(560, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, AnImplementBackAtZeroWhilePausingKeepsItsTotal)
{
	connect(SPRAYER, { { 116, true }, { 271, false } });
	taskTotals.set_open_field("North");
	run(5000);
	implements[SPRAYER].totals[116] = 500;
	taskTotals.set_open_field("");
	run(TIMEOUT_MS + STEP_MS);
	ASSERT_EQ(500, total(SPRAYER, 116));
	ASSERT_TRUE(taskTotals.shown_task()->running);

	connect(SPRAYER, { { 116, true }, { 271, false } });
	run(2000);
	EXPECT_EQ(500, total(SPRAYER, 116));
	EXPECT_TRUE(sets(116).empty());
	EXPECT_FALSE(taskTotals.shown_task()->running);
}

TEST_F(TaskTotalsTest, ARefusedRestoreBecomesAnOffset)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);

	implements[SPRAYER].ignoresSets = true;
	reopen_with_implement_at(116, 20);
	run(2000);
	EXPECT_EQ((std::vector<std::int32_t>{ 500 }), sets(116));
	EXPECT_EQ(520, total(SPRAYER, 116));
	EXPECT_EQ(std::vector<std::uint64_t>{ SPRAYER }, taskTotals.take_refused_restores());
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());

	taskTotals.set_open_field("");
	run(2000);
	EXPECT_EQ(520, total(SPRAYER, 116));

	reopen_with_implement_at(116, 5);
	run(2000);
	EXPECT_EQ((std::vector<std::int32_t>{ 500, 520 }), sets(116));
	EXPECT_EQ(525, total(SPRAYER, 116));
	EXPECT_EQ(std::vector<std::uint64_t>{ SPRAYER }, taskTotals.take_refused_restores());
}

TEST_F(TaskTotalsTest, AReconnectKeepsTheOffset)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	implements[SPRAYER].ignoresSets = true;
	reopen_with_implement_at(116, 20);
	run(2000);
	ASSERT_EQ(520, total(SPRAYER, 116));
	taskTotals.take_refused_restores();

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	implements[SPRAYER].ignoresSets = true;
	implements[SPRAYER].totals[116] = 30;
	run(2000);
	EXPECT_EQ(1u, sets(116).size());
	EXPECT_EQ(530, total(SPRAYER, 116));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(TaskTotalsTest, NoAnswerLeavesTheRestoreForTheNextPoll)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);

	implements[SPRAYER].silent = true;
	reopen_with_implement_at(116, 0);
	run(5000);
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
	EXPECT_EQ(500, total(SPRAYER, 116));
	EXPECT_TRUE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs)) << "left for the next poll";

	implements[SPRAYER].silent = false;
	implements[SPRAYER].totals[116] = 510;
	run(POLL_MS);
	EXPECT_EQ(1u, sets(116).size());
	EXPECT_EQ(510, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, ARestoreThatIsntAnsweredDoesntBlockTheOthers)
{
	TaskStore stored;
	stored.devices.push_back({ SPRAYER, "31303054534554", "<DVC/>" });
	stored.tasks.push_back({ "North", false, { { "T1", "T2", { { 0, 1, 1000, 800 }, { 0, 1, 1001, 800 }, { 0, 1, 1002, 800 } } } } });
	ASSERT_TRUE(stored.save(directory / "tasks.json", "T2"));
	taskTotals.load(directory);
	connect(SPRAYER, { { 1000, true }, { 1001, true }, { 1002, true }, { 116, true } });
	implements[SPRAYER].unsupported = { 1000, 1001, 1002 };

	taskTotals.set_open_field("North");
	run(400);
	implements[SPRAYER].totals[116] = 300;
	run(2 * POLL_MS + 10000);
	EXPECT_EQ(300, total(SPRAYER, 116));
	EXPECT_EQ(800, total(SPRAYER, 1000));
}

TEST_F(TaskTotalsTest, NoAnswerThenALowReportBecomesAnOffset)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);

	implements[SPRAYER].silent = true;
	implements[SPRAYER].ignoresSets = true;
	reopen_with_implement_at(116, 0);
	run(5000);
	EXPECT_EQ(1u, sets(116).size());

	implements[SPRAYER].silent = false;
	implements[SPRAYER].totals[116] = 30;
	run(POLL_MS);
	EXPECT_EQ(1u, sets(116).size());
	EXPECT_EQ(530, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, AnAverageIsNeverAddedUp)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);

	implements[SPRAYER].ignoresSets = true;
	reopen_with_implement_at(262, 140);
	run(2000);
	EXPECT_EQ(std::vector<std::int32_t>{ 150 }, sets(262));
	EXPECT_EQ(140, total(SPRAYER, 262));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(TaskTotalsTest, AReconnectKeepsTheImplementsAverage)
{
	connect(SPRAYER, { { 262, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[262] = 150;
	run(POLL_MS);
	ASSERT_EQ(150, total(SPRAYER, 262));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 262, true } });
	implements[SPRAYER].totals[262] = 170;
	run(500);
	EXPECT_TRUE(sets(262).empty());
	EXPECT_EQ(170, total(SPRAYER, 262));
}

TEST_F(TaskTotalsTest, AnImplementBackWithoutItsAverageGetsItBack)
{
	connect(SPRAYER, { { 262, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[262] = 150;
	run(POLL_MS);
	ASSERT_EQ(150, total(SPRAYER, 262));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 262, true } });
	run(500);
	EXPECT_EQ(std::vector<std::int32_t>{ 150 }, sets(262));
	EXPECT_EQ(150, total(SPRAYER, 262));
}

TEST_F(TaskTotalsTest, AnAverageThatIsntTakenIsNotAnOffset)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);

	implements[SPRAYER].ignoresSets = true;
	reopen_with_implement_at(262, 0);
	run(3000);
	EXPECT_EQ(0, total(SPRAYER, 262));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(TaskTotalsTest, ClosedBeforeTheRestoreWasAnswered)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);

	implements[SPRAYER].silent = true;
	implements[SPRAYER].ignoresSets = true;
	reopen_with_implement_at(116, 20);
	run(TaskTotals::STATUS_SENT_MS + 60);
	ASSERT_EQ(1u, sets(116).size());
	taskTotals.set_open_field("");
	implements[SPRAYER].silent = false;
	run(2000);
	EXPECT_EQ(520, total(SPRAYER, 116));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(TaskTotalsTest, ALateImplementIsSetOnlyOnce)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	holding = true;
	reopen_with_implement_at(116, 0);
	run(1000);
	ASSERT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
	release_held();
	ASSERT_EQ(500, implements[SPRAYER].totals[116]);

	implements[SPRAYER].totals[116] += 10;
	run(2000);
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
	EXPECT_EQ(510, implements[SPRAYER].totals[116]);
	EXPECT_EQ(510, total(SPRAYER, 116));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

// RateController asked for the total just before the field opened again; its answer, the count before the
// implement reset, comes after the restore was sent
TEST_F(TaskTotalsTest, AnAnswerToARequestFromElsewhereIsNotTakenForTheRestore)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	implements[SPRAYER].ignoresSets = true;
	ASSERT_TRUE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs));
	holding = true;
	reopen_with_implement_at(116, 10);
	run(600);
	taskTotals.on_value(SPRAYER, 1, 116, 500);
	release_held();
	run(3000);
	EXPECT_EQ(510, total(SPRAYER, 116));
	EXPECT_EQ(std::vector<std::uint64_t>{ SPRAYER }, taskTotals.take_refused_restores());
}

TEST_F(TaskTotalsTest, ALostAnswerAfterAReconnectIsNotSet)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	run(POLL_MS);
	ASSERT_EQ(500, total(SPRAYER, 116));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	implements[SPRAYER].totals[116] = 560;
	implements[SPRAYER].silent = true;
	run(3 * TIMEOUT_MS);
	EXPECT_TRUE(sets(116).empty());
	implements[SPRAYER].silent = false;
	run(POLL_MS);
	EXPECT_TRUE(sets(116).empty());
	EXPECT_EQ(560, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, ALostRequestAfterAReconnectDoesntCountTheTotalTwice)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	run(POLL_MS);
	ASSERT_EQ(500, total(SPRAYER, 116));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	implements[SPRAYER].silent = true;
	run(TIMEOUT_MS);
	implements[SPRAYER].silent = false;
	holding = true;
	run(STEP_MS);
	release_held();
	holding = true;
	run(STEP_MS);
	run(TaskTotals::SET_APPLIED_MS + STEP_MS);
	release_held();
	run(3000);
	implements[SPRAYER].totals[116] += 5;
	run(POLL_MS);
	EXPECT_EQ(505, total(SPRAYER, 116));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(TaskTotalsTest, LeavingAgainBeforeTheAnswerStillAsksFirst)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	run(POLL_MS);
	ASSERT_EQ(500, total(SPRAYER, 116));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	implements[SPRAYER].silent = true;
	run(100);
	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	implements[SPRAYER].totals[116] = 560;
	run(500);
	EXPECT_TRUE(sets(116).empty());
	EXPECT_EQ(560, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, RequestsFromElsewhereWaitWhileTheirTotalIsCollected)
{
	connect(SPRAYER, { { 116, true }, { 352, true } });
	taskTotals.set_open_field("North");
	run(2000);
	EXPECT_TRUE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs)) << "running";

	implements[SPRAYER].totals[116] = 500;
	taskTotals.set_open_field("");
	run(STEP_MS);
	EXPECT_FALSE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs)) << "pausing";
	run(2000);
	EXPECT_TRUE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs)) << "paused";

	holding = true;
	reopen_with_implement_at(116, 0);
	EXPECT_FALSE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 352, nowMs)) << "starting";
	run(TIMEOUT_MS + 150);
	EXPECT_FALSE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs)) << "restoring";
	EXPECT_TRUE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 352, nowMs)) << "nothing to restore";
	EXPECT_TRUE(taskTotals.allow_request_elsewhere(SPREADER, 1, 116, nowMs)) << "not connected";
	release_held();
	run(2000);
	EXPECT_TRUE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs)) << "restored";
	EXPECT_EQ(500, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, ALateAnswerFromTheLastFieldIsNotTakenForTheNextOne)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	ASSERT_TRUE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs));

	taskTotals.set_open_field("South");
	run(STEP_MS);
	EXPECT_FALSE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, nowMs)) << "starting";
	run(300);
	taskTotals.on_value(SPRAYER, 1, 116, 500);
	run(3000);
	EXPECT_EQ("South", last_task().field);
	EXPECT_EQ(0, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, AReconnectStillWaitsForARequestFromElsewhere)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	run(POLL_MS);
	const std::uint32_t asked = nowMs;
	ASSERT_TRUE(taskTotals.allow_request_elsewhere(SPRAYER, 1, 116, asked));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	run(3000);
	for (const std::uint32_t time : times_sent(116))
	{
		if (time >= asked)
		{
			EXPECT_GE(time, asked + TIMEOUT_MS);
		}
	}
	EXPECT_EQ(500, total(SPRAYER, 116));
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
}

TEST_F(TaskTotalsTest, ValuesAreSavedWhileNoImplementIsConnected)
{
	taskTotals.load(directory);
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	taskTotals.on_value(SPRAYER, 1, 116, 500);
	taskTotals.client_left(SPRAYER);
	run(POLL_MS + 1000);

	TaskStore saved;
	ASSERT_TRUE(saved.load(directory / "tasks.json"));
	ASSERT_FALSE(saved.tasks.empty());
	ASSERT_FALSE(saved.tasks.back().periods.empty());
	const auto &values = saved.tasks.back().periods.back().values;
	const auto found = std::find_if(values.begin(), values.end(), [](const TotalValue &v) { return v.ddi == 116; });
	ASSERT_NE(values.end(), found);
	EXPECT_EQ(500, found->value);
}

TEST_F(TaskTotalsTest, ASetThatWasntSentIsSentAgain)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);
	holding = true;
	taskTotals.set_open_field("North");
	for (int step = 0; step < 100 && sets(262).empty(); step++)
	{
		run(STEP_MS);
	}
	ASSERT_FALSE(sets(262).empty());

	held.clear();
	holding = false;
	taskTotals.set_not_sent(SPRAYER, 1, 262);
	run(2000);
	EXPECT_EQ((std::vector<std::int32_t>{ 150, 150 }), sets(262));
	EXPECT_EQ(150, total(SPRAYER, 262));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(TaskTotalsTest, ALateFinalAnswerIsNotTakenForTheNextField)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	implements[SPRAYER].silent = true;
	taskTotals.set_open_field("South");
	run(2 * TIMEOUT_MS + 600);
	taskTotals.on_value(SPRAYER, 1, 116, 500);
	EXPECT_NE(500, total(SPRAYER, 116));
	implements[SPRAYER].silent = false;
	implements[SPRAYER].totals[116] = 0;
	run(POLL_MS);
	EXPECT_EQ("South", last_task().field);
	EXPECT_EQ(0, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, ALateFinalAnswerAfterAReconnectIsNotTakenForTheNextField)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	implements[SPRAYER].silent = true;
	const std::size_t before = sent.size();
	taskTotals.set_open_field("South");
	for (int step = 0; step < 200 && sent.size() == before; step++)
	{
		run(STEP_MS);
	}
	ASSERT_GT(sent.size(), before);
	ASSERT_FALSE(sent.back().message.setValue);
	const std::uint32_t asked = sent.back().timeMs;

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	run(asked + 1000 - nowMs);
	taskTotals.on_value(SPRAYER, 1, 116, 500);
	EXPECT_NE(500, total(SPRAYER, 116));
	run(POLL_MS);
	EXPECT_EQ("South", last_task().field);
	EXPECT_EQ(0, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, AMeasurementBeforeTheFinalAnswerDoesntLetItIntoTheNextField)
{
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 500;
	implements[SPRAYER].silent = true;
	const std::size_t before = sent.size();
	taskTotals.set_open_field("South");
	for (int step = 0; step < 200 && sent.size() == before; step++)
	{
		run(STEP_MS);
	}
	ASSERT_GT(sent.size(), before);
	ASSERT_FALSE(sent.back().message.setValue);
	const std::uint32_t asked = sent.back().timeMs;

	taskTotals.on_value(SPRAYER, 1, 116, 480);
	implements[SPRAYER].silent = false;
	implements[SPRAYER].totals[116] = 0;
	run(asked + 1000 - nowMs);
	taskTotals.on_value(SPRAYER, 1, 116, 500);
	EXPECT_NE(500, total(SPRAYER, 116));
	run(POLL_MS);
	EXPECT_EQ("South", last_task().field);
	EXPECT_EQ(0, total(SPRAYER, 116));
}

TEST_F(TaskTotalsTest, ASetThatCantBeSentIsTriedTwiceAndTheOthersAreStillPolled)
{
	connect(SPRAYER, { { 116, true } });
	connect(SPREADER, { { 119, false } }, "TEST002");
	close_field_at(116, 500);
	implements[SPRAYER].setsFail = true;
	const std::uint32_t reopened = nowMs;
	reopen_with_implement_at(116, 30);
	run(2 * POLL_MS + 2000);

	EXPECT_EQ((std::vector<std::int32_t>{ 500, 500 }), sets(116));
	EXPECT_EQ(530, total(SPRAYER, 116));
	EXPECT_EQ(std::vector<std::uint64_t>{ SPRAYER }, taskTotals.take_refused_restores());
	const auto asked = times_sent(119);
	EXPECT_GE(std::count_if(asked.begin(), asked.end(), [&](std::uint32_t time) { return time >= reopened; }), 3);
}

// The implement answers the check before it applies the set that went out after the failed one
TEST_F(TaskTotalsTest, ASetAfterOneThatCouldntBeSentIsStillCheckedAgain)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	implements[SPRAYER].setsFail = true;
	reopen_with_implement_at(116, 0);
	for (int step = 0; step < 200 && sets(116).empty(); step++)
	{
		run(STEP_MS);
	}
	ASSERT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));

	implements[SPRAYER].setsFail = false;
	holding = true;
	for (int step = 0; step < 200 && held.size() < 2; step++)
	{
		run(STEP_MS);
	}
	ASSERT_EQ(2u, held.size());
	release_held();
	ASSERT_EQ(500, implements[SPRAYER].totals[116]);

	implements[SPRAYER].totals[116] += 5;
	run(2000);
	EXPECT_EQ((std::vector<std::int32_t>{ 500, 500 }), sets(116));
	EXPECT_EQ(505, total(SPRAYER, 116));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

// The implement never got the stored average, so its 0 doesn't replace it and the next reopen sets it again
TEST_F(TaskTotalsTest, AnAverageThatCouldntBeSentIsKeptForTheNextReopen)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);
	implements[SPRAYER].setsFail = true;
	reopen_with_implement_at(262, 0);
	run(POLL_MS + 2000);
	EXPECT_EQ((std::vector<std::int32_t>{ 150, 150 }), sets(262));
	EXPECT_EQ(150, total(SPRAYER, 262));

	taskTotals.set_open_field("");
	run(2 * TIMEOUT_MS + 500);
	EXPECT_EQ(150, total(SPRAYER, 262));

	implements[SPRAYER].setsFail = false;
	reopen_with_implement_at(262, 0);
	run(2000);
	EXPECT_EQ((std::vector<std::int32_t>{ 150, 150, 150 }), sets(262));
	EXPECT_EQ(150, implements[SPRAYER].totals[262]);
	EXPECT_EQ(150, total(SPRAYER, 262));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(TaskTotalsTest, AnAverageThatCouldntBeSentGivesWayToTheImplementsOwn)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);
	implements[SPRAYER].setsFail = true;
	reopen_with_implement_at(262, 0);
	run(2000);
	ASSERT_EQ((std::vector<std::int32_t>{ 150, 150 }), sets(262));

	implements[SPRAYER].totals[262] = 135;
	run(POLL_MS + 2000);
	EXPECT_EQ(135, total(SPRAYER, 262));
}

TEST_F(TaskTotalsTest, NoTaskIsShownAtFirst)
{
	EXPECT_FALSE(taskTotals.shown_task().has_value());
}

TEST_F(TaskTotalsTest, TheRunningTaskIsShown)
{
	connect(SPRAYER, { { 116, true } });
	open_field("A");
	close_field();
	open_field("B");

	const auto shown = taskTotals.shown_task();
	ASSERT_TRUE(shown.has_value());
	EXPECT_EQ(1u, shown->index);
	EXPECT_TRUE(shown->running);
}

TEST_F(TaskTotalsTest, TheLastStoppedTaskIsShownWhenNoFieldIsOpen)
{
	connect(SPRAYER, { { 116, true } });
	open_field("A");
	close_field();
	open_field("B");
	close_field();
	open_field("A");
	close_field();

	const auto shown = taskTotals.shown_task();
	ASSERT_TRUE(shown.has_value());
	EXPECT_EQ(0u, shown->index);
	EXPECT_FALSE(shown->running);
}

TEST_F(TaskTotalsTest, FinishingWhileTheFieldIsOpenChangesNothingUntilItCloses)
{
	connect(SPRAYER, { { 116, true } });
	open_field("A");
	const auto edgeCount = edges.size();

	EXPECT_TRUE(taskTotals.set_task_finished(0, true));
	run(1000);
	EXPECT_TRUE(taskTotals.is_active());
	EXPECT_EQ(edgeCount, edges.size());

	close_field();
	open_field("A");
	ASSERT_EQ(2u, taskTotals.get_store().tasks.size());
	EXPECT_TRUE(taskTotals.get_store().tasks[0].finished);
}

TEST_F(TaskTotalsTest, KeepingItOpenAgainResumesTheSameTask)
{
	connect(SPRAYER, { { 116, true } });
	open_field("A");
	EXPECT_TRUE(taskTotals.set_task_finished(0, true));
	EXPECT_TRUE(taskTotals.set_task_finished(0, false));
	close_field();
	open_field("A");

	ASSERT_EQ(1u, taskTotals.get_store().tasks.size());
	EXPECT_EQ(2u, taskTotals.get_store().tasks[0].periods.size());
}

TEST_F(TaskTotalsTest, AnUnknownTaskIsRefused)
{
	EXPECT_FALSE(taskTotals.set_task_finished(5, true));

	connect(SPRAYER, { { 116, true } });
	open_field("A");
	EXPECT_FALSE(taskTotals.set_task_finished(1, true));
}

TEST_F(TaskTotalsTest, TheFlagIsSavedAtOnce)
{
	taskTotals.load(directory);
	connect(SPRAYER, { { 116, true } });
	open_field("A");
	ASSERT_TRUE(taskTotals.set_task_finished(0, true));

	TaskStore saved;
	ASSERT_TRUE(saved.load(directory / "tasks.json"));
	ASSERT_EQ(1u, saved.tasks.size());
	EXPECT_TRUE(saved.tasks[0].finished);
}

TEST_F(TaskTotalsTest, AnInterruptedTaskIsReportedUntilAFieldOpens)
{
	load_interrupted_task();
	EXPECT_FALSE(taskTotals.interrupted_field().has_value()) << "before AgOpenGPS says anything";
	taskTotals.set_open_field("");
	run(STEP_MS);
	EXPECT_EQ("North", taskTotals.interrupted_field());
	open_field("South");
	EXPECT_FALSE(taskTotals.interrupted_field().has_value()) << "another field is open";
	close_field();
	EXPECT_FALSE(taskTotals.interrupted_field().has_value()) << "after it closed";
}

TEST_F(TaskTotalsTest, FinishingAnInterruptedTaskEndsTheReport)
{
	load_interrupted_task();
	taskTotals.set_open_field("");
	run(STEP_MS);
	ASSERT_TRUE(taskTotals.set_task_finished(0, true));
	EXPECT_FALSE(taskTotals.interrupted_field().has_value());
	ASSERT_TRUE(taskTotals.set_task_finished(0, false));
	EXPECT_EQ("North", taskTotals.interrupted_field());
}

TEST_F(TaskTotalsTest, AFieldClosedJustBeforeTheTcStopsIsNotInterrupted)
{
	taskTotals.load(directory);
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	TaskStore running;
	ASSERT_TRUE(running.load(directory / "tasks.json"));
	EXPECT_EQ(0u, running.interrupted);

	taskTotals.set_open_field("");
	TaskStore closed;
	ASSERT_TRUE(closed.load(directory / "tasks.json"));
	EXPECT_FALSE(closed.interrupted.has_value());
}

TEST_F(TaskTotalsTest, ATaskIsSavedAsSoonAsItStarts)
{
	taskTotals.load(directory);
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(TaskTotals::STATUS_SENT_MS + STEP_MS);
	ASSERT_TRUE(sent.empty()) << "before the first request";

	TaskStore saved;
	ASSERT_TRUE(saved.load(directory / "tasks.json"));
	ASSERT_EQ(1u, saved.tasks.size());
	EXPECT_EQ("North", saved.tasks[0].field);
	EXPECT_EQ(0u, saved.interrupted);
}

TEST_F(TaskTotalsTest, TheFinalTotalsAreSavedWithTheTimeTheFieldClosed)
{
	taskTotals.load(directory);
	connect(SPRAYER, { { 116, true } });
	taskTotals.set_open_field("North");
	run(2000);
	implements[SPRAYER].totals[116] = 700;
	taskTotals.set_open_field("");
	run(STEP_MS);
	const std::string closedAt = last_task().periods.back().stop;
	ASSERT_FALSE(closedAt.empty());
	run(CLOSE_MS);

	TaskStore saved;
	ASSERT_TRUE(saved.load(directory / "tasks.json"));
	ASSERT_EQ(1u, saved.tasks.size());
	const TaskPeriod &period = saved.tasks[0].periods.back();
	EXPECT_EQ(closedAt, period.stop);
	ASSERT_EQ(1u, period.values.size());
	EXPECT_EQ(700, period.values[0].value);
}

TEST_F(TaskTotalsTest, ThePeriodKeepsWhenEachImplementWasConnected)
{
	connect(SPRAYER, { { 116, true } });
	open_field("North");
	connect(SPREADER, {});
	taskTotals.client_left(SPREADER);
	connect(SPREADER, {});
	close_field();

	const TaskPeriod first = last_task().periods.back();
	ASSERT_EQ(3u, first.allocations.size());
	const DeviceAllocation &sprayer = first.allocations[0];
	EXPECT_EQ(0u, sprayer.device);
	EXPECT_EQ(first.start, sprayer.start);
	EXPECT_EQ(first.stop, sprayer.stop);
	const DeviceAllocation &spreader = first.allocations[1];
	const DeviceAllocation &spreaderBack = first.allocations[2];
	EXPECT_EQ(1u, spreader.device);
	EXPECT_LT(first.start, spreader.start);
	EXPECT_LT(spreader.start, spreader.stop);
	EXPECT_EQ(1u, spreaderBack.device);
	EXPECT_LT(spreader.stop, spreaderBack.start);
	EXPECT_EQ(first.stop, spreaderBack.stop);

	taskTotals.client_left(SPREADER);
	implements.erase(SPREADER);
	open_field("North");
	const TaskPeriod &second = last_task().periods.back();
	ASSERT_EQ(1u, second.allocations.size()) << "only the one that is still there";
	EXPECT_EQ(0u, second.allocations[0].device);
	EXPECT_EQ(second.start, second.allocations[0].start);
	EXPECT_TRUE(second.allocations[0].stop.empty());
}

TEST_F(TaskTotalsTest, ImplementsComingAndGoingWhileATaskStartsAreKept)
{
	taskTotals.set_open_field("North");
	run(TaskTotals::STATUS_SENT_MS + STEP_MS);
	connect(SPRAYER, { { 116, false } });
	implements[SPRAYER].totals[116] = 50;
	connect(SPREADER, {});
	taskTotals.client_left(SPREADER);
	implements.erase(SPREADER);
	ASSERT_TRUE(sent.empty()) << "still starting";

	run(2000);
	EXPECT_EQ(50, total(SPRAYER, 116));
	const std::vector<DeviceAllocation> &allocations = last_task().periods.back().allocations;
	ASSERT_EQ(2u, allocations.size());
	EXPECT_TRUE(allocations[0].stop.empty());
	EXPECT_FALSE(allocations[1].stop.empty());
}

TEST_F(TaskTotalsTest, ImplementsThatConnectAfterTheFieldClosedCountForTheNextOne)
{
	connect(SPRAYER, { { 116, false } });
	open_field("North");
	taskTotals.set_open_field("");
	connect(SPREADER, { { 119, false } });
	implements[SPREADER].totals[119] = 700;
	taskTotals.on_value(SPREADER, 1, 119, 700);
	run(STEP_MS);
	connect(SEEDER, { { 271, false } });
	implements[SEEDER].totals[271] = 800;
	taskTotals.on_value(SEEDER, 1, 271, 800);
	run(CLOSE_MS);

	ASSERT_FALSE(taskTotals.shown_task()->running);
	EXPECT_EQ(1u, last_task().periods.back().allocations.size());
	EXPECT_FALSE(total(SPREADER, 119).has_value()) << "connected before the next update";
	EXPECT_FALSE(total(SEEDER, 271).has_value()) << "connected while closing";
	EXPECT_TRUE(times_sent(119).empty() && times_sent(271).empty()) << "asking them would only hold up the next field";

	open_field("South");
	EXPECT_EQ(700, total(SPREADER, 119));
	EXPECT_EQ(800, total(SEEDER, 271));
	EXPECT_EQ(3u, last_task().periods.back().allocations.size());
}

TEST_F(TaskTotalsTest, AnEarlierImplementBackAfterTheFieldClosedKeepsItsTotal)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 700);
	taskTotals.client_left(SPRAYER);
	open_field("North");
	taskTotals.set_open_field("");
	run(STEP_MS);
	connect(SPRAYER, { { 116, true } });
	sent.clear();
	run(CLOSE_MS);

	ASSERT_FALSE(taskTotals.shown_task()->running);
	EXPECT_EQ(700, total(SPRAYER, 116));
	EXPECT_TRUE(sent.empty()) << "asking it would only hold up the next field";
}

TEST_F(TaskTotalsTest, AFieldClosedAndReopenedWhileItsTaskStartsGetsANewPeriod)
{
	taskTotals.set_open_field("North");
	run(TaskTotals::STATUS_SENT_MS + STEP_MS);
	ASSERT_TRUE(sent.empty()) << "still starting";
	taskTotals.set_open_field("");
	connect(SPREADER, { { 119, false } });
	implements[SPREADER].totals[119] = 700;
	taskTotals.set_open_field("North");
	run(5000);

	ASSERT_EQ(1u, taskTotals.get_store().tasks.size());
	const std::vector<TaskPeriod> &periods = last_task().periods;
	ASSERT_EQ(2u, periods.size());
	EXPECT_FALSE(periods[0].stop.empty());
	EXPECT_TRUE(periods[0].allocations.empty());
	EXPECT_TRUE(periods[1].stop.empty());
	EXPECT_EQ(1u, periods[1].allocations.size());
	EXPECT_EQ(700, total(SPREADER, 119));
}

TEST_F(TaskTotalsTest, NotSettableValuesAreFlagged)
{
	connect(SPRAYER, { { 116, true }, { 271, false } });
	open_field("A");
	run(2000);

	const std::vector<TotalValue> &values = last_task().periods.back().values;
	ASSERT_EQ(2u, values.size());
	for (const TotalValue &value : values)
	{
		EXPECT_EQ(value.ddi == 116, value.settable) << "DDI " << value.ddi;
	}
}

TEST_F(TaskTotalsTest, AStoredValueTakesTheSettableFlagOfItsTotal)
{
	TaskStore stored;
	stored.devices.push_back({ SPRAYER, "31303054534554", "<DVC/>" });
	stored.tasks.push_back({ "North", false, { { "T1", "T2", { { 0, 1, 271, 800 } } } } });
	ASSERT_TRUE(stored.save(directory / "tasks.json", "T2"));
	taskTotals.load(directory);
	ASSERT_TRUE(taskTotals.get_store().tasks[0].periods[0].values[0].settable);
	connect(SPRAYER, { { 271, false } });

	taskTotals.set_open_field("North");
	run(2000);
	ASSERT_EQ(1u, taskTotals.get_store().tasks.size());
	ASSERT_EQ(1u, last_task().periods.back().values.size());
	EXPECT_FALSE(last_task().periods.back().values[0].settable);
}

TEST_F(TaskTotalsTest, ReadTimesListConnectedImplements)
{
	connect(SPRAYER, { { 116, true } });
	auto times = taskTotals.read_times();
	ASSERT_EQ(1u, times.size());
	EXPECT_TRUE(times.at(0).empty());

	open_field("A");
	run(2000);
	times = taskTotals.read_times();
	ASSERT_EQ(1u, times.size());
	EXPECT_FALSE(times.at(0).empty());

	taskTotals.client_left(SPRAYER);
	EXPECT_TRUE(taskTotals.read_times().empty());
}

class OfficeTaskTest : public TaskTotalsTest
{
protected:
	void SetUp() override
	{
		TaskTotalsTest::SetUp();
		taskTotals.load(directory);
		taskTotals.set_office_folder(OFFICE_FOLDER);
	}

	OfficeTotal office_total(std::uint16_t ddi, std::int32_t value, std::uint64_t client = SPRAYER)
	{
		return { client, SPRAYER_LABEL, 1, ddi, value };
	}

	OfficeLink office_task(const std::string &id, const std::vector<OfficeTotal> &totals = {})
	{
		return { OFFICE_FOLDER, id, "Task " + id, totals };
	}

	bool pick(const std::optional<OfficeLink> &to)
	{
		const auto visit = taskTotals.current_visit();
		return visit && taskTotals.move_visit(*visit, to);
	}

	std::optional<std::int64_t> value(const TaskStore &store, std::size_t record, std::uint16_t ddi, std::uint64_t client = SPRAYER) const
	{
		const auto device = std::find_if(store.devices.begin(), store.devices.end(), [client](const TaskDevice &d) { return d.name == client; });
		if (device == store.devices.end() || store.tasks.at(record).periods.empty())
		{
			return std::nullopt;
		}
		for (const TotalValue &total : store.tasks.at(record).periods.back().values)
		{
			if (total.device == static_cast<std::size_t>(device - store.devices.begin()) && total.element == 1 && total.ddi == ddi)
			{
				return total.value;
			}
		}
		return std::nullopt;
	}

	std::optional<std::int64_t> value(std::size_t record, std::uint16_t ddi, std::uint64_t client = SPRAYER) const
	{
		return value(taskTotals.get_store(), record, ddi, client);
	}

	/// @returns the values of the record's last visit, by position of the device in the store
	std::map<std::size_t, std::int64_t> values_by_device(std::size_t record, std::uint16_t ddi) const
	{
		std::map<std::size_t, std::int64_t> values;
		for (const TotalValue &total : taskTotals.get_store().tasks.at(record).periods.back().values)
		{
			if (total.ddi == ddi)
			{
				values[total.device] = total.value;
			}
		}
		return values;
	}

	/// Leaves the sprayer in the store as device 0, then with an extension of its structure label also as device 1
	void store_two_configurations()
	{
		connect(SPRAYER, { { 116, true } });
		open_field("Old");
		run(2000);
		taskTotals.client_left(SPRAYER);
		connect(SPRAYER, { { 116, true } }, "TEST001", { 1 });
		run(2000);
		close_field();
	}

	const Task &record(std::size_t index) const
	{
		return taskTotals.get_store().tasks.at(index);
	}

	void count_to(std::uint16_t ddi, std::int32_t value)
	{
		implements[SPRAYER].totals[ddi] = value;
		run(POLL_MS);
	}

	void start_second_visit()
	{
		connect(SPRAYER, { { 116, true } });
		close_field_at(116, 500);
		open_field("North");
		count_to(116, 620);
	}

	/// Opens "North" again, with 500 in its record and in the implement
	void reopen_at_500()
	{
		connect(SPRAYER, { { 116, true } });
		close_field_at(116, 500);
		open_field("North");
		run(2000);
	}

	/// Runs until a new request, or with `set` a new set, of this total goes out
	void run_until_sent(std::uint16_t ddi, bool set)
	{
		const auto count = [this, ddi, set] {
			return std::count_if(sent.begin(), sent.end(), [ddi, set](const Sent &s) { return s.message.ddi == ddi && s.message.setValue.has_value() == set; });
		};
		const auto before = count();
		for (std::uint32_t done = 0; done < 5000 && count() == before; done += STEP_MS)
		{
			run(STEP_MS);
		}
		EXPECT_GT(count(), before) << (set ? "set" : "request") << " of DDI " << ddi;
	}

	/// Sends the next set and loses one answer after it, then the implement counts 700 and the field closes
	void miss_one_answer_and_work()
	{
		run_until_sent(116, true);
		implements[SPRAYER].silent = true;
		run_until_sent(116, false);
		implements[SPRAYER].silent = false;
		run(3000);
		implements[SPRAYER].totals[116] += 700;
		close_field();
	}

	std::size_t current_record() const
	{
		return taskTotals.current_visit().value().task;
	}
};

TEST_F(OfficeTaskTest, MovingSplitsTheVisitOff)
{
	start_second_visit();
	const std::size_t edgesBefore = edges.size();
	ASSERT_TRUE(pick(office_task("T1")));
	EXPECT_EQ(120, value(1, 116));
	EXPECT_EQ(500, value(0, 116));
	EXPECT_EQ(1u, record(0).periods.size());

	count_to(116, 650);
	EXPECT_EQ(150, value(1, 116));
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
	EXPECT_EQ(edgesBefore, edges.size());
	EXPECT_TRUE(taskTotals.is_active());
}

TEST_F(OfficeTaskTest, ChangingThePickAndGoingBackAddsUp)
{
	start_second_visit();
	ASSERT_TRUE(pick(office_task("T1")));
	count_to(116, 650);
	EXPECT_EQ(150, value(1, 116));

	ASSERT_TRUE(pick(office_task("T2", { office_total(116, 1000) })));
	EXPECT_EQ(1150, value(2, 116));
	count_to(116, 700);
	EXPECT_EQ(1200, value(2, 116));
	EXPECT_TRUE(record(1).periods.empty());

	ASSERT_TRUE(pick(std::nullopt));
	EXPECT_EQ(700, value(0, 116));
	EXPECT_TRUE(record(1).periods.empty());
	EXPECT_TRUE(record(2).periods.empty());
	EXPECT_EQ(3u, taskTotals.get_store().tasks.size());
	count_to(116, 710);
	EXPECT_EQ(710, value(0, 116));
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
}

TEST_F(OfficeTaskTest, AHugeOfficeTotalLosesNothing)
{
	constexpr std::int32_t HUGE_TOTAL = std::numeric_limits<std::int32_t>::max() - 10;
	start_second_visit();
	close_field();
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, HUGE_TOTAL) })));
	EXPECT_EQ(std::int64_t{ HUGE_TOTAL } + 120, value(1, 116));
	ASSERT_TRUE(pick(std::nullopt));
	EXPECT_EQ(620, value(0, 116));
}

TEST_F(OfficeTaskTest, TheNextVisitSetsTheImplementRight)
{
	start_second_visit();
	ASSERT_TRUE(pick(office_task("T1")));
	count_to(116, 650);
	EXPECT_EQ(150, value(1, 116));

	close_field();
	open_field("North");
	ASSERT_FALSE(sets(116).empty());
	EXPECT_EQ(150, sets(116).back());
	EXPECT_EQ(1u, taskTotals.current_visit().value().task);
	count_to(116, 160);
	EXPECT_EQ(160, value(1, 116));
}

TEST_F(OfficeTaskTest, PickedWhileTotalsAreRestored)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	holding = true;
	taskTotals.set_open_field("North");
	run(900);
	ASSERT_TRUE(pick(office_task("T1")));
	EXPECT_EQ(0, value(1, 116));

	release_held();
	run(2000);
	EXPECT_EQ(500, value(0, 116));
	EXPECT_EQ(0, value(1, 116));
	count_to(116, 530);
	EXPECT_EQ(30, value(1, 116));
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
}

TEST_F(OfficeTaskTest, PickedWhileTheImplementRefusesItsTotals)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	implements[SPRAYER].ignoresSets = true;
	holding = true;
	taskTotals.set_open_field("North");
	run(900);
	ASSERT_TRUE(pick(office_task("T1")));
	EXPECT_EQ(0, value(1, 116));

	release_held();
	run(2000);
	EXPECT_EQ(0, implements[SPRAYER].totals[116]);
	EXPECT_EQ(500, value(0, 116));
	EXPECT_EQ(0, value(1, 116));
	count_to(116, 30);
	EXPECT_EQ(30, value(1, 116));
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
}

TEST_F(OfficeTaskTest, PickedBeforeTheTotalsAreRestored)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	taskTotals.set_open_field("North");
	run(STEP_MS);
	ASSERT_TRUE(pick(office_task("T1")));

	run(2000);
	EXPECT_TRUE(sets(116).empty());
	EXPECT_EQ(0, value(1, 116));
	count_to(116, 30);
	EXPECT_EQ(30, value(1, 116));
}

TEST_F(OfficeTaskTest, PickedDuringAndAfterClosing)
{
	start_second_visit();
	implements[SPRAYER].totals[116] = 640;
	taskTotals.set_open_field("");
	run(STEP_MS);
	ASSERT_TRUE(pick(office_task("T1")));
	run(CLOSE_MS);
	EXPECT_EQ(140, value(1, 116));

	ASSERT_TRUE(pick(office_task("T2")));
	EXPECT_EQ(140, value(2, 116));
	EXPECT_TRUE(record(1).periods.empty());

	const auto old = taskTotals.current_visit();
	ASSERT_TRUE(old.has_value());
	open_field("South");
	EXPECT_FALSE(taskTotals.move_visit(*old, std::nullopt));
	ASSERT_EQ(4u, taskTotals.get_store().tasks.size());
	EXPECT_EQ(1u, record(0).periods.size());
	EXPECT_EQ(0u, record(1).periods.size());
	EXPECT_EQ(1u, record(2).periods.size());
	EXPECT_EQ(1u, record(3).periods.size());
}

TEST_F(OfficeTaskTest, PickedAfterARestart)
{
	start_second_visit();
	close_field();

	TaskTotals later{ [this] { return next_time(); } };
	later.load(directory);
	later.set_office_folder(OFFICE_FOLDER);
	const auto visit = later.current_visit();
	ASSERT_TRUE(visit.has_value());
	ASSERT_TRUE(later.move_visit(*visit, office_task("T1")));
	EXPECT_EQ(120, value(later.get_store(), 1, 116));
	EXPECT_EQ(500, value(later.get_store(), 0, 116));

	TaskTotals last{ [this] { return next_time(); } };
	last.load(directory);
	last.set_office_folder(OFFICE_FOLDER);
	const auto moved = last.current_visit();
	ASSERT_TRUE(moved.has_value());
	ASSERT_TRUE(last.move_visit(*moved, std::nullopt));
	EXPECT_EQ(620, value(last.get_store(), 0, 116));
	EXPECT_TRUE(last.get_store().tasks.at(1).periods.empty());
}

TEST_F(OfficeTaskTest, AnInterruptedVisitStaysInterruptedWhenPicked)
{
	load_interrupted_task();
	ASSERT_FALSE(HasFatalFailure());
	taskTotals.set_open_field("");
	EXPECT_EQ("North", taskTotals.interrupted_field());

	ASSERT_TRUE(pick(office_task("T1")));
	EXPECT_EQ("North", taskTotals.interrupted_field());
	ASSERT_TRUE(taskTotals.set_task_finished(1, true));
	EXPECT_FALSE(taskTotals.interrupted_field().has_value());
}

TEST_F(OfficeTaskTest, AverageAndLifetimeStayAsReported)
{
	connect(SPRAYER, { { 116, true }, { 262, true }, { 271, false } });
	open_field("North");
	implements[SPRAYER].totals = { { 116, 500 }, { 262, 150 }, { 271, 7000 } };
	close_field();
	open_field("North");
	implements[SPRAYER].totals = { { 116, 620 }, { 262, 140 }, { 271, 7100 } };
	run(POLL_MS);

	ASSERT_TRUE(pick(office_task("T1", { office_total(262, 99), office_total(271, 50) })));
	EXPECT_EQ(120, value(1, 116));
	EXPECT_EQ(140, value(1, 262));
	EXPECT_EQ(7100, value(1, 271));
	run(POLL_MS);
	EXPECT_EQ(120, value(1, 116));
	EXPECT_EQ(140, value(1, 262));
	EXPECT_EQ(7100, value(1, 271));
	EXPECT_EQ(500, value(0, 116));
	EXPECT_EQ(150, value(0, 262));
	EXPECT_EQ(7000, value(0, 271));
}

TEST_F(OfficeTaskTest, ALifetimeTotalIsNeverCorrected)
{
	connect(SPRAYER, { { 271, false } });
	run(100);
	taskTotals.client_left(SPRAYER);
	open_field("North");
	ASSERT_TRUE(pick(office_task("T1", { office_total(271, 77) })));
	connect(SPRAYER, { { 271, false } });
	ASSERT_TRUE(pick(std::nullopt));
	implements[SPRAYER].totals[271] = 1000;
	run(2 * POLL_MS);
	EXPECT_EQ(1000, value(0, 271));
}

TEST_F(OfficeTaskTest, APickBeforeTheRestoresSetsTheTasksAverage)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);
	taskTotals.set_open_field("North");
	run(20);
	ASSERT_TRUE(pick(office_task("T1", { office_total(262, 99) })));
	run(3000);
	EXPECT_EQ(std::vector<std::int32_t>{ 99 }, sets(262));
}

TEST_F(OfficeTaskTest, AnImplementThatCountedNothingLeavesTheAverage)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);
	implements[SPRAYER].silent = true;
	open_field("North");
	ASSERT_TRUE(pick(office_task("T1", { office_total(262, 99) })));
	EXPECT_EQ(99, value(1, 262));
	close_field();
	EXPECT_EQ(99, value(1, 262));
	ASSERT_TRUE(pick(std::nullopt));
	EXPECT_EQ(150, value(0, 262));
}

TEST_F(OfficeTaskTest, AnImplementBackAfterThePickIsCountedOnce)
{
	start_second_visit();
	ASSERT_TRUE(pick(office_task("T1")));
	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	implements[SPRAYER].totals[116] = 640;
	run(2000);
	EXPECT_EQ(140, value(1, 116));
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));

	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true } });
	run(2000);
	ASSERT_FALSE(sets(116).empty());
	EXPECT_EQ(640, sets(116).back());
	count_to(116, 650);
	EXPECT_EQ(150, value(1, 116));
}

TEST_F(OfficeTaskTest, AnImplementThatDidntTakePartStaysBehind)
{
	connect(SPRAYER, { { 116, true } });
	connect(SPREADER, { { 116, true } });
	open_field("North");
	implements[SPRAYER].totals[116] = 500;
	implements[SPREADER].totals[116] = 80;
	close_field();
	taskTotals.client_left(SPREADER);
	open_field("North");
	count_to(116, 620);

	ASSERT_TRUE(pick(office_task("T1")));
	EXPECT_EQ(120, value(1, 116));
	EXPECT_FALSE(value(1, 116, SPREADER).has_value());
	EXPECT_EQ(80, value(0, 116, SPREADER));

	ASSERT_TRUE(pick(office_task("T2", { office_total(116, 70, SPREADER) })));
	EXPECT_EQ(70, value(2, 116, SPREADER));
	EXPECT_EQ(120, value(2, 116));
}

TEST_F(OfficeTaskTest, ATotalFirstReportedAfterThePick)
{
	connect(SPRAYER, { { 116, true }, { 117, true } });
	implements[SPRAYER].unsupported = { 117 };
	open_field("North");
	ASSERT_TRUE(pick(office_task("T1", { office_total(117, 300) })));
	EXPECT_EQ(300, value(1, 117));

	implements[SPRAYER].unsupported.clear();
	implements[SPRAYER].totals[117] = 20;
	run(2 * POLL_MS);
	EXPECT_EQ(320, value(1, 117));
	EXPECT_TRUE(sets(117).empty());
}

TEST_F(OfficeTaskTest, OfficeTotalsOfALateImplement)
{
	open_field("North");
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 900) })));
	connect(SPRAYER, { { 116, true } });
	run(2000);
	EXPECT_EQ(std::vector<std::int32_t>{ 900 }, sets(116));
	count_to(116, 950);
	EXPECT_EQ(950, value(1, 116));

	ASSERT_TRUE(pick(std::nullopt));
	EXPECT_EQ(50, value(0, 116));
	count_to(116, 960);
	EXPECT_EQ(60, value(0, 116));
}

TEST_F(OfficeTaskTest, OfficeTotalsNeedTheSameImplement)
{
	TaskStore stored;
	stored.devices.push_back({ SPRAYER, std::string("4241") + SPRAYER_LABEL, R"(<DVC><DET E="1"><DOR A="900"/></DET><DPD A="900" B="0074" C="2" D="16"/></DVC>)" });
	stored.tasks.push_back({ "North", false, { { "T1", "T2", {} } } });
	ASSERT_TRUE(stored.save(directory / "tasks.json", "T2"));
	taskTotals.load(directory);

	const OfficeTotal otherName = office_total(116, 1, SPREADER);
	OfficeTotal otherLabel = office_total(116, 2);
	otherLabel.structureLabel = "31303054534555";
	OfficeTotal shortLabel = office_total(116, 3);
	shortLabel.structureLabel = "54";
	ASSERT_TRUE(pick(office_task("T1", { otherName, otherLabel, shortLabel })));
	EXPECT_TRUE(record(1).periods.back().values.empty());

	ASSERT_TRUE(pick(office_task("T2", { office_total(116, 900) })));
	ASSERT_EQ(1u, record(2).periods.back().values.size());
	EXPECT_EQ(900, record(2).periods.back().values.front().value);
}

TEST_F(OfficeTaskTest, OfficeTotalsNeedATotalOfTheImplement)
{
	connect(SPRAYER, { { 116, true } });
	open_field("North");
	ASSERT_TRUE(pick(office_task("T1", { office_total(134, 900) })));
	EXPECT_FALSE(value(1, 134).has_value());
}

TEST_F(OfficeTaskTest, AnOfficeTotalGoesToTheConfigurationThatTookPart)
{
	store_two_configurations();
	open_field("North");
	run(POLL_MS);
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	const std::map<std::size_t, std::int64_t> expected = { { 1, 1000 } };
	EXPECT_EQ(expected, values_by_device(current_record(), 116));
}

TEST_F(OfficeTaskTest, AnOfficeTotalOfTwoConfigurationsWaitsForTheImplement)
{
	store_two_configurations();
	taskTotals.client_left(SPRAYER);
	open_field("North");
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	EXPECT_TRUE(values_by_device(current_record(), 116).empty());

	connect(SPRAYER, { { 116, true } }, "TEST001", { 1 });
	const std::map<std::size_t, std::int64_t> expected = { { 1, 1000 } };
	EXPECT_EQ(expected, values_by_device(current_record(), 116));
}

TEST_F(OfficeTaskTest, AnOfficeTotalMovesToANewConfigurationOnce)
{
	connect(SPRAYER, { { 116, true } });
	open_field("Old");
	run(2000);
	close_field();
	taskTotals.client_left(SPRAYER);
	open_field("North");
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	const std::map<std::size_t, std::int64_t> before = { { 0, 1000 } };
	EXPECT_EQ(before, values_by_device(current_record(), 116));

	connect(SPRAYER, { { 116, true } }, "TEST001", { 1 });
	run(2000);
	count_to(116, 1050);
	const std::map<std::size_t, std::int64_t> after = { { 1, 1050 } };
	EXPECT_EQ(after, values_by_device(current_record(), 116));

	ASSERT_TRUE(pick(std::nullopt));
	const std::map<std::size_t, std::int64_t> own = { { 1, 50 } };
	EXPECT_EQ(own, values_by_device(current_record(), 116));
}

TEST_F(OfficeTaskTest, AWorkedOnOfficeTotalStaysWithItsConfiguration)
{
	connect(SPRAYER, { { 116, true } });
	open_field("North");
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	run(2000);
	count_to(116, 1200);
	close_field();
	taskTotals.client_left(SPRAYER);

	connect(SPRAYER, { { 116, true } }, "TEST001", { 1 });
	open_field("North");
	run(2000);
	count_to(116, 30);
	const std::map<std::size_t, std::int64_t> expected = { { 0, 1200 }, { 1, 30 } };
	EXPECT_EQ(expected, values_by_device(current_record(), 116));
}

TEST_F(OfficeTaskTest, EachConfigurationKeepsItsOwnOfficeTotal)
{
	store_two_configurations();
	open_field("North");
	run(POLL_MS);
	OfficeTotal extended = office_total(116, 500);
	extended.structureLabel = std::string("01") + SPRAYER_LABEL;
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000), extended })));
	const std::map<std::size_t, std::int64_t> expected = { { 0, 1000 }, { 1, 500 } };
	EXPECT_EQ(expected, values_by_device(current_record(), 116));
}

TEST_F(OfficeTaskTest, FinishedGoesAlong)
{
	start_second_visit();
	close_field();
	ASSERT_TRUE(taskTotals.set_task_finished(0, true));

	EXPECT_TRUE(pick(std::nullopt));
	ASSERT_EQ(1u, taskTotals.get_store().tasks.size());
	EXPECT_EQ(2u, record(0).periods.size());
	EXPECT_TRUE(record(0).finished);

	ASSERT_TRUE(pick(office_task("T1")));
	EXPECT_TRUE(record(1).finished);
	EXPECT_FALSE(record(0).finished);

	open_field("North");
	EXPECT_EQ(0u, taskTotals.current_visit().value().task);
	EXPECT_FALSE(pick(office_task("T1")));
	EXPECT_EQ(0u, taskTotals.current_visit().value().task);
	EXPECT_EQ(2u, record(0).periods.size());
}

TEST_F(OfficeTaskTest, ASecondFieldNameGoesOnInTheSameRecord)
{
	start_second_visit();
	ASSERT_TRUE(pick(office_task("T1")));
	EXPECT_EQ(120, value(1, 116));
	close_field();
	open_field("North 2");
	count_to(116, 40);

	ASSERT_TRUE(pick(office_task("T1")));
	EXPECT_EQ(160, value(1, 116));
	EXPECT_EQ("North 2", record(1).field);
	EXPECT_EQ(2u, record(1).periods.size());
	taskTotals.set_open_field("North 2");
	run(1000);
	EXPECT_TRUE(taskTotals.shown_task().value().running);

	ASSERT_TRUE(pick(std::nullopt));
	EXPECT_EQ(120, value(1, 116));
	EXPECT_EQ("North", record(1).field);
	EXPECT_EQ("North 2", record(2).field);
	EXPECT_EQ(40, value(2, 116));
}

TEST_F(OfficeTaskTest, ThePausedOfficeTaskGoesOn)
{
	start_second_visit();
	ASSERT_TRUE(pick(office_task("T1")));
	close_field();
	open_field("North");
	EXPECT_EQ(1u, taskTotals.current_visit().value().task);

	close_field();
	ASSERT_TRUE(taskTotals.set_task_finished(1, true));
	open_field("North");
	EXPECT_EQ(0u, taskTotals.current_visit().value().task);
}

TEST_F(OfficeTaskTest, TheTaskOfTheFieldsLastVisitGoesOn)
{
	connect(SPRAYER, { { 116, true } });
	open_field("North");
	ASSERT_TRUE(pick(office_task("A")));
	close_field();
	open_field("North");
	ASSERT_TRUE(pick(office_task("B")));
	close_field();
	open_field("North 2");
	ASSERT_TRUE(pick(office_task("B")));
	close_field();
	open_field("North");
	const Task &current = record(taskTotals.current_visit().value().task);
	EXPECT_EQ("B", current.office.value().task);
	EXPECT_EQ("North", current.field);
}

TEST_F(OfficeTaskTest, TheLastVisitIsKnownWhenTheClockGoesBack)
{
	open_field("North");
	close_field();
	clockCalls = 0;
	open_field("South");
	close_field();
	EXPECT_EQ("South", record(taskTotals.current_visit().value().task).field);
}

TEST_F(OfficeTaskTest, ATaskOfAnotherOfficeFileIsNotResumed)
{
	start_second_visit();
	ASSERT_TRUE(pick(office_task("T1")));
	close_field();
	taskTotals.set_office_folder("0002_b");
	open_field("North");
	EXPECT_EQ(0u, taskTotals.current_visit().value().task);
}

TEST_F(OfficeTaskTest, ATaskOfAnotherOfficeFileIsNotPicked)
{
	start_second_visit();
	taskTotals.set_office_folder("0002_b");
	EXPECT_FALSE(pick(office_task("T1")));
	EXPECT_EQ(1u, taskTotals.get_store().tasks.size());
}

TEST_F(OfficeTaskTest, ANewOfficeFileDuringAVisitLeavesItWhereItIs)
{
	start_second_visit();
	ASSERT_TRUE(pick(office_task("T1")));
	taskTotals.set_office_folder("0002_b");
	count_to(116, 650);
	EXPECT_EQ(150, value(1, 116));

	taskTotals.set_open_field("North");
	count_to(116, 660);
	EXPECT_EQ(1u, taskTotals.current_visit().value().task);
	EXPECT_EQ(1u, record(1).periods.size());
	EXPECT_EQ(160, value(1, 116));

	close_field();
	open_field("North");
	EXPECT_EQ(0u, taskTotals.current_visit().value().task);
	EXPECT_EQ(500, sets(116).back());
	count_to(116, 510);
	EXPECT_EQ(510, value(0, 116));
	EXPECT_EQ(160, value(1, 116));
}

TEST_F(OfficeTaskTest, ANewOfficeFileWhileTheTaskListIsOpen)
{
	start_second_visit();
	const Visit listed = taskTotals.current_visit().value();
	ASSERT_TRUE(taskTotals.move_visit(listed, office_task("T1")));
	const Visit visit = taskTotals.current_visit().value();
	taskTotals.set_office_folder("0002_b");
	EXPECT_FALSE(taskTotals.move_visit(visit, office_task("T2")));
	EXPECT_EQ(visit, taskTotals.current_visit().value());
	EXPECT_EQ(2u, taskTotals.get_store().tasks.size());
	EXPECT_EQ(120, value(1, 116));

	ASSERT_TRUE(taskTotals.move_visit(visit, OfficeLink{ "0002_b", "T1", "Task T1", {} }));
	EXPECT_TRUE(record(1).periods.empty());
	EXPECT_EQ(120, value(2, 116));
	count_to(116, 650);
	EXPECT_EQ(150, value(2, 116));
}

TEST_F(OfficeTaskTest, ASetThatIsIgnoredWhileItCounts)
{
	reopen_at_500();
	implements[SPRAYER].ignoresSets = true;
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	run_until_sent(116, true);
	implements[SPRAYER].totals[116] += 7;
	run(3000);
	EXPECT_EQ(1007, value(1, 116));
	EXPECT_EQ(507, implements[SPRAYER].totals[116]);
	implements[SPRAYER].totals[116] += 3;
	run(POLL_MS);
	EXPECT_EQ(1010, value(1, 116));
	EXPECT_TRUE(taskTotals.take_refused_restores().empty());
}

TEST_F(OfficeTaskTest, AMissedAnswerToTheSetIsAskedForAgain)
{
	// The task's total, and whether the implement ignores the set
	const std::pair<std::int32_t, bool> rounds[] = { { 0, false }, { 0, true }, { 1000, false }, { 1000, true } };
	for (const auto &[total, ignores] : rounds)
	{
		const std::string field = std::to_string(total) + (ignores ? " ignored" : " taken");
		connect(SPRAYER, { { 116, true } });
		open_field(field);
		implements[SPRAYER].totals[116] = 500;
		close_field();
		open_field(field);
		run(2000);
		const std::size_t setsBefore = sets(116).size();
		implements[SPRAYER].ignoresSets = ignores;
		ASSERT_TRUE(pick(office_task(field, { office_total(116, total) }))) << field;
		miss_one_answer_and_work();
		EXPECT_EQ(total + 700, value(current_record(), 116)) << field;
		EXPECT_EQ(setsBefore + 1, sets(116).size()) << field;
	}
}

TEST_F(OfficeTaskTest, AMissedAnswerOnAResumeIsAskedForAgain)
{
	connect(SPRAYER, { { 116, true } });
	close_field_at(116, 500);
	implements[SPRAYER].ignoresSets = true;
	taskTotals.set_open_field("North");
	miss_one_answer_and_work();
	EXPECT_EQ(1200, value(0, 116));
	EXPECT_EQ(std::vector<std::int32_t>{ 500 }, sets(116));
}

TEST_F(OfficeTaskTest, UnpluggedBeforeItsAnswerToTheSet)
{
	// The task's total, and what the implement comes back with
	const std::pair<std::int32_t, std::int32_t> rounds[] = { { 1000, 1000 }, { 1000, 500 }, { 1000, 0 }, { 200, 500 }, { 200, 200 }, { 200, 0 } };
	for (const auto &[total, back] : rounds)
	{
		const std::string field = std::to_string(total) + " back with " + std::to_string(back);
		connect(SPRAYER, { { 116, true } });
		open_field(field);
		implements[SPRAYER].totals[116] = 500;
		close_field();
		open_field(field);
		run(2000);
		ASSERT_TRUE(pick(office_task(field, { office_total(116, total) }))) << field;
		run_until_sent(116, true);
		taskTotals.client_left(SPRAYER);
		connect(SPRAYER, { { 116, true } });
		implements[SPRAYER].totals[116] = back;
		run(5000);
		EXPECT_EQ(total, value(current_record(), 116)) << field;
		EXPECT_EQ(total, implements[SPRAYER].totals[116]) << field;
		close_field();
	}
}

TEST_F(OfficeTaskTest, CountsBetweenOurReadingAndTheSet)
{
	reopen_at_500();
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	run_until_sent(116, false);
	implements[SPRAYER].totals[116] += 7;
	run(3000);
	EXPECT_EQ(1007, value(1, 116));
	EXPECT_EQ(1000, implements[SPRAYER].totals[116]);
	implements[SPRAYER].totals[116] = 1003;
	run(POLL_MS);
	EXPECT_EQ(1010, value(1, 116));
}

TEST_F(OfficeTaskTest, ASecondTotalThatCountsStopsTheSets)
{
	connect(SPRAYER, { { 116, true }, { 117, true } });
	open_field("North");
	implements[SPRAYER].totals = { { 116, 500 }, { 117, 50 } };
	close_field();
	open_field("North");
	run(2000);
	const std::size_t setsBefore = sets(116).size() + sets(117).size();
	implements[SPRAYER].totals[117] = 57;
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000), office_total(117, 2000) })));
	run(5000);
	EXPECT_EQ(setsBefore, sets(116).size() + sets(117).size());
	EXPECT_EQ(1000, value(1, 116));
	EXPECT_EQ(2007, value(1, 117));
}

TEST_F(OfficeTaskTest, ASecondTotalThatDoesntAnswerStopsTheSets)
{
	connect(SPRAYER, { { 116, true }, { 117, true } });
	open_field("North");
	implements[SPRAYER].totals = { { 116, 500 }, { 117, 50 } };
	close_field();
	open_field("North");
	run(2000);
	const std::size_t setsBefore = sets(116).size() + sets(117).size();
	implements[SPRAYER].totals[117] = 57;
	implements[SPRAYER].unsupported = { 117 };
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000), office_total(117, 2000) })));
	run(5000);
	EXPECT_EQ(setsBefore, sets(116).size() + sets(117).size());
	implements[SPRAYER].unsupported.clear();
	run(POLL_MS);
	EXPECT_EQ(1000, value(1, 116));
	EXPECT_EQ(2007, value(1, 117));

	close_field();
	open_field("North");
	run(2000);
	EXPECT_EQ(1000, implements[SPRAYER].totals[116]);
	EXPECT_EQ(2007, implements[SPRAYER].totals[117]);
}

TEST_F(OfficeTaskTest, PickedAgainBeforeTheSetIsConfirmed)
{
	reopen_at_500();
	ASSERT_TRUE(pick(office_task("A", { office_total(116, 1000) })));
	run_until_sent(116, true);
	ASSERT_TRUE(pick(office_task("B", { office_total(116, 2000) })));
	run(5000);
	EXPECT_EQ(2000, implements[SPRAYER].totals[116]);
	EXPECT_EQ(2000, value(2, 116));
	EXPECT_TRUE(record(1).periods.empty());
	implements[SPRAYER].totals[116] += 7;
	run(POLL_MS);
	EXPECT_EQ(2007, value(2, 116));
}

TEST_F(OfficeTaskTest, PickedTwiceInOneStep)
{
	reopen_at_500();
	ASSERT_TRUE(pick(office_task("A", { office_total(116, 1000) })));
	ASSERT_TRUE(pick(office_task("B", { office_total(116, 2000) })));
	run(5000);
	EXPECT_EQ(2000, implements[SPRAYER].totals[116]);
	EXPECT_EQ(2000, value(2, 116));
	EXPECT_TRUE(record(1).periods.empty());
	implements[SPRAYER].totals[116] += 7;
	run(POLL_MS);
	EXPECT_EQ(2007, value(2, 116));
}

TEST_F(OfficeTaskTest, APickBeforeTheWorkSetsTheImplement)
{
	const std::vector<OfficeTotal> totals = { office_total(116, 1000), office_total(262, 99) };
	connect(SPRAYER, { { 116, true }, { 262, true } });
	open_field("North");
	implements[SPRAYER].totals = { { 116, 500 }, { 262, 150 } };
	close_field();
	open_field("North");
	run(2000);
	const std::size_t edgesBefore = edges.size();
	ASSERT_TRUE(pick(office_task("T1", totals)));
	run(5000);
	EXPECT_EQ(1000, implements[SPRAYER].totals[116]);
	EXPECT_EQ(99, implements[SPRAYER].totals[262]);
	EXPECT_EQ(1000, value(1, 116));
	EXPECT_EQ(99, value(1, 262));
	EXPECT_EQ(edgesBefore, edges.size());
	EXPECT_TRUE(taskTotals.is_active());

	ASSERT_TRUE(pick(office_task("T2")));
	run(5000);
	EXPECT_EQ(0, implements[SPRAYER].totals[116]);
	EXPECT_EQ(0, implements[SPRAYER].totals[262]);
	count_to(116, 30);
	EXPECT_EQ(30, value(2, 116));
	EXPECT_EQ(500, value(0, 116));

	const std::size_t setsBefore = sets(116).size() + sets(262).size();
	ASSERT_TRUE(pick(office_task("T1", totals)));
	run(5000);
	EXPECT_EQ(setsBefore, sets(116).size() + sets(262).size());
	EXPECT_EQ(1030, value(1, 116));
}

TEST_F(OfficeTaskTest, ASilentImplementIsNotSetByAPick)
{
	reopen_at_500();
	implements[SPRAYER].silent = true;
	const std::size_t setsBefore = sets(116).size();
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	run(5000);
	EXPECT_EQ(setsBefore, sets(116).size());
	EXPECT_EQ(1000, value(1, 116));
	implements[SPRAYER].silent = false;
	count_to(116, 520);
	EXPECT_EQ(1020, value(1, 116));
}

TEST_F(OfficeTaskTest, TheFieldClosesBeforeTheAnswerToTheSet)
{
	for (const bool ignored : { false, true })
	{
		const std::string field = ignored ? "Ignored" : "Taken";
		connect(SPRAYER, { { 116, true } });
		open_field(field);
		implements[SPRAYER].totals[116] = 500;
		close_field();
		open_field(field);
		run(2000);
		implements[SPRAYER].ignoresSets = ignored;
		ASSERT_TRUE(pick(office_task(field, { office_total(116, 1000) }))) << field;
		run_until_sent(116, true);
		close_field();
		EXPECT_EQ(1000, value(current_record(), 116)) << field;
	}
}

TEST_F(OfficeTaskTest, OnlyTheImplementThatCountedNothingIsSet)
{
	connect(SPRAYER, { { 116, true } });
	connect(SPREADER, { { 116, true } });
	open_field("North");
	implements[SPRAYER].totals[116] = 500;
	implements[SPREADER].totals[116] = 80;
	close_field();
	open_field("North");
	count_to(116, 620);
	const std::size_t setsBefore = sets(116).size();
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000), office_total(116, 70, SPREADER) })));
	run(5000);
	ASSERT_EQ(setsBefore + 1, sets(116).size());
	EXPECT_EQ(70, sets(116).back());
	EXPECT_EQ(620, implements[SPRAYER].totals[116]);
	EXPECT_EQ(70, implements[SPREADER].totals[116]);
	EXPECT_EQ(1120, value(1, 116));
	EXPECT_EQ(70, value(1, 116, SPREADER));
}

TEST_F(OfficeTaskTest, AnAverageIsNotSetWhenTheSumMoved)
{
	connect(SPRAYER, { { 116, true }, { 262, true } });
	open_field("North");
	implements[SPRAYER].totals = { { 116, 500 }, { 262, 150 } };
	close_field();
	open_field("North");
	run(2000);
	const std::size_t setsBefore = sets(116).size() + sets(262).size();
	implements[SPRAYER].totals[116] = 540;
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000), office_total(262, 99) })));
	run(5000);
	EXPECT_EQ(setsBefore, sets(116).size() + sets(262).size());
	EXPECT_EQ(1040, value(1, 116));
	run(POLL_MS);
	EXPECT_EQ(150, value(1, 262));
}

TEST_F(OfficeTaskTest, RestartedRightAfterThePick)
{
	reopen_at_500();
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	run_until_sent(116, true);

	taskTotals = TaskTotals{ [this] { return next_time(); } };
	taskTotals.load(directory);
	taskTotals.set_office_folder(OFFICE_FOLDER);
	connect(SPRAYER, { { 116, true } });
	sent.clear();
	open_field("North");
	run(2000);
	EXPECT_EQ(std::vector<std::int32_t>{ 1000 }, sets(116));
	EXPECT_EQ(1000, implements[SPRAYER].totals[116]);
}

TEST_F(OfficeTaskTest, ALifetimeTotalFromAnotherFieldIsNoWork)
{
	connect(SPRAYER, { { 116, true }, { 271, false } });
	open_field("North");
	implements[SPRAYER].totals = { { 116, 500 }, { 271, 7000 } };
	close_field();
	implements[SPRAYER].totals[271] = 8000;
	open_field("North");
	run(2000);
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000) })));
	run(5000);
	EXPECT_EQ(1000, implements[SPRAYER].totals[116]);
	EXPECT_EQ(1000, value(1, 116));
	EXPECT_EQ(8000, value(1, 271));
}

TEST_F(OfficeTaskTest, AnAverageStaysWithTheTaskItWasMeasuredIn)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);
	implements[SPRAYER].silent = true;
	open_field("North");
	ASSERT_TRUE(pick(office_task("B")));
	EXPECT_FALSE(value(1, 262).has_value()) << "from the plain record";
	ASSERT_TRUE(pick(office_task("A", { office_total(262, 99) })));
	ASSERT_TRUE(pick(office_task("B")));
	EXPECT_FALSE(value(1, 262).has_value()) << "from a task with its own";
	ASSERT_TRUE(pick(std::nullopt));
	EXPECT_EQ(150, value(0, 262));
}

TEST_F(OfficeTaskTest, AnAverageTheImplementDoesntTakeStaysInTheRecord)
{
	connect(SPRAYER, { { 262, true } });
	close_field_at(262, 150);
	open_field("North");
	run(2000);
	implements[SPRAYER].ignoresSets = true;
	ASSERT_TRUE(pick(office_task("A", { office_total(262, 99) })));
	run(3000);
	EXPECT_EQ(99, value(1, 262));
	run(POLL_MS);
	EXPECT_EQ(99, value(1, 262));
}

TEST_F(OfficeTaskTest, AnAverageStaysOutAfterAReconnect)
{
	connect(SPRAYER, { { 116, true }, { 262, true } });
	open_field("North");
	implements[SPRAYER].totals = { { 116, 500 }, { 262, 150 } };
	close_field();
	open_field("North");
	run(2000);
	ASSERT_TRUE(pick(office_task("T1", { office_total(116, 1000), office_total(262, 99) })));
	taskTotals.client_left(SPRAYER);
	connect(SPRAYER, { { 116, true }, { 262, true } });
	run(5000);
	run(POLL_MS);
	EXPECT_EQ(1000, value(1, 116));
	EXPECT_EQ(99, value(1, 262));
	EXPECT_EQ(1000, implements[SPRAYER].totals[116]);
	EXPECT_EQ(99, implements[SPRAYER].totals[262]);
}

TEST_F(OfficeTaskTest, TheLastVisitGoesOnWhenTheClockGoesBack)
{
	clockCalls = 1000;
	open_field("North");
	ASSERT_TRUE(pick(office_task("A")));
	close_field();
	clockCalls = 0;
	open_field("North");
	ASSERT_TRUE(pick(office_task("B")));
	close_field();

	TaskTotals later{ [this] { return next_time(); } };
	later.load(directory);
	later.set_office_folder(OFFICE_FOLDER);
	ASSERT_TRUE(later.current_visit().has_value());
	EXPECT_EQ(2u, later.current_visit()->task) << "after a restart, before a field opens";
	later.set_open_field("North");
	later.update(0);
	later.update(TaskTotals::STATUS_SENT_MS);
	EXPECT_EQ(2u, later.current_visit()->task) << "after a restart";

	open_field("North");
	EXPECT_EQ(2u, current_record()) << "B";
}
