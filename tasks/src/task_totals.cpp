/**
 * @file task_totals.cpp
 * @brief Collects the totals of the connected implements per AgOpenGPS field and keeps them in a TaskStore.
 */

#include "task_totals.hpp"

#include "config_file.hpp"
#include "isoxml_export.hpp"
#include "logging_utils.hpp"

#include <algorithm>
#include <array>
#include <ctime>
#include <iterator>
#include <memory>
#include <numeric>
#include <utility>

namespace
{
	using namespace isobus::task_controller_object;

	constexpr const char *TASKS_FILE = "tasks.json";
	constexpr const char *TASKDATA_DIRECTORY = "TASKDATA";
	constexpr const char *TASKDATA_FILE = "TASKDATA.XML";

	std::string system_local_time()
	{
		const std::time_t now = std::time(nullptr);
		std::tm local{};
#if defined(_WIN32)
		localtime_s(&local, &now);
#else
		localtime_r(&now, &local);
#endif
		std::array<char, 32> text{};
		std::strftime(text.data(), text.size(), "%Y-%m-%dT%H:%M:%S", &local);
		return text.data();
	}
}

TaskTotals::TaskTotals(std::function<std::string()> localTime) :
  localTime(localTime ? std::move(localTime) : system_local_time)
{
}

void TaskTotals::load(const std::filesystem::path &directory)
{
	this->directory = directory;
	canSave = store.load(directory / TASKS_FILE);
	if (!canSave)
	{
		log("Tasks") << "Not saving the tasks in " << directory.string() << std::endl;
	}
}

void TaskTotals::set_open_field(const std::string &name)
{
	wanted = name;
}

void TaskTotals::client_connected(std::uint64_t name, isobus::DeviceDescriptorObjectPool &pool)
{
	clients.erase(name);

	Client client{};
	for (std::uint16_t i = 0; i < pool.size(); i++)
	{
		const auto element = std::dynamic_pointer_cast<DeviceElementObject>(pool.get_object_by_index(i));
		if (!element)
		{
			continue;
		}
		for (const std::uint16_t childId : element->get_child_object_ids())
		{
			const auto data = std::dynamic_pointer_cast<DeviceProcessDataObject>(pool.get_object_by_id(childId));
			if (!data || !data->has_trigger_method(DeviceProcessDataObject::AvailableTriggerMethods::Total))
			{
				continue;
			}
			const Total total{ element->get_element_number(), data->get_ddi() };
			if (std::find(client.totals.begin(), client.totals.end(), total) == client.totals.end())
			{
				client.totals.push_back(total);
			}
		}
	}

	const std::string label = isoxml::structure_label_hex(pool);
	if (client.totals.empty() || label.empty())
	{
		return;
	}

	auto device = std::find_if(store.devices.begin(), store.devices.end(), [&](const TaskDevice &d) { return d.name == name && d.structureLabel == label; });
	client.device = static_cast<std::size_t>(device - store.devices.begin());
	std::string xml;
	// The file can't hold totals of a device it has no valid DVC for, like a pool that uses an element number twice
	if (!pool.generate_device_iso_xml(xml, static_cast<std::uint16_t>(client.device + 1)))
	{
		return;
	}
	if (device == store.devices.end())
	{
		store.devices.push_back({ name, label, {} });
		device = std::prev(store.devices.end());
	}
	device->xml = std::move(xml);
	Client &added = clients[name] = std::move(client);
	if (phase == Phase::Pausing && pauseQueued)
	{
		queue_totals(added);
	}
}

void TaskTotals::client_left(std::uint64_t name)
{
	clients.erase(name);
}

void TaskTotals::on_value(std::uint64_t name, std::uint16_t element, std::uint16_t ddi, std::int32_t value)
{
	const auto found = clients.find(name);
	if (found == clients.end())
	{
		return;
	}
	Client &client = found->second;
	const auto listed = std::find(client.totals.begin(), client.totals.end(), Total{ element, ddi });
	if (listed == client.totals.end())
	{
		return;
	}
	const bool answer = client.open == static_cast<std::size_t>(listed - client.totals.begin());
	if (answer)
	{
		client.open.reset();
	}
	if (answer || listed->missed != 0) // A late answer also shows that the implement is there
	{
		client.unansweredInARow = 0;
	}
	listed->missed = 0;
	if (phase != Phase::Running && phase != Phase::Pausing)
	{
		return;
	}
	std::vector<TotalValue> &values = store.tasks[task].periods.back().values;
	const auto stored = std::find_if(values.begin(), values.end(), [&](const TotalValue &v) { return v.device == client.device && v.element == element && v.ddi == ddi; });
	if (stored != values.end())
	{
		stored->value = value;
	}
	else
	{
		values.push_back({ client.device, element, ddi, value });
	}
}

std::vector<TaskTotals::Message> TaskTotals::update(std::uint32_t nowMs)
{
	std::vector<Message> messages;
	while (step(nowMs, messages))
	{
	}
	return messages;
}

bool TaskTotals::is_active() const
{
	return active;
}

const TaskStore &TaskTotals::get_store() const
{
	return store;
}

bool TaskTotals::step(std::uint32_t nowMs, std::vector<Message> &messages)
{
	const bool waited = (nowMs - phaseSinceMs) >= STATUS_SENT_MS;
	switch (phase)
	{
		case Phase::Idle:
			if (!wanted || (wanted->empty() && !active))
			{
				return false;
			}
			if (active)
			{
				active = false;
				phase = Phase::Clearing;
				phaseSinceMs = nowMs;
			}
			else
			{
				begin(nowMs);
			}
			return true;

		case Phase::Clearing:
			if (!waited)
			{
				return false;
			}
			if (wanted->empty())
			{
				phase = Phase::Idle;
			}
			else
			{
				begin(nowMs);
			}
			return true;

		case Phase::Starting:
			if (!waited)
			{
				return false;
			}
			phase = Phase::Running;
			pollDue = true;
			return true;

		case Phase::Running:
			if (*wanted != store.tasks[task].field)
			{
				active = false;
				clear_requests();
				polling = false;
				pauseQueued = false;
				phase = Phase::Pausing;
				phaseSinceMs = nowMs;
				return true;
			}
			poll(nowMs);
			send_requests(nowMs, messages);
			return false;

		case Phase::Pausing:
			if ((nowMs - phaseSinceMs) < RESPONSE_TIMEOUT_MS)
			{
				return false;
			}
			if (!pauseQueued)
			{
				queue_all();
				pauseQueued = true;
			}
			if ((nowMs - phaseSinceMs) >= CLOSING_LIMIT_MS - RESPONSE_TIMEOUT_MS)
			{
				for (auto &[name, client] : clients)
				{
					client.queue.clear();
				}
			}
			send_requests(nowMs, messages);
			if (!all_idle())
			{
				return false;
			}
			finish_pause();
			return true;
	}
	return false;
}

void TaskTotals::begin(std::uint32_t nowMs)
{
	const std::string &field = *wanted;
	active = true;
	phase = Phase::Starting;
	phaseSinceMs = nowMs;

	task = store.tasks.size();
	for (std::size_t i = store.tasks.size(); i-- > 0;)
	{
		if (store.tasks[i].field == field)
		{
			task = i;
			break;
		}
	}
	const bool resumed = task < store.tasks.size() && !store.tasks[task].finished;
	if (!resumed)
	{
		store.tasks.push_back({ field, false, {} });
		task = store.tasks.size() - 1;
	}

	std::vector<TotalValue> lastValues;
	if (!store.tasks[task].periods.empty())
	{
		lastValues = store.tasks[task].periods.back().values;
	}
	store.tasks[task].periods.push_back({ localTime(), {}, std::move(lastValues) });
	log("Tasks") << (resumed ? "Resumed" : "Started") << " task \"" << field << "\" with " << total_count() << " totals" << std::endl;
}

void TaskTotals::poll(std::uint32_t nowMs)
{
	if (polling && all_idle())
	{
		save();
		polling = false;
	}
	if (polling || (!pollDue && (nowMs - pollSinceMs) < POLL_INTERVAL_MS))
	{
		return;
	}
	pollDue = false;
	pollSinceMs = nowMs;
	queue_all();
	polling = !all_idle();
}

void TaskTotals::finish_pause()
{
	store.tasks[task].periods.back().stop = localTime();
	save();
	log("Tasks") << "Paused task \"" << store.tasks[task].field << "\" with " << total_count() << " totals" << std::endl;
	phase = Phase::Idle;
}

void TaskTotals::clear_requests()
{
	for (auto &[name, client] : clients)
	{
		client.queue.clear();
		client.open.reset();
	}
}

void TaskTotals::queue_totals(Client &client)
{
	client.unansweredInARow = 0;
	client.queue.resize(client.totals.size());
	std::iota(client.queue.begin(), client.queue.end(), std::size_t{ 0 });
	std::stable_sort(client.queue.begin(), client.queue.end(), [&totals = client.totals](std::size_t a, std::size_t b) { return totals[a].missed < totals[b].missed; });
}

void TaskTotals::queue_all()
{
	for (auto &[name, client] : clients)
	{
		queue_totals(client);
	}
}

void TaskTotals::send_requests(std::uint32_t nowMs, std::vector<Message> &messages)
{
	for (auto &[name, client] : clients)
	{
		if (client.open && (nowMs - client.openSinceMs) >= RESPONSE_TIMEOUT_MS)
		{
			client.totals[*client.open].missed = ++client.lastMissed;
			client.open.reset();
			if (++client.unansweredInARow >= MAX_UNANSWERED)
			{
				client.queue.clear();
			}
		}
		if (client.open || client.queue.empty())
		{
			continue;
		}
		const std::size_t index = client.queue.front();
		client.queue.pop_front();
		client.open = index;
		client.openSinceMs = nowMs;
		messages.push_back({ name, client.totals[index].element, client.totals[index].ddi, std::nullopt });
	}
}

bool TaskTotals::all_idle() const
{
	return std::all_of(clients.begin(), clients.end(), [](const auto &entry) { return entry.second.queue.empty() && !entry.second.open; });
}

std::size_t TaskTotals::total_count() const
{
	std::size_t count = 0;
	for (const auto &[name, client] : clients)
	{
		count += client.totals.size();
	}
	return count;
}

void TaskTotals::save()
{
	if (!canSave)
	{
		return;
	}
	std::error_code error;
	std::filesystem::create_directories(directory / TASKDATA_DIRECTORY, error);
	const bool saved = store.save(directory / TASKS_FILE, localTime()) &&
	  config_file::write(directory / TASKDATA_DIRECTORY / TASKDATA_FILE, isoxml::task_data_xml(store));
	if (!saved)
	{
		log("Tasks") << "Can't save the tasks in " << directory.string() << std::endl;
	}
}
