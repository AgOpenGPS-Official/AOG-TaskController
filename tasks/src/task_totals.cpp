/**
 * @file task_totals.cpp
 * @brief Collects the totals of the connected implements per AgOpenGPS field and keeps them in a TaskStore.
 */

#include "task_totals.hpp"

#include "config_file.hpp"
#include "isobus/isobus/isobus_data_dictionary.hpp"
#include "isobus/isobus/isobus_standard_data_description_indices.hpp"
#include "isoxml_export.hpp"
#include "logging_utils.hpp"

#include <algorithm>
#include <array>
#include <ctime>
#include <iterator>
#include <limits>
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

	bool is_additive(std::uint16_t ddi)
	{
		const std::string &name = isobus::DataDictionary::get_entry(ddi).name;
		return name.find("Average") == std::string::npos && name.find("Maximum") == std::string::npos && name.find("Minimum") == std::string::npos;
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
	if (is_period_running() && name != store.tasks[task].field)
	{
		// Ended and saved at once: when AgOpenGPS exits, AgIO stops the TC a few seconds later, maybe before the final totals are in
		store.tasks[task].periods.back().close(localTime());
		save();
	}
}

void TaskTotals::client_connected(std::uint64_t name, isobus::DeviceDescriptorObjectPool &pool)
{
	client_left(name);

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
			// Above 0xDFFF are the manufacturers' own DDIs. 0xDFFF itself is declared with trigger 0x1F, so it has the Total bit, but a request for it asks for the whole default data set
			if (!data || !data->has_trigger_method(DeviceProcessDataObject::AvailableTriggerMethods::Total) || data->get_ddi() >= static_cast<std::uint16_t>(isobus::DataDescriptionIndex::RequestDefaultProcessData))
			{
				continue;
			}
			const Total total{ element->get_element_number(), data->get_ddi(), data->has_property(DeviceProcessDataObject::PropertiesBit::Settable), is_additive(data->get_ddi()) };
			if (std::find(client.totals.begin(), client.totals.end(), total) == client.totals.end())
			{
				client.totals.push_back(total);
			}
		}
	}

	const std::string label = isoxml::structure_label_hex(pool);
	if (label.empty())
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
	if (is_period_running())
	{
		store.tasks[task].periods.back().allocations.push_back({ added.device, localTime(), {} });
	}
	if ((phase == Phase::Running || phase == Phase::Pausing) && took_part(added))
	{
		queue_restores(added);
		const auto before = leftClients.find(name);
		if (before != leftClients.end() && before->second.device == added.device)
		{
			ask_first(added, before->second);
		}
	}
	if (phase == Phase::Pausing && pauseQueued)
	{
		queue_totals(added);
	}
}

void TaskTotals::client_left(std::uint64_t name)
{
	auto left = clients.extract(name);
	if (left && is_period_running())
	{
		for (DeviceAllocation &allocation : store.tasks[task].periods.back().allocations)
		{
			if (allocation.device == left.mapped().device && allocation.stop.empty())
			{
				allocation.stop = localTime();
			}
		}
	}
	if (left && (phase == Phase::Running || phase == Phase::Pausing))
	{
		leftClients.insert_or_assign(name, std::move(left.mapped()));
	}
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
	const auto index = static_cast<std::size_t>(listed - client.totals.begin());
	const bool answer = client.open == index;
	if (answer)
	{
		client.open.reset();
		listed->ask = false;
	}
	if (answer || listed->missed != 0) // A late answer also shows that the implement is there
	{
		client.unansweredInARow = 0;
	}
	listed->missed = 0;
	if ((phase != Phase::Running && phase != Phase::Pausing) || !took_part(client) || (listed->restore && !answer))
	{
		return;
	}

	const bool low = listed->restore && (listed->additive ? std::int64_t{ value } + listed->offset < *listed->restore : value == 0);
	if (low)
	{
		if (may_set(*listed))
		{
			if (listed->sent)
			{
				listed->tries++;
				listed->ask = true;
			}
			client.queue.push_front(index);
			return;
		}
		if (listed->additive)
		{
			listed->offset = *listed->restore;
			log("Tasks") << "Implement " << std::hex << name << std::dec << " didn't take the stored value " << *listed->restore << " of DDI " << ddi << " on element " << element << std::endl;
			if (phase == Phase::Running && !client.refusedListed)
			{
				client.refusedListed = true;
				refusedRestores.push_back(name);
			}
		}
		else if (listed->notSent >= RESTORE_TRIES)
		{
			return; // The implement never got the stored average: keep it for the next time the field opens
		}
	}
	listed->restore.reset();

	const std::int64_t counted = std::int64_t{ value } + listed->offset;
	const auto total = static_cast<std::int32_t>(std::clamp<std::int64_t>(counted, std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max()));
	if (TotalValue *stored = find_stored(client, *listed))
	{
		stored->value = total;
		stored->settable = listed->settable;
	}
	else
	{
		store.tasks[task].periods.back().values.push_back({ client.device, element, ddi, total, listed->settable });
	}
	client.lastRead = localTime();
}

std::vector<TaskTotals::Message> TaskTotals::update(std::uint32_t nowMs)
{
	std::vector<Message> messages;
	while (step(nowMs, messages))
	{
	}
	return messages;
}

void TaskTotals::set_not_sent(std::uint64_t name, std::uint16_t element, std::uint16_t ddi)
{
	const auto found = clients.find(name);
	if (found == clients.end())
	{
		return;
	}
	const auto listed = std::find(found->second.totals.begin(), found->second.totals.end(), Total{ element, ddi });
	if (listed == found->second.totals.end() || listed->tries == 0)
	{
		return;
	}
	listed->tries--;
	listed->ask = false;
	listed->sent = listed->tries != 0;
	if (++listed->notSent >= RESTORE_TRIES)
	{
		listed->tries = RESTORE_TRIES;
	}
}

std::vector<std::uint64_t> TaskTotals::take_refused_restores()
{
	return std::exchange(refusedRestores, {});
}

void TaskTotals::set_active_without_task(bool on)
{
	activeWithoutTask = on;
}

bool TaskTotals::is_active() const
{
	return active;
}

std::optional<ShownTask> TaskTotals::shown_task() const
{
	if (phase == Phase::Starting || phase == Phase::Running || phase == Phase::Pausing)
	{
		return ShownTask{ task, true };
	}
	std::optional<ShownTask> last;
	const std::string *lastStop = nullptr;
	for (std::size_t i = 0; i < store.tasks.size(); ++i)
	{
		const auto &periods = store.tasks[i].periods;
		if (!periods.empty() && (lastStop == nullptr || periods.back().stop >= *lastStop))
		{
			lastStop = &periods.back().stop;
			last = ShownTask{ i, false };
		}
	}
	return last;
}

std::optional<std::string> TaskTotals::interrupted_field() const
{
	if (!wanted || !wanted->empty() || !store.interrupted || store.tasks[*store.interrupted].finished)
	{
		return std::nullopt;
	}
	return store.tasks[*store.interrupted].field;
}

bool TaskTotals::set_task_finished(std::size_t index, bool finished)
{
	if (index >= store.tasks.size())
	{
		return false;
	}
	store.tasks[index].finished = finished;
	save();
	return true;
}

std::map<std::size_t, std::string> TaskTotals::read_times() const
{
	std::map<std::size_t, std::string> times;
	for (const auto &[name, client] : clients)
	{
		times[client.device] = client.lastRead;
	}
	return times;
}

bool TaskTotals::allow_request_elsewhere(std::uint64_t name, std::uint16_t element, std::uint16_t ddi, std::uint32_t nowMs)
{
	const auto found = clients.find(name);
	if (found == clients.end())
	{
		return true;
	}
	Client &client = found->second;
	const auto listed = std::find(client.totals.begin(), client.totals.end(), Total{ element, ddi });
	if (listed == client.totals.end())
	{
		return true;
	}
	const auto index = static_cast<std::size_t>(listed - client.totals.begin());
	const bool restoring = phase == Phase::Running && listed->restore && (client.open == index || std::find(client.queue.begin(), client.queue.end(), index) != client.queue.end());
	if (phase == Phase::Clearing || phase == Phase::Starting || phase == Phase::Pausing || restoring)
	{
		return false;
	}
	listed->requestedElsewhereMs = nowMs;
	lastRequestOrTimeoutMs = nowMs;
	return true;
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
			if (!wanted || (wanted->empty() && active == activeWithoutTask))
			{
				return false;
			}
			if (active)
			{
				active = false;
				phase = Phase::Clearing;
				phaseSinceMs = nowMs;
			}
			else if (wanted->empty())
			{
				active = true;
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
			if (!waited || (lastRequestOrTimeoutMs && (nowMs - *lastRequestOrTimeoutMs) < RESPONSE_TIMEOUT_MS))
			{
				return false;
			}
			phase = Phase::Running;
			pollDue = true;
			for (auto &[name, client] : clients)
			{
				queue_restores(client);
			}
			return true;

		case Phase::Running:
			if (!is_period_running())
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
	leftClients.clear();
	store.interrupted.reset();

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
	TaskPeriod &period = store.tasks[task].periods.emplace_back(TaskPeriod{ localTime(), {}, std::move(lastValues), {} });
	for (const auto &[name, client] : clients)
	{
		period.allocations.push_back({ client.device, period.start, {} });
	}
	log("Tasks") << (resumed ? "Resumed" : "Started") << " task \"" << field << "\" with " << total_count() << " totals" << std::endl;
	// A power cut before the first totals are in must also leave a task to report
	save();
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
	polling = true;
}

void TaskTotals::finish_pause()
{
	save();
	log("Tasks") << (store.tasks[task].finished ? "Finished" : "Paused") << " task \"" << store.tasks[task].field << "\" with " << total_count() << " totals" << std::endl;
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
	if (!took_part(client))
	{
		return;
	}
	client.unansweredInARow = 0;
	client.queue.resize(client.totals.size());
	std::iota(client.queue.begin(), client.queue.end(), std::size_t{ 0 });
	const auto order = [this, &totals = client.totals](std::size_t i) { return std::make_pair(!may_set(totals[i]), totals[i].missed); };
	std::stable_sort(client.queue.begin(), client.queue.end(), [&order](std::size_t a, std::size_t b) { return order(a) < order(b); });
}

void TaskTotals::queue_all()
{
	for (auto &[name, client] : clients)
	{
		queue_totals(client);
	}
}

void TaskTotals::queue_restores(Client &client)
{
	client.refusedListed = false;
	for (std::size_t i = 0; i < client.totals.size(); i++)
	{
		Total &total = client.totals[i];
		total.restore.reset();
		total.ask = false;
		total.sent = false;
		total.tries = 0;
		total.notSent = 0;
		total.offset = 0;
		const TotalValue *stored = find_stored(client, total);
		if (total.settable && stored != nullptr && stored->value != 0)
		{
			total.restore = stored->value;
			client.queue.push_back(i);
		}
	}
}

void TaskTotals::ask_first(Client &client, const Client &before)
{
	for (Total &total : client.totals)
	{
		const auto old = std::find(before.totals.begin(), before.totals.end(), total);
		if (old == before.totals.end())
		{
			continue;
		}
		total.requestedElsewhereMs = old->requestedElsewhereMs;
		if (!old->restore || old->ask)
		{
			total.ask = true;
			total.offset = old->offset;
		}
	}
}

void TaskTotals::send_requests(std::uint32_t nowMs, std::vector<Message> &messages)
{
	for (auto &[name, client] : clients)
	{
		if (client.open && (nowMs - client.openSinceMs) >= RESPONSE_TIMEOUT_MS)
		{
			Total &unanswered = client.totals[*client.open];
			unanswered.missed = ++client.lastMissed;
			lastRequestOrTimeoutMs = nowMs;
			if (may_set(unanswered) && (!unanswered.sent || ++unanswered.tries < RESTORE_TRIES))
			{
				client.queue.push_front(*client.open);
			}
			client.open.reset();
			if (++client.unansweredInARow >= MAX_UNANSWERED)
			{
				client.queue.clear();
			}
		}
		if (client.open || client.queue.empty() || (client.setSentMs && (nowMs - *client.setSentMs) < SET_APPLIED_MS))
		{
			continue;
		}
		client.setSentMs.reset();

		const std::size_t index = client.queue.front();
		const Total &next = client.totals[index];
		if (may_set(next) && !next.ask)
		{
			// All at once: whatever the implement counts on a total before its set arrives is lost
			for (const std::size_t queued : client.queue)
			{
				Total &total = client.totals[queued];
				if (may_set(total) && !total.ask)
				{
					total.tries++;
					total.ask = true;
					total.sent = true;
					total.offset = 0;
					messages.push_back({ name, total.element, total.ddi, total.restore });
				}
			}
			client.setSentMs = nowMs;
			continue;
		}
		if (next.restore && next.requestedElsewhereMs && (nowMs - *next.requestedElsewhereMs) < RESPONSE_TIMEOUT_MS)
		{
			continue;
		}
		client.queue.pop_front();
		client.open = index;
		client.openSinceMs = nowMs;
		lastRequestOrTimeoutMs = nowMs;
		messages.push_back({ name, next.element, next.ddi, std::nullopt });
	}
}

bool TaskTotals::is_period_running() const
{
	return (phase == Phase::Starting || phase == Phase::Running) && store.tasks[task].periods.back().stop.empty();
}

bool TaskTotals::may_set(const Total &total) const
{
	return phase == Phase::Running && total.restore && total.tries < RESTORE_TRIES;
}

TotalValue *TaskTotals::find_stored(const Client &client, const Total &total)
{
	std::vector<TotalValue> &values = store.tasks[task].periods.back().values;
	const auto stored = std::find_if(values.begin(), values.end(), [&](const TotalValue &v) { return v.device == client.device && v.element == total.element && v.ddi == total.ddi; });
	return stored != values.end() ? &*stored : nullptr;
}

bool TaskTotals::took_part(const Client &client) const
{
	const auto &allocations = store.tasks[task].periods.back().allocations;
	return std::any_of(allocations.begin(), allocations.end(), [&client](const DeviceAllocation &a) { return a.device == client.device; });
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
