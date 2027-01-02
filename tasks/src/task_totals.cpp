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
	constexpr std::size_t BASE_LABEL_DIGITS = 14; // The 7 bytes every structure label has; an extension stands before them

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

	std::int32_t clamped(std::int64_t value)
	{
		return static_cast<std::int32_t>(std::clamp<std::int64_t>(value, std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max()));
	}

	/// Only a sum can be split between two records. An average or a lifetime total stays as the implement reports it
	bool is_sum(const TotalValue &value)
	{
		return value.settable && is_additive(value.ddi);
	}

	/// @returns the same total in these values, or nullptr
	const TotalValue *find_same(const std::vector<TotalValue> &values, const TotalValue &total)
	{
		const auto found = std::find_if(values.begin(), values.end(), [&](const TotalValue &v) { return v.device == total.device && v.element == total.element && v.ddi == total.ddi; });
		return found != values.end() ? &*found : nullptr;
	}

	std::int64_t amount(const std::vector<TotalValue> &values, const TotalValue &total)
	{
		const TotalValue *found = find_same(values, total);
		return found != nullptr ? found->value : 0;
	}

	bool has_allocation(const TaskPeriod &period, std::size_t device)
	{
		return std::any_of(period.allocations.begin(), period.allocations.end(), [device](const DeviceAllocation &a) { return a.device == device; });
	}

	/// @returns whether a value of this device differs from what the visit started with. A lifetime total is left out: it also grows in other fields
	bool has_counted(const std::vector<TotalValue> &before, const std::vector<TotalValue> &values, std::size_t device)
	{
		return std::any_of(values.begin(), values.end(), [&](const TotalValue &v) { return v.device == device && v.settable && v.value != amount(before, v); });
	}

	bool is_later_or_same(const TaskPeriod &period, const TaskPeriod &other)
	{
		return std::tie(period.number, period.stop) >= std::tie(other.number, other.stop);
	}

	/// @returns the position of the field's last record without an office task
	std::optional<std::size_t> last_plain(const std::vector<Task> &tasks, const std::string &field)
	{
		for (std::size_t i = tasks.size(); i-- > 0;)
		{
			if (tasks[i].field == field && !tasks[i].office)
			{
				return i;
			}
		}
		return std::nullopt;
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
		TaskPeriod &period = store.tasks[task].periods.back();
		period.allocations.push_back({ added.device, localTime(), {} });
		add_office_totals(store.tasks[task], period.allocations, period.values);
	}
	if ((phase == Phase::Running || phase == Phase::Pausing) && took_part(added))
	{
		queue_restores(added);
		const auto before = leftClients.find(name);
		if (before != leftClients.end() && before->second.device == added.device)
		{
			ask_first(added, before->second);
			// The requests of a running check are gone with the old connection
			added.pick = before->second.pick == Pick::Checking ? Pick::Queued : before->second.pick;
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
	if ((phase != Phase::Running && phase != Phase::Pausing) || !took_part(client))
	{
		return;
	}
	TotalValue *stored = find_stored(client, *listed);
	const auto key = std::make_tuple(client.device, element, ddi);
	if (listed->additive && listed->has_held(value) && value != *listed->held)
	{
		// Counted before the set reached it: the set overwrites it on the implement, not in the record
		const std::int64_t counted = value - *listed->held;
		shifts[key] += counted;
		if (stored != nullptr)
		{
			stored->value += counted;
		}
		listed->held = value;
		client.pick = Pick::None;
	}
	if (listed->restore && !answer)
	{
		return;
	}

	const bool held = listed->has_held(value);
	const bool low = listed->restore && (held || (listed->additive ? std::int64_t{ value } + listed->offset < *listed->restore : value == 0 && *listed->restore != 0));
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
		if (held)
		{
			shifts[key] += *listed->restore - *listed->held;
		}
		else if (listed->additive)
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
	listed->held.reset();

	const bool isSum = listed->settable && listed->additive;
	const std::int64_t counted = std::int64_t{ value } + listed->offset + shift(client.device, element, ddi);
	if (client.pick != Pick::None && listed->settable)
	{
		if (counted != (stored != nullptr ? stored->value : 0))
		{
			client.pick = Pick::None;
		}
		else if (!isSum)
		{
			client.lastRead = localTime(); // Still the average of the record the visit left
			return;
		}
	}
	if (!isSum)
	{
		shifts.erase(key); // From here on the record has the implement's own number
	}
	const std::int64_t recorded = isSum ? counted : std::int64_t{ value } + listed->offset;
	if (stored != nullptr)
	{
		stored->value = recorded;
		stored->settable = listed->settable;
	}
	else
	{
		store.tasks[task].periods.back().values.push_back({ client.device, element, ddi, recorded, listed->settable });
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
	const TaskPeriod *lastVisit = nullptr;
	for (std::size_t i = 0; i < store.tasks.size(); ++i)
	{
		const auto &periods = store.tasks[i].periods;
		if (!periods.empty() && (lastVisit == nullptr || is_later_or_same(periods.back(), *lastVisit)))
		{
			lastVisit = &periods.back();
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

void TaskTotals::set_office_folder(const std::string &folder)
{
	officeFolder = folder;
}

std::optional<Visit> TaskTotals::current_visit() const
{
	const auto shown = shown_task();
	return shown ? std::optional(Visit{ shown->index, store.tasks[shown->index].periods.size() - 1 }) : std::nullopt;
}

bool TaskTotals::move_visit(const Visit &visit, const std::optional<OfficeLink> &to)
{
	if (current_visit() != visit)
	{
		return false;
	}
	const std::size_t from = visit.task;
	const std::string field = store.tasks[from].field;
	std::optional<std::size_t> target;
	if (to)
	{
		const auto record = std::find_if(store.tasks.begin(), store.tasks.end(), [&to](const Task &t) { return t.office && t.office->folder == to->folder && t.office->task == to->task; });
		if (record != store.tasks.end())
		{
			target = static_cast<std::size_t>(record - store.tasks.begin());
		}
	}
	else
	{
		target = store.tasks[from].office ? plain_record(field) : from;
	}
	if (target == from)
	{
		return true;
	}
	if (to && to->folder != officeFolder)
	{
		return false;
	}
	if (target && store.tasks[*target].finished)
	{
		return false;
	}
	if (!target)
	{
		target = store.tasks.size();
		store.tasks.push_back({ field, false, {}, to });
	}

	Task &left = store.tasks[from];
	Task &picked = store.tasks[*target];
	const std::vector<TotalValue> before = values_before(left, visit.period, left.periods.back().allocations);
	const std::vector<TotalValue> already = values_before(picked, picked.periods.size(), left.periods.back().allocations);
	TaskPeriod moved = std::move(left.periods.back());
	left.periods.pop_back();

	// What the others counted belongs to the record they were in
	std::erase_if(moved.values, [&moved](const TotalValue &v) { return !has_allocation(moved, v.device); });
	const std::vector<TotalValue> carried = moved.values;
	for (TotalValue &value : moved.values)
	{
		if (is_sum(value))
		{
			value.value += amount(already, value) - amount(before, value);
		}
		// Can't be split. An implement that counted nothing here leaves the task's own
		else if (const TotalValue *own = find_same(already, value); value.settable && own != nullptr && !has_counted(before, carried, value.device))
		{
			value.value = own->value;
		}
	}
	// What isn't a sum and wasn't counted here was measured in the record the visit left
	std::erase_if(moved.values, [&](const TotalValue &v) { return v.settable && !is_additive(v.ddi) && find_same(already, v) == nullptr && !has_counted(before, carried, v.device); });
	for (const TotalValue &value : already)
	{
		if (find_same(moved.values, value) == nullptr)
		{
			moved.values.push_back(value);
		}
	}

	if (phase == Phase::Starting || phase == Phase::Running || phase == Phase::Pausing)
	{
		for (const TotalValue &value : moved.values)
		{
			if (has_allocation(moved, value.device))
			{
				shifts[{ value.device, value.element, value.ddi }] += value.value - amount(carried, value);
			}
		}
		for (const TotalValue &value : carried)
		{
			if (find_same(moved.values, value) == nullptr)
			{
				shifts[{ value.device, value.element, value.ddi }] -= value.value;
			}
		}
	}
	task = *target;

	moved.field = field;
	picked.field = field;
	picked.finished = std::exchange(left.finished, false);
	if (left.office && !left.periods.empty() && !left.periods.back().field.empty())
	{
		left.field = left.periods.back().field;
	}
	if (store.interrupted == from)
	{
		store.interrupted = target;
	}
	picked.periods.push_back(std::move(moved));
	if (phase == Phase::Starting)
	{
		shifts.clear(); // Nothing was sent yet: the restores start from the picked record
	}
	else if (phase == Phase::Running || phase == Phase::Pausing)
	{
		mark_picked(before, carried);
	}
	save();
	log("Tasks") << "Moved the visit to \"" << field << "\" to " << (picked.office ? "office task \"" + picked.office->display_name() + "\"" : "no office task") << std::endl;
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

	const std::optional<std::size_t> resumed = record_to_resume(field);
	if (!resumed)
	{
		store.tasks.push_back({ field });
	}
	task = resumed.value_or(store.tasks.size() - 1);
	store.tasks[task].field = field;
	shifts.clear();

	const std::string start = localTime();
	std::vector<DeviceAllocation> allocations;
	for (const auto &[name, client] : clients)
	{
		allocations.push_back({ client.device, start, {} });
	}
	std::vector<TotalValue> values = values_before(store.tasks[task], store.tasks[task].periods.size(), allocations);
	std::uint32_t number = 0;
	for (const Task &record : store.tasks)
	{
		for (const TaskPeriod &earlier : record.periods)
		{
			number = std::max(number, earlier.number);
		}
	}
	store.tasks[task].periods.push_back({ start, {}, std::move(values), std::move(allocations), field, number + 1 });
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
	client.pick = Pick::None;
	for (std::size_t i = 0; i < client.totals.size(); i++)
	{
		Total &total = client.totals[i];
		total.restore.reset();
		total.held.reset();
		total.ask = false;
		total.sent = false;
		total.tries = 0;
		total.notSent = 0;
		total.offset = 0;
		if (const TotalValue *stored = find_stored(client, total); total.settable && stored != nullptr)
		{
			// Its own number, not the record's: it is shifted again when it reports
			const std::int32_t own = clamped(stored->value - shift(client.device, total.element, total.ddi));
			if (own != 0)
			{
				total.restore = own;
				client.queue.push_back(i);
			}
		}
	}
}

void TaskTotals::advance_pick(Client &client)
{
	if (phase != Phase::Running || client.pick == Pick::None || client.pick == Pick::Sent)
	{
		return;
	}
	if (client.pick == Pick::Queued)
	{
		if (std::any_of(client.totals.begin(), client.totals.end(), [](const Total &total) { return total.restore.has_value(); }))
		{
			return;
		}
		for (Total &total : client.totals)
		{
			total.ask = total.settable;
		}
		client.pick = Pick::Checking;
		queue_totals(client);
		return;
	}
	client.pick = Pick::Sent;
	if (std::any_of(client.totals.begin(), client.totals.end(), [](const Total &total) { return total.settable && total.additive && total.ask; }))
	{
		return; // One that didn't answer may have counted
	}
	for (const bool additive : { true, false }) // Sums first: their answers tell whether it has counted, before an average is read
	{
		for (std::size_t i = 0; i < client.totals.size(); i++)
		{
			Total &total = client.totals[i];
			if (total.additive != additive || !total.settable || total.ask || total.offset != 0)
			{
				continue;
			}
			const TotalValue *stored = find_stored(client, total);
			const std::int64_t recorded = stored != nullptr ? stored->value : 0;
			const std::int64_t own = recorded - shift(client.device, total.element, total.ddi);
			const std::int32_t target = clamped(recorded);
			if (own == target)
			{
				continue;
			}
			total.restore = target;
			total.held = own;
			total.sent = false;
			total.tries = 0;
			total.notSent = 0;
			shifts[{ client.device, total.element, total.ddi }] = recorded - target;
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
		if (old->restore && old->held)
		{
			// Set by a pick: it may still have the old number, and queue_restores() leaves a 0 out
			total.restore = old->restore;
			total.held = old->held;
			total.ask = true;
			const auto index = static_cast<std::size_t>(&total - client.totals.data());
			if (std::find(client.queue.begin(), client.queue.end(), index) == client.queue.end())
			{
				client.queue.push_back(index);
			}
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
			else if (phase == Phase::Running && unanswered.restore && unanswered.sent)
			{
				client.queue.push_back(*client.open); // Soon: once it has counted on, its number no longer shows whether it took the set
			}
			client.open.reset();
			if (++client.unansweredInARow >= MAX_UNANSWERED)
			{
				client.queue.clear();
			}
		}
		if (client.open || (client.setSentMs && (nowMs - *client.setSentMs) < SET_APPLIED_MS))
		{
			continue;
		}
		client.setSentMs.reset();
		if (client.queue.empty())
		{
			advance_pick(client);
		}
		if (client.queue.empty())
		{
			continue;
		}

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
					if (total.held)
					{
						// Its answer is the last old value, so what was counted since the check isn't lost
						messages.push_back({ name, total.element, total.ddi, std::nullopt });
						lastRequestOrTimeoutMs = nowMs;
					}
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
	return has_allocation(store.tasks[task].periods.back(), client.device);
}

std::optional<std::size_t> TaskTotals::record_to_resume(const std::string &field) const
{
	const std::optional<std::size_t> plain = last_plain(store.tasks, field);
	std::optional<std::size_t> last;
	const TaskPeriod *lastVisit = nullptr;
	for (std::size_t i = 0; i < store.tasks.size(); ++i)
	{
		const Task &record = store.tasks[i];
		if (!record.office && i != plain)
		{
			continue;
		}
		const auto visit = std::find_if(record.periods.rbegin(), record.periods.rend(), [&](const TaskPeriod &p) { return (p.field.empty() ? record.field : p.field) == field; });
		if (visit != record.periods.rend() && (lastVisit == nullptr || is_later_or_same(*visit, *lastVisit)))
		{
			last = i;
			lastVisit = &*visit;
		}
	}
	if (last && !store.tasks[*last].finished && (!store.tasks[*last].office || store.tasks[*last].office->folder == officeFolder))
	{
		return last;
	}
	return plain_record(field);
}

std::optional<std::size_t> TaskTotals::plain_record(const std::string &field) const
{
	const std::optional<std::size_t> plain = last_plain(store.tasks, field);
	return plain && !store.tasks[*plain].finished ? plain : std::nullopt;
}

std::vector<TotalValue> TaskTotals::values_before(const Task &record, std::size_t period, const std::vector<DeviceAllocation> &allocations) const
{
	std::vector<TotalValue> values;
	if (period > 0)
	{
		values = record.periods[period - 1].values;
	}
	add_office_totals(record, allocations, values);
	return values;
}

void TaskTotals::add_office_totals(const Task &record, const std::vector<DeviceAllocation> &allocations, std::vector<TotalValue> &values) const
{
	if (!record.office)
	{
		return;
	}
	const std::vector<OfficeTotal> &totals = record.office->totals;
	std::map<std::size_t, std::map<std::pair<std::uint16_t, std::uint16_t>, bool>> listed; // Reading the XML is slow, so once and only when needed
	for (const OfficeTotal &total : totals)
	{
		if (total.structureLabel.size() < BASE_LABEL_DIGITS)
		{
			continue;
		}
		std::vector<TotalValue> matches; // More than one when an implement is stored with and without an extension of its label
		for (std::size_t device = 0; device < store.devices.size(); ++device)
		{
			const TaskDevice &known = store.devices[device];
			if (known.name != total.client || !known.structureLabel.ends_with(total.structureLabel))
			{
				continue;
			}
			const bool hasItsOwn = known.structureLabel != total.structureLabel && std::any_of(totals.begin(), totals.end(), [&](const OfficeTotal &t) {
				                       return t.client == total.client && t.structureLabel == known.structureLabel && t.element == total.element && t.ddi == total.ddi;
			                       });
			if (hasItsOwn)
			{
				continue;
			}
			if (!listed.contains(device))
			{
				listed[device] = isoxml::device_totals(known.xml);
			}
			const auto found = listed[device].find({ total.element, total.ddi });
			if (found != listed[device].end())
			{
				matches.push_back({ device, total.element, total.ddi, total.value, found->second });
			}
		}

		// The first that took part stays the same during a visit, so a later move takes off what was added here
		const auto first = std::find_first_of(allocations.begin(), allocations.end(), matches.begin(), matches.end(), [](const DeviceAllocation &a, const TotalValue &m) { return a.device == m.device; });
		const auto owner = first != allocations.end() ? std::find_if(matches.begin(), matches.end(), [&first](const TotalValue &m) { return m.device == first->device; }) : matches.begin();
		if (matches.empty() || (first == allocations.end() && matches.size() > 1) || find_same(values, *owner) != nullptr)
		{
			continue;
		}
		const auto holder = std::find_if(values.begin(), values.end(), [&matches](const TotalValue &v) { return find_same(matches, v) != nullptr; });
		if (holder == values.end())
		{
			values.push_back(*owner);
		}
		else if (first != allocations.end() && holder->value == total.value) // Nothing was counted on it yet
		{
			*holder = *owner;
		}
	}
}

void TaskTotals::mark_picked(const std::vector<TotalValue> &before, const std::vector<TotalValue> &carried)
{
	for (auto &[name, client] : clients)
	{
		if (!took_part(client))
		{
			continue;
		}
		const bool restoring = std::any_of(client.totals.begin(), client.totals.end(), [](const Total &total) { return total.restore && !total.held; });
		client.pick = !restoring && !has_counted(before, carried, client.device) ? Pick::Queued : Pick::None;
	}
}

std::int64_t TaskTotals::shift(std::size_t device, std::uint16_t element, std::uint16_t ddi) const
{
	const auto found = shifts.find({ device, element, ddi });
	return found != shifts.end() ? found->second : 0;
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
