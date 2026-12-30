/**
 * @file task_totals.hpp
 * @brief Collects the totals of the connected implements per AgOpenGPS field and keeps them in a TaskStore.
 */
#pragma once

#include "isobus/isobus/isobus_device_descriptor_object_pool.hpp"
#include "task_store.hpp"

#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

struct ShownTask
{
	std::size_t index; ///< In TaskStore::tasks
	bool running;
};

/// One period of one record
struct Visit
{
	std::size_t task; ///< In TaskStore::tasks
	std::size_t period;

	bool operator==(const Visit &) const = default;
};

class TaskTotals
{
public:
	struct Message
	{
		std::uint64_t client;
		std::uint16_t element;
		std::uint16_t ddi;
		std::optional<std::int32_t> setValue; ///< No value: a request
	};

	static constexpr std::uint32_t STATUS_SENT_MS = 250; ///< The stack keeps 200 ms between TC Status messages, so a changed one is normally out by then
	static constexpr std::uint32_t RESPONSE_TIMEOUT_MS = 1250; ///< The standard asks to wait at least this long for an answer
	static constexpr std::uint8_t MAX_UNANSWERED = 2; ///< Requests in a row, before an implement is left alone until the next round
	static constexpr std::uint32_t CLOSING_LIMIT_MS = 15000; ///< The next field waits at most this long for the closing. The last final request goes out a response timeout before, so its answer still counts; totals not asked keep their last value
	static constexpr std::uint32_t SET_APPLIED_MS = 250; ///< A set is requested back only after this: AgIsoStack's client answers the requests of one update before it applies the sets
	static constexpr std::uint32_t POLL_INTERVAL_MS = 60000; ///< So an unexpected shutdown normally loses about a minute
	static constexpr std::uint8_t RESTORE_TRIES = 2; ///< The set, unanswered requests and low answers after the set all count, before the implement is taken as not accepting the total

	/// @param localTime Gives the time for the files; empty: the system clock
	explicit TaskTotals(std::function<std::string()> localTime = {});

	/// @brief Loads the stored tasks and saves there from now on; without it nothing is saved. Call it before any client connects
	void load(const std::filesystem::path &directory);
	/// @brief When the running task's field is no longer the open one, its period ends at once; update() then collects the final totals
	/// @param name Empty: the field was closed
	void set_open_field(const std::string &name);
	void client_connected(std::uint64_t name, isobus::DeviceDescriptorObjectPool &pool);
	void client_left(std::uint64_t name);
	void on_value(std::uint64_t name, std::uint16_t element, std::uint16_t ddi, std::int32_t value);
	/// @returns what to send now; also moves the task on, so call it every update
	std::vector<Message> update(std::uint32_t nowMs);
	/// @brief The set in a message from update() couldn't be sent: it is sent again, instead of counting as refused
	void set_not_sent(std::uint64_t name, std::uint16_t element, std::uint16_t ddi);
	/// @returns the clients that didn't take a stored total while the field was open, each once per resume or reconnect; also clears the list
	std::vector<std::uint64_t> take_refused_restores();
	/// @brief Keeps the bit on while no field is open: some implements only switch sections while a task runs
	void set_active_without_task(bool on);
	bool is_active() const; ///< What the TC Status task totals active bit should be
	/// @returns the running task, else the one that stopped last; nothing when there is none
	std::optional<ShownTask> shown_task() const;
	/// @returns the field of the task that was running when the TC last stopped. Nothing until AgOpenGPS says that no field is open, and nothing once a field has opened or the task is finished
	std::optional<std::string> interrupted_field() const;
	/// @brief Sets or clears the task's finished flag and saves at once. While its field is open the task goes on: a
	/// finished task is not resumed the next time its field opens
	/// @returns false when there is no such task
	bool set_task_finished(std::size_t index, bool finished);
	/// @brief The folder of the current office file, empty when there is none. A task of another one isn't resumed
	void set_office_folder(const std::string &folder);
	/// @returns the visit that runs, else the last one; nothing when there is none
	std::optional<Visit> current_visit() const;
	/// @brief Moves the visit and what was counted in it to an office task, or with nothing to the field's plain record. Saves at once
	/// @returns false when it isn't the current visit any more, or the office task is finished or of an older office file: then nothing changed
	bool move_visit(const Visit &visit, const std::optional<OfficeLink> &to);
	/// @returns the last read time per device index of every connected implement
	std::map<std::size_t, std::string> read_times() const;
	/// @returns false while that total is collected: send no request for it then. Else notes the request, as its
	/// answer, which looks the same, could otherwise be taken for the answer to a restore's
	bool allow_request_elsewhere(std::uint64_t name, std::uint16_t element, std::uint16_t ddi, std::uint32_t nowMs);
	const TaskStore &get_store() const;

private:
	enum class Phase
	{
		Idle,
		Clearing, ///< Waiting for the status without the bit to go out
		Starting, ///< Waiting for the status with the bit to go out
		Running,
		Pausing ///< Waits a response timeout first, so an answer to a request sent before is not taken for the final total
	};

	/// How far an implement that has counted nothing since a pick is with getting the picked record's totals
	enum class Pick
	{
		None, ///< No pick, or it has counted since
		Queued,
		Checking, ///< All totals are requested once more: one that moved means it works, then nothing is set
		Sent
	};

	struct Total
	{
		std::uint16_t element;
		std::uint16_t ddi;
		bool settable = false; ///< A lifetime total is not settable: it is stored, never set
		bool additive = true; ///< An average, maximum or minimum can't be restored by adding the stored value
		std::uint32_t missed = 0; ///< 0: its last request was answered. The others are requested after those, the longest ago missed first
		std::optional<std::int32_t> restore; ///< The stored value, until the implement is known to have it or not to take it
		std::optional<std::int64_t> held; ///< After a pick: the number the implement had before it was set to restore
		bool ask = false; ///< Request it before setting it: it was just set, or the implement may still have its count
		bool sent = false; ///< Set once already: a low answer is requested again, not set twice, as a late implement answers a request before it applies the set sent ahead of it
		std::uint8_t tries = 0;
		std::uint8_t notSent = 0; ///< Sets the stack couldn't send: they give their try back, but RESTORE_TRIES of them end the restore
		std::int32_t offset = 0; ///< Added to what the implement reports when it didn't take the stored value
		std::optional<std::uint32_t> requestedElsewhereMs; ///< A restore requests it only a response timeout after this

		bool operator==(const Total &other) const
		{
			return element == other.element && ddi == other.ddi;
		}

		/// @returns whether value is still the number from before the pick, or counted on from it
		bool has_held(std::int64_t value) const
		{
			return held && restore && (additive ? value >= *held && (value < *restore || *restore < *held) : value == *held);
		}
	};

	struct Client
	{
		std::size_t device; ///< Index in TaskStore::devices
		std::vector<Total> totals;
		std::deque<std::size_t> queue; ///< Indices in totals
		std::optional<std::size_t> open;
		std::uint32_t openSinceMs = 0;
		std::uint8_t unansweredInARow = 0;
		std::uint32_t lastMissed = 0;
		std::optional<std::uint32_t> setSentMs; ///< Nothing more is sent until SET_APPLIED_MS after it
		bool refusedListed = false;
		Pick pick = Pick::None;
		std::string lastRead; ///< Local time of the last value, empty before the first
	};

	bool step(std::uint32_t nowMs, std::vector<Message> &messages);
	void begin(std::uint32_t nowMs);
	void poll(std::uint32_t nowMs);
	void finish_pause();
	void clear_requests();
	void queue_totals(Client &client);
	void queue_all();
	void queue_restores(Client &client);
	/// @brief Moves a pick on once the implement's queue is empty
	void advance_pick(Client &client);
	static void ask_first(Client &client, const Client &before);
	void send_requests(std::uint32_t nowMs, std::vector<Message> &messages);
	bool is_period_running() const; ///< Ends when the field closes, before the phase leaves Running
	bool may_set(const Total &total) const;
	TotalValue *find_stored(const Client &client, const Total &total);
	/// @returns false for an implement that connected after the field closed: what it counted isn't this field's
	bool took_part(const Client &client) const;
	/// @returns the record a visit to this field goes on in, nothing when it needs a new one
	std::optional<std::size_t> record_to_resume(const std::string &field) const;
	/// @returns the field's last plain record if it is unfinished, also when its visits moved away
	std::optional<std::size_t> plain_record(const std::string &field) const;
	/// @returns the totals a visit starts with in this record: those of the visit before it, and the office's own
	std::vector<TotalValue> values_before(const Task &record, std::size_t period, const std::vector<DeviceAllocation> &allocations) const;
	/// @brief Adds the office's totals of the implements we know, unless the values have them already. Each goes to one device: the first that took part, or the only one that matches
	void add_office_totals(const Task &record, const std::vector<DeviceAllocation> &allocations, std::vector<TotalValue> &values) const;
	/// @brief After a visit moved: notes the implements that counted nothing in it, so they get the record's totals
	void mark_picked(const std::vector<TotalValue> &before, const std::vector<TotalValue> &carried);
	std::int64_t shift(std::size_t device, std::uint16_t element, std::uint16_t ddi) const;
	bool all_idle() const;
	std::size_t total_count() const;
	void save();

	std::function<std::string()> localTime;
	TaskStore store;
	std::filesystem::path directory;
	bool canSave = false;
	std::map<std::uint64_t, Client> clients;
	std::map<std::uint64_t, Client> leftClients; ///< Left during this task: back in it, they may still have their count
	std::vector<std::uint64_t> refusedRestores;

	std::optional<std::string> wanted; ///< Not set until AgOpenGPS names a field or closes it
	bool active = true;
	bool activeWithoutTask = false; ///< See set_active_without_task()
	std::string officeFolder; ///< See set_office_folder()
	Phase phase = Phase::Idle;
	std::uint32_t phaseSinceMs = 0;
	std::optional<std::uint32_t> lastRequestOrTimeoutMs; ///< The last request, ours or from elsewhere, or our last timeout: a task starts only a response timeout after it, as a late answer could carry the last field's count
	std::size_t task = 0; ///< Index in TaskStore::tasks, while Starting, Running or Pausing
	std::map<std::tuple<std::size_t, std::uint16_t, std::uint16_t>, std::int64_t> shifts; ///< Of the running visit, by device, element and DDI: what the record has minus what the implement has. An implement counts on from the record the visit started in
	bool pauseQueued = false;
	bool pollDue = false;
	bool polling = false;
	std::uint32_t pollSinceMs = 0;
};
