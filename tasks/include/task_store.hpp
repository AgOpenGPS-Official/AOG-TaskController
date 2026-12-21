/**
 * @file task_store.hpp
 * @brief The tasks and implement totals collected per field, kept in tasks.json.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

struct TotalValue
{
	std::size_t device; ///< Index in TaskStore::devices
	std::uint16_t element;
	std::uint16_t ddi;
	std::int32_t value;
	bool settable = true; ///< Not settable: a lifetime total, stored but never set
};

/// One stretch in which an implement was connected while the field was open: one that comes back gets another
struct DeviceAllocation
{
	std::size_t device; ///< Index in TaskStore::devices
	std::string start;
	std::string stop; ///< Empty while the implement is connected and the period is running
};

struct TaskPeriod
{
	std::string start;
	std::string stop; ///< Empty while the period is running
	std::vector<TotalValue> values;
	std::vector<DeviceAllocation> allocations;

	/// @brief Stops the period and the allocations that are still running
	void close(const std::string &time);
};

struct Task
{
	std::string field;
	bool finished = false;
	std::vector<TaskPeriod> periods;
};

struct TaskDevice
{
	std::uint64_t name;
	std::string structureLabel; ///< As hex
	std::string xml; ///< Its DVC element
};

/// Nothing is ever deleted from the store, so a position is an ID: the first task is 1
struct TaskStore
{
	std::vector<TaskDevice> devices;
	std::vector<Task> tasks;
	std::optional<std::size_t> interrupted; ///< The task that was still running in the loaded file. Not saved

	/// @returns false when a file is there but can't be used or moved aside: then don't save over it
	bool load(const std::filesystem::path &path);
	bool save(const std::filesystem::path &path, const std::string &localTime) const;
};
