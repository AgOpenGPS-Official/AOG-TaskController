#include "task_store.hpp"

#include "config_file.hpp"
#include "logging_utils.hpp"

#include <algorithm>
#include <charconv>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>

namespace
{
	using json = nlohmann::json;

	constexpr int HEX_NAME_DIGITS = 16;

	std::string name_to_hex(std::uint64_t name)
	{
		std::ostringstream text;
		text << std::hex << std::setfill('0') << std::setw(HEX_NAME_DIGITS) << name;
		return text.str();
	}

	std::uint64_t name_from_hex(const std::string &text)
	{
		std::uint64_t name = 0;
		const char *end = text.data() + text.size();
		const auto result = std::from_chars(text.data(), end, name, 16);
		if (text.size() != HEX_NAME_DIGITS || result.ec != std::errc() || result.ptr != end)
		{
			throw std::invalid_argument("device name is not 16 hex digits");
		}
		return name;
	}

	void check_device(const TaskStore &store, std::size_t device)
	{
		if (device >= store.devices.size())
		{
			throw std::out_of_range("reference to device " + std::to_string(device) + " but there are " + std::to_string(store.devices.size()));
		}
	}

	json office_to_json(const OfficeLink &office)
	{
		json totals = json::array();
		for (const OfficeTotal &total : office.totals)
		{
			totals.push_back({ { "client", name_to_hex(total.client) }, { "structureLabel", total.structureLabel }, { "element", total.element }, { "ddi", total.ddi }, { "value", total.value } });
		}
		return { { "folder", office.folder }, { "task", office.task }, { "name", office.name }, { "totals", totals } };
	}

	OfficeLink office_from_json(const json &data)
	{
		OfficeLink office{ data.at("folder").get<std::string>(), data.at("task").get<std::string>(), data.at("name").get<std::string>(), {} };
		for (const json &total : data.at("totals"))
		{
			office.totals.push_back({ name_from_hex(total.at("client").get<std::string>()),
			                          total.at("structureLabel").get<std::string>(),
			                          total.at("element").get<std::uint16_t>(),
			                          total.at("ddi").get<std::uint16_t>(),
			                          total.at("value").get<std::int32_t>() });
		}
		return office;
	}

	json to_json(const TaskStore &store, const std::string &localTime)
	{
		json devices = json::array();
		for (const TaskDevice &device : store.devices)
		{
			devices.push_back({ { "name", name_to_hex(device.name) }, { "structureLabel", device.structureLabel }, { "xml", device.xml } });
		}

		const bool hasOffice = std::any_of(store.tasks.begin(), store.tasks.end(), [](const Task &task) { return task.office.has_value(); });
		json tasks = json::array();
		for (const Task &task : store.tasks)
		{
			json periods = json::array();
			for (const TaskPeriod &period : task.periods)
			{
				json values = json::array();
				for (const TotalValue &value : period.values)
				{
					values.push_back({ { "device", value.device }, { "element", value.element }, { "ddi", value.ddi }, { "value", value.value }, { "settable", value.settable } });
				}
				json allocations = json::array();
				for (const DeviceAllocation &allocation : period.allocations)
				{
					allocations.push_back({ { "device", allocation.device }, { "start", allocation.start }, { "stop", allocation.stop } });
				}
				json savedPeriod = { { "start", period.start }, { "stop", period.stop }, { "allocations", allocations }, { "values", values } };
				if (task.office)
				{
					savedPeriod["field"] = period.field;
				}
				if (hasOffice)
				{
					savedPeriod["number"] = period.number;
				}
				periods.push_back(savedPeriod);
			}
			json savedTask = { { "field", task.field }, { "finished", task.finished }, { "periods", periods } };
			if (task.office)
			{
				savedTask["office"] = office_to_json(*task.office);
			}
			tasks.push_back(savedTask);
		}
		return { { "saved", localTime }, { "devices", devices }, { "tasks", tasks } };
	}

	TaskStore from_json(const json &data)
	{
		TaskStore store;
		for (const json &device : data.at("devices"))
		{
			store.devices.push_back({ name_from_hex(device.at("name").get<std::string>()),
			                          device.at("structureLabel").get<std::string>(),
			                          device.at("xml").get<std::string>() });
		}

		const std::string saved = data.at("saved").get<std::string>();
		for (const json &task : data.at("tasks"))
		{
			Task &loaded = store.tasks.emplace_back();
			loaded.field = task.at("field").get<std::string>();
			loaded.finished = task.at("finished").get<bool>();
			if (task.contains("office"))
			{
				loaded.office = office_from_json(task.at("office"));
			}
			for (const json &period : task.at("periods"))
			{
				TaskPeriod &loadedPeriod = loaded.periods.emplace_back();
				loadedPeriod.start = period.at("start").get<std::string>();
				loadedPeriod.stop = period.at("stop").get<std::string>();
				loadedPeriod.field = period.value("field", "");
				loadedPeriod.number = period.value("number", std::uint32_t{ 0 });
				for (const json &allocation : period.value("allocations", json::array()))
				{
					const std::size_t device = allocation.at("device").get<std::size_t>();
					check_device(store, device);
					loadedPeriod.allocations.push_back({ device, allocation.at("start").get<std::string>(), allocation.at("stop").get<std::string>() });
				}
				for (const json &value : period.at("values"))
				{
					const std::size_t device = value.at("device").get<std::size_t>();
					check_device(store, device);
					loadedPeriod.values.push_back({ device,
					                                value.at("element").get<std::uint16_t>(),
					                                value.at("ddi").get<std::uint16_t>(),
					                                value.at("value").get<std::int64_t>(),
					                                value.value("settable", true) });
				}
			}
			// A period still running when the file was written was cut short by the program ending
			if (!loaded.periods.empty() && loaded.periods.back().stop.empty())
			{
				loaded.periods.back().close(saved);
				store.interrupted = store.tasks.size() - 1;
			}
		}
		return store;
	}
}

void TaskPeriod::close(const std::string &time)
{
	stop = time;
	for (DeviceAllocation &allocation : allocations)
	{
		if (allocation.stop.empty())
		{
			allocation.stop = time;
		}
	}
}

bool TaskStore::load(const std::filesystem::path &path)
{
	std::error_code error;
	if (std::filesystem::status(path, error).type() == std::filesystem::file_type::not_found)
	{
		return true;
	}

	TaskStore loaded;
	std::string reason;
	try
	{
		std::ifstream file(path, std::ios::binary);
		loaded = from_json(json::parse(file));
	}
	catch (const std::exception &e)
	{
		reason = e.what();
	}
	if (reason.empty())
	{
		*this = std::move(loaded);
		return true;
	}

	std::filesystem::path badPath = path;
	badPath += "." + std::to_string(std::time(nullptr)) + ".bad";
	std::filesystem::rename(path, badPath, error);
	if (error)
	{
		log("Tasks") << "Can't use " << path.string() << " (" << reason << ") and can't move it aside: " << error.message() << std::endl;
		return false;
	}
	log("Tasks") << "Can't use " << path.string() << " (" << reason << "), kept as " << badPath.string() << std::endl;
	*this = TaskStore();
	return true;
}

bool TaskStore::save(const std::filesystem::path &path, const std::string &localTime) const
{
	return config_file::write(path, to_json(*this, localTime).dump(4, ' ', false, json::error_handler_t::replace));
}
