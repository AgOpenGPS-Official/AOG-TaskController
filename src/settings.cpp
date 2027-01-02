/**
 * @author Daan Steenbergen
 * @brief An interface to store/load AOG-TC settings to/from a file
 * @version 0.1
 * @date 2025-1-14
 *
 * @copyright 2025 Daan Steenbergen
 */
#include "settings.hpp"
#include "config_file.hpp"
#include "logging_utils.hpp"

#include <algorithm>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <tuple>
#include <type_traits>

#if defined(_WIN32)
#include <ShlObj_core.h>
#include <Windows.h>
#endif

using json = nlohmann::json;

const std::string Settings::DEFAULT_LANGUAGE_CODE = "en";
const std::string Settings::DEFAULT_COUNTRY_CODE = "US";

bool Settings::load()
{
	return load(get_filename_path("settings.json"));
}

bool Settings::load(const std::filesystem::path &path)
{
	std::scoped_lock lock(settingsMutex);
	std::ifstream file(path);
	if (!file.is_open())
	{
		return false;
	}

	const json data = json::parse(file, nullptr, false);
	file.close();
	if (!data.is_object())
	{
		// The next save replaces the file, so move the operator's version aside for repair, like tasks.json
		std::filesystem::path badPath = path;
		badPath += "." + std::to_string(std::time(nullptr)) + ".bad";
		std::error_code error;
		std::filesystem::rename(path, badPath, error);
		std::cout << "[" << get_timestamp() << "] " << path.string() << " is not valid JSON, using the default settings. "
		          << (error ? "Can't move it aside: " + error.message() : "Kept as " + badPath.string()) << std::endl;
		return false;
	}

	auto loadBytes = [&data](const char *key, auto &value, const auto &defaultValue) {
		value = defaultValue;
		if (!data.contains(key))
		{
			return;
		}
		try
		{
			const auto parts = data[key].get<std::array<int, std::tuple_size_v<std::remove_reference_t<decltype(value)>>>>();
			if (std::all_of(parts.begin(), parts.end(), [](int part) { return part >= 0 && part <= 255; }))
			{
				std::transform(parts.begin(), parts.end(), value.begin(), [](int part) { return static_cast<std::uint8_t>(part); });
			}
			else
			{
				std::cout << "[" << get_timestamp() << "] Invalid " << key << " " << data[key].dump() << " (each part 0-255), using the default" << std::endl;
			}
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing '" << key << "': " << e.what() << std::endl;
		}
	};
	loadBytes("subnet", configuredSubnet, DEFAULT_SUBNET);
	loadBytes("languageFormats", languageFormats, DEFAULT_LANGUAGE_FORMATS);

	auto loadBoolean = [&data](const char *key, bool defaultValue) {
		try
		{
			return data.value(key, defaultValue);
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing '" << key << "': " << e.what() << std::endl;
			return defaultValue;
		}
	};
	tecuEnabled = loadBoolean("tecuEnabled", DEFAULT_TECU_ENABLED);
	nmeaSendEnabled = loadBoolean("nmeaSendEnabled", DEFAULT_NMEA_SEND_ENABLED);
	aogHeartbeatEnabled = loadBoolean("aogHeartbeatEnabled", DEFAULT_AOG_HEARTBEAT_ENABLED);
	vtEnabled = loadBoolean("vtEnabled", DEFAULT_VT_ENABLED);
	sectionControlOnConnect = loadBoolean("sectionControlOnConnect", DEFAULT_SECTION_CONTROL_ON_CONNECT);
	sectionControlOnFieldOpen = loadBoolean("sectionControlOnFieldOpen", DEFAULT_SECTION_CONTROL_ON_FIELD_OPEN);
	announceTcGeo = loadBoolean("announceTcGeo", DEFAULT_ANNOUNCE_TC_GEO);

	if (data.contains("tcVersion"))
	{
		try
		{
			int version = data["tcVersion"].get<int>();
			if (version >= 0 && version <= 4)
			{
				tcVersion = static_cast<std::uint8_t>(version);
			}
			else
			{
				std::cout << "[" << get_timestamp() << "] Invalid tcVersion " << version << ", using default " << static_cast<int>(DEFAULT_TC_VERSION) << std::endl;
				tcVersion = DEFAULT_TC_VERSION;
			}
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing 'tcVersion': " << e.what() << std::endl;
			tcVersion = DEFAULT_TC_VERSION;
		}
	}
	else
	{
		tcVersion = DEFAULT_TC_VERSION; // Key not found, use default
	}

	tecuNumber = 0;
	if (data.contains("tecuNumber"))
	{
		const auto &value = data["tecuNumber"];
		const int number = value.is_number_integer() ? value.get<int>() : -1;
		if (number >= 0 && number <= MAX_TECU_NUMBER)
		{
			tecuNumber = static_cast<std::uint8_t>(number);
		}
		else
		{
			std::cout << "[" << get_timestamp() << "] Invalid tecuNumber " << value.dump() << " (1-" << static_cast<int>(MAX_TECU_NUMBER) << ", or 0 for automatic), using automatic" << std::endl;
		}
	}

	tcNumber = DEFAULT_TC_NUMBER;
	if (data.contains("tcNumber"))
	{
		try
		{
			int number = data["tcNumber"].get<int>();
			if (number >= TC_NUMBER_AUTOMATIC && number <= MAX_TC_NUMBER)
			{
				tcNumber = static_cast<std::uint8_t>(number);
			}
			else
			{
				std::cout << "[" << get_timestamp() << "] Invalid tcNumber " << number << " (1-" << static_cast<int>(MAX_TC_NUMBER) << ", or 0 for automatic), using default " << static_cast<int>(DEFAULT_TC_NUMBER) << std::endl;
			}
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing 'tcNumber': " << e.what() << std::endl;
		}
	}

	lastAutomaticTcNumber = 0;
	if (data.contains("lastAutomaticTcNumber"))
	{
		try
		{
			const int number = data["lastAutomaticTcNumber"].get<int>();
			lastAutomaticTcNumber = (number >= 1 && number <= MAX_TC_NUMBER) ? static_cast<std::uint8_t>(number) : 0;
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing 'lastAutomaticTcNumber': " << e.what() << std::endl;
		}
	}

	tcAddresses.clear();
	if (data.contains("tcAddresses"))
	{
		try
		{
			for (const auto &[key, value] : data["tcAddresses"].get<std::map<std::string, int>>())
			{
				const int number = std::atoi(key.c_str());
				if (number >= 1 && number <= MAX_TC_NUMBER && value >= 128 && value <= 247) // Self-configurable addresses
				{
					tcAddresses[static_cast<std::uint8_t>(number)] = static_cast<std::uint8_t>(value);
				}
			}
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing 'tcAddresses': " << e.what() << std::endl;
		}
	}

	auto loadCode = [&data](const char *key, const std::string &defaultValue, bool mayBeEmpty) {
		// Not isalpha: it depends on the locale, and is undefined for a negative char
		const auto isLetter = [](char c) { return ((c >= 'A') && (c <= 'Z')) || ((c >= 'a') && (c <= 'z')); };
		if (!data.contains(key))
		{
			return defaultValue;
		}
		try
		{
			const auto code = data[key].get<std::string>();
			if ((mayBeEmpty && code.empty()) || ((2 == code.size()) && isLetter(code[0]) && isLetter(code[1])))
			{
				return code;
			}
			std::cout << "[" << get_timestamp() << "] Invalid " << key << " " << data[key].dump() << ", using default " << defaultValue << std::endl;
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing '" << key << "': " << e.what() << std::endl;
		}
		return defaultValue;
	};
	languageCode = loadCode("languageCode", DEFAULT_LANGUAGE_CODE, false);
	countryCode = loadCode("countryCode", DEFAULT_COUNTRY_CODE, true);

	return true;
}

bool Settings::save() const
{
	std::scoped_lock lock(settingsMutex);
	json data;
	data["subnet"] = configuredSubnet;
	data["tecuEnabled"] = tecuEnabled;
	data["nmeaSendEnabled"] = nmeaSendEnabled;
	data["aogHeartbeatEnabled"] = aogHeartbeatEnabled;
	data["vtEnabled"] = vtEnabled;
	data["sectionControlOnConnect"] = sectionControlOnConnect;
	data["sectionControlOnFieldOpen"] = sectionControlOnFieldOpen;
	data["announceTcGeo"] = announceTcGeo;
	data["tcVersion"] = tcVersion;
	data["tcNumber"] = tcNumber;
	data["tecuNumber"] = tecuNumber;
	data["lastAutomaticTcNumber"] = lastAutomaticTcNumber;
	data["tcAddresses"] = json::object();
	for (const auto &[number, address] : tcAddresses)
	{
		data["tcAddresses"][std::to_string(number)] = address;
	}
	data["languageCode"] = languageCode;
	data["countryCode"] = countryCode;
	data["languageFormats"] = languageFormats;

	return config_file::write(get_filename_path("settings.json"), data.dump(4));
}

std::array<std::uint8_t, 3> Settings::get_subnet() const
{
	std::scoped_lock lock(settingsMutex);
	return configuredSubnet;
}

std::string Settings::get_subnet_string() const
{
	std::scoped_lock lock(settingsMutex);
	return std::to_string(configuredSubnet[0]) + '.' + std::to_string(configuredSubnet[1]) + '.' + std::to_string(configuredSubnet[2]) + ".0";
}

bool Settings::set_subnet(std::array<std::uint8_t, 3> subnet, bool save)
{
	std::scoped_lock lock(settingsMutex);
	configuredSubnet = subnet;
	if (save)
	{
		return this->save();
	}
	return true;
}

bool Settings::is_tecu_enabled() const
{
	std::scoped_lock lock(settingsMutex);
	return tecuEnabled;
}

bool Settings::set_tecu_enabled(bool enabled, bool save)
{
	return set_boolean(tecuEnabled, enabled, save);
}

bool Settings::is_nmea_send_enabled() const
{
	std::scoped_lock lock(settingsMutex);
	return nmeaSendEnabled;
}

bool Settings::set_nmea_send_enabled(bool enabled, bool save)
{
	return set_boolean(nmeaSendEnabled, enabled, save);
}

bool Settings::set_boolean(bool &setting, bool enabled, bool save)
{
	std::scoped_lock lock(settingsMutex);
	const bool previousValue = setting;
	setting = enabled;
	if (!save || this->save())
	{
		return true;
	}
	setting = previousValue;
	return false;
}

bool Settings::is_vt_enabled() const
{
	std::scoped_lock lock(settingsMutex);
	return vtEnabled;
}

bool Settings::set_vt_enabled(bool enabled, bool save)
{
	return set_boolean(vtEnabled, enabled, save);
}

bool Settings::is_section_control_on_connect() const
{
	std::scoped_lock lock(settingsMutex);
	return sectionControlOnConnect;
}

bool Settings::set_section_control_on_connect(bool enabled, bool save)
{
	return set_boolean(sectionControlOnConnect, enabled, save);
}

bool Settings::is_announce_tc_geo() const
{
	std::scoped_lock lock(settingsMutex);
	return announceTcGeo;
}

bool Settings::set_announce_tc_geo(bool enabled, bool save)
{
	return set_boolean(announceTcGeo, enabled, save);
}

bool Settings::is_section_control_on_field_open() const
{
	std::scoped_lock lock(settingsMutex);
	return sectionControlOnFieldOpen;
}

bool Settings::set_section_control_on_field_open(bool enabled, bool save)
{
	return set_boolean(sectionControlOnFieldOpen, enabled, save);
}

bool Settings::is_aog_heartbeat_enabled() const
{
	std::scoped_lock lock(settingsMutex);
	return aogHeartbeatEnabled;
}

bool Settings::set_aog_heartbeat_enabled(bool enabled, bool save)
{
	return set_boolean(aogHeartbeatEnabled, enabled, save);
}

std::uint8_t Settings::get_tc_version() const
{
	std::scoped_lock lock(settingsMutex);
	return tcVersion;
}

bool Settings::set_tc_version(std::uint8_t version, bool save)
{
	std::scoped_lock lock(settingsMutex);
	if (version > 4)
	{
		std::cout << "[" << get_timestamp() << "] Invalid TC version " << static_cast<int>(version) << ", using default " << static_cast<int>(DEFAULT_TC_VERSION) << std::endl;
		tcVersion = DEFAULT_TC_VERSION;
	}
	else
	{
		tcVersion = version;
	}
	if (save)
	{
		return this->save();
	}
	return true;
}

std::uint8_t Settings::get_tc_number() const
{
	std::scoped_lock lock(settingsMutex);
	return tcNumber;
}

bool Settings::is_tc_number_automatic() const
{
	return TC_NUMBER_AUTOMATIC == get_tc_number();
}

bool Settings::set_tc_number(std::uint8_t number, bool save)
{
	std::scoped_lock lock(settingsMutex);
	const std::uint8_t previousNumber = tcNumber;
	if (number > MAX_TC_NUMBER)
	{
		std::cout << "[" << get_timestamp() << "] Invalid TC number " << static_cast<int>(number) << " (1-" << static_cast<int>(MAX_TC_NUMBER) << ", or 0 for automatic), using default " << static_cast<int>(DEFAULT_TC_NUMBER) << std::endl;
		tcNumber = DEFAULT_TC_NUMBER;
	}
	else
	{
		tcNumber = number;
	}
	if (!save || this->save())
	{
		return true;
	}
	tcNumber = previousNumber;
	return false;
}

std::uint8_t Settings::get_tecu_number() const
{
	std::scoped_lock lock(settingsMutex);
	return tecuNumber;
}

bool Settings::set_tecu_number(std::uint8_t number, bool save)
{
	std::scoped_lock lock(settingsMutex);
	if (number > MAX_TECU_NUMBER)
	{
		return false;
	}
	const std::uint8_t previousNumber = tecuNumber;
	tecuNumber = number;
	if (!save || this->save())
	{
		return true;
	}
	tecuNumber = previousNumber;
	return false;
}

std::uint8_t Settings::get_last_automatic_tc_number() const
{
	std::scoped_lock lock(settingsMutex);
	return lastAutomaticTcNumber;
}

bool Settings::set_last_automatic_tc_number(std::uint8_t number)
{
	std::scoped_lock lock(settingsMutex);
	lastAutomaticTcNumber = number;
	return save();
}

std::optional<std::uint8_t> Settings::get_tc_address(std::uint8_t number) const
{
	std::scoped_lock lock(settingsMutex);
	const auto found = tcAddresses.find(number);
	return tcAddresses.end() == found ? std::nullopt : std::optional<std::uint8_t>(found->second);
}

bool Settings::set_tc_address(std::uint8_t number, std::uint8_t address)
{
	std::scoped_lock lock(settingsMutex);
	tcAddresses[number] = address;
	return save();
}

std::string Settings::get_language_code() const
{
	std::scoped_lock lock(settingsMutex);
	return languageCode;
}

bool Settings::set_language_code(std::string code, bool save)
{
	std::scoped_lock lock(settingsMutex);
	languageCode = code;
	if (save)
	{
		return this->save();
	}
	return true;
}

std::string Settings::get_country_code() const
{
	std::scoped_lock lock(settingsMutex);
	return countryCode;
}

bool Settings::set_country_code(std::string code, bool save)
{
	std::scoped_lock lock(settingsMutex);
	countryCode = code;
	if (save)
	{
		return this->save();
	}
	return true;
}

std::array<std::uint8_t, 4> Settings::get_language_formats() const
{
	std::scoped_lock lock(settingsMutex);
	return languageFormats;
}

bool Settings::set_language_formats(std::array<std::uint8_t, 4> formats, bool save)
{
	std::scoped_lock lock(settingsMutex);
	languageFormats = formats;
	if (save)
	{
		return this->save();
	}
	return true;
}

namespace
{
	std::filesystem::path get_base_config_dir()
	{
#if defined(_WIN32)
		// XDG_CONFIG_HOME, when set, wins here too, so the tests get a folder of
		// their own instead of the developer's (Windows itself never sets it).
		char *xdg = nullptr;
		std::size_t xdgLength = 0;
		if ((_dupenv_s(&xdg, &xdgLength, "XDG_CONFIG_HOME") == 0) && (xdg != nullptr))
		{
			const std::filesystem::path xdgPath(xdg);
			free(xdg);
			if (!xdgPath.empty())
			{
				return xdgPath / PROJECT_NAME;
			}
		}
		// Use the same call the original Windows build linked against, so we
		// don't take a new ole32 dependency. CSIDL_APPDATA == FOLDERID_RoamingAppData.
		char path[MAX_PATH] = { 0 };
		if (SHGetFolderPathA(NULL, CSIDL_APPDATA, NULL, 0, path) != S_OK)
		{
			throw std::runtime_error("Failed to get AppData path");
		}
		return std::filesystem::path(path) / PROJECT_NAME;
#elif defined(__APPLE__)
		const char *home = std::getenv("HOME");
		if (!home)
		{
			throw std::runtime_error("HOME environment variable not set");
		}
		return std::filesystem::path(home) / "Library" / "Application Support" / PROJECT_NAME;
#else
		// Linux / other Unix: XDG Base Directory specification
		const char *xdg = std::getenv("XDG_CONFIG_HOME");
		if (xdg && *xdg)
		{
			return std::filesystem::path(xdg) / PROJECT_NAME;
		}
		const char *home = std::getenv("HOME");
		if (!home)
		{
			throw std::runtime_error("HOME environment variable not set");
		}
		return std::filesystem::path(home) / ".config" / PROJECT_NAME;
#endif
	}
}

std::string Settings::get_filename_path(std::string fileName)
{
	auto basePath = get_base_config_dir();
	auto fullPath = basePath / fileName;

	std::error_code ec;
	std::filesystem::create_directories(fullPath.parent_path(), ec);
	if (ec)
	{
		throw std::runtime_error("Failed to create config directory " + fullPath.parent_path().string() + ": " + ec.message());
	}

	return fullPath.string();
}
