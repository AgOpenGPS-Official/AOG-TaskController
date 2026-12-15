/**
 * @author Daan Steenbergen
 * @brief An interface to store/load AOG-TC settings to/from a file
 * @version 0.1
 * @date 2025-1-14
 *
 * @copyright 2025 Daan Steenbergen
 */
#include "settings.hpp"
#include "logging_utils.hpp"

#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>

#if defined(_WIN32)
#include <ShlObj_core.h>
#include <Windows.h>
#endif

using json = nlohmann::json;

const std::string Settings::DEFAULT_LANGUAGE_CODE = "en";
const std::string Settings::DEFAULT_COUNTRY_CODE = "US";

bool Settings::load()
{
	std::scoped_lock lock(settingsMutex);
	std::ifstream file(get_filename_path("settings.json"));
	if (!file.is_open())
	{
		return false;
	}

	json data;
	file >> data;

	if (data.contains("subnet"))
	{
		try
		{
			auto subnetData = data["subnet"].get<std::array<int, 3>>(); // Directly get the array
			std::copy(subnetData.begin(), subnetData.end(), configuredSubnet.begin());
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing 'subnet': " << e.what() << std::endl;
			configuredSubnet = DEFAULT_SUBNET; // Fallback to default
		}
	}
	else
	{
		configuredSubnet = DEFAULT_SUBNET; // Key not found, use default
	}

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

	if (data.contains("languageCode"))
	{
		try
		{
			languageCode = data["languageCode"].get<std::string>();
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing 'languageCode': " << e.what() << std::endl;
			languageCode = DEFAULT_LANGUAGE_CODE;
		}
	}
	else
	{
		languageCode = DEFAULT_LANGUAGE_CODE;
	}

	if (data.contains("countryCode"))
	{
		try
		{
			countryCode = data["countryCode"].get<std::string>();
		}
		catch (const nlohmann::json::exception &e)
		{
			std::cout << "[" << get_timestamp() << "] Error parsing 'countryCode': " << e.what() << std::endl;
			countryCode = DEFAULT_COUNTRY_CODE;
		}
	}
	else
	{
		countryCode = DEFAULT_COUNTRY_CODE;
	}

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
	data["languageCode"] = languageCode;
	data["countryCode"] = countryCode;

	const std::filesystem::path settingsPath(get_filename_path("settings.json"));
	std::filesystem::path temporaryPath = settingsPath;
	temporaryPath += ".tmp";

	std::ofstream file(temporaryPath, std::ios::out | std::ios::trunc);
	if (!file.is_open())
	{
		return false;
	}

	file << data.dump(4); // Pretty print
	file.flush();
	const bool writeSucceeded = file.good();
	file.close();
	if (!writeSucceeded || file.fail())
	{
		std::error_code cleanupError;
		std::filesystem::remove(temporaryPath, cleanupError);
		return false;
	}

#if defined(_WIN32)
	if (!MoveFileExW(
	      temporaryPath.c_str(),
	      settingsPath.c_str(),
	      MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
	{
		std::error_code cleanupError;
		std::filesystem::remove(temporaryPath, cleanupError);
		return false;
	}
#else
	std::error_code renameError;
	std::filesystem::rename(temporaryPath, settingsPath, renameError);
	if (renameError)
	{
		std::error_code cleanupError;
		std::filesystem::remove(temporaryPath, cleanupError);
		return false;
	}
#endif

	return true;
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

namespace
{
	std::filesystem::path get_base_config_dir()
	{
#if defined(_WIN32)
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

namespace
{
	// One row per settings.json key the VT settings editor can change. A new setting needs only a row here.
	struct EditableSetting
	{
		SettingDescription description;
		std::function<std::int64_t(const Settings &)> getNumber; ///< Boolean and Number rows
		std::function<bool(Settings &, std::int64_t)> setNumber; ///< Saves; false if the file could not be written
		std::function<std::string(const Settings &)> getText; ///< Text rows
		std::function<std::optional<bool>(Settings &, const std::string &)> setText; ///< nullopt: invalid value, else saved
	};

	constexpr const char *RESTART = "Applies after a restart";
	constexpr const char *IMMEDIATELY = "Applies immediately";

	std::optional<std::array<std::uint8_t, 3>> parse_subnet(const std::string &text)
	{
		std::array<std::uint8_t, 3> subnet{};
		std::size_t position = 0;
		for (std::size_t i = 0; i < subnet.size(); ++i)
		{
			std::size_t end = position;
			while (end < text.size() && std::isdigit(static_cast<unsigned char>(text[end])) && end - position < 3)
			{
				++end;
			}
			if (end == position)
			{
				return std::nullopt;
			}
			const int part = std::stoi(text.substr(position, end - position));
			if (part > 255)
			{
				return std::nullopt;
			}
			subnet[i] = static_cast<std::uint8_t>(part);
			position = end;
			if (i + 1 < subnet.size())
			{
				if (position >= text.size() || '.' != text[position])
				{
					return std::nullopt;
				}
				++position;
			}
		}
		if (position != text.size())
		{
			return std::nullopt;
		}
		return subnet;
	}

	bool is_two_letter_code(const std::string &text)
	{
		return 2 == text.size() &&
		  std::isalpha(static_cast<unsigned char>(text[0])) &&
		  std::isalpha(static_cast<unsigned char>(text[1]));
	}

	EditableSetting boolean(const char *key, const char *effect, bool (Settings::*get)() const, bool (Settings::*set)(bool, bool))
	{
		EditableSetting row;
		row.description = { key, SettingKind::Boolean, 0, 1, effect };
		row.getNumber = [get](const Settings &s) { return (s.*get)() ? std::int64_t{ 1 } : std::int64_t{ 0 }; };
		row.setNumber = [set](Settings &s, std::int64_t value) { return (s.*set)(0 != value, true); };
		return row;
	}

	EditableSetting text(const char *key, const char *effect, std::function<std::string(const Settings &)> get, std::function<std::optional<bool>(Settings &, const std::string &)> set)
	{
		EditableSetting row;
		row.description = { key, SettingKind::Text, 0, 0, effect };
		row.getText = std::move(get);
		row.setText = std::move(set);
		return row;
	}

	const std::vector<EditableSetting> &editable_rows()
	{
		static const std::vector<EditableSetting> rows = [] {
			std::vector<EditableSetting> r;
			r.push_back(boolean("sectionControlOnConnect", "On next implement connect", &Settings::is_section_control_on_connect, &Settings::set_section_control_on_connect));
			r.push_back(boolean("sectionControlOnFieldOpen", "On next field open", &Settings::is_section_control_on_field_open, &Settings::set_section_control_on_field_open));
			r.push_back(boolean("tecuEnabled", RESTART, &Settings::is_tecu_enabled, &Settings::set_tecu_enabled));
			r.push_back(boolean("nmeaSendEnabled", IMMEDIATELY, &Settings::is_nmea_send_enabled, &Settings::set_nmea_send_enabled));
			r.push_back(boolean("aogHeartbeatEnabled", IMMEDIATELY, &Settings::is_aog_heartbeat_enabled, &Settings::set_aog_heartbeat_enabled));
			r.push_back(boolean("announceTcGeo", RESTART, &Settings::is_announce_tc_geo, &Settings::set_announce_tc_geo));

			EditableSetting version;
			version.description = { "tcVersion", SettingKind::Number, 0, 4, RESTART };
			version.getNumber = [](const Settings &s) { return static_cast<std::int64_t>(s.get_tc_version()); };
			version.setNumber = [](Settings &s, std::int64_t value) { return s.set_tc_version(static_cast<std::uint8_t>(value)); };
			r.push_back(version);

			r.push_back(text(
			  "subnet", IMMEDIATELY, [](const Settings &s) {
				  const auto subnet = s.get_subnet();
				  return std::to_string(subnet[0]) + '.' + std::to_string(subnet[1]) + '.' + std::to_string(subnet[2]);
			  },
			  [](Settings &s, const std::string &value) -> std::optional<bool> {
				  const auto subnet = parse_subnet(value);
				  if (!subnet)
				  {
					  return std::nullopt;
				  }
				  return s.set_subnet(*subnet);
			  }));
			r.push_back(text(
			  "languageCode", RESTART, [](const Settings &s) { return s.get_language_code(); },
			  [](Settings &s, const std::string &value) -> std::optional<bool> {
				  if (!is_two_letter_code(value))
				  {
					  return std::nullopt;
				  }
				  return s.set_language_code(value);
			  }));
			r.push_back(text(
			  "countryCode", RESTART, [](const Settings &s) { return s.get_country_code(); },
			  [](Settings &s, const std::string &value) -> std::optional<bool> {
				  if (!is_two_letter_code(value))
				  {
					  return std::nullopt;
				  }
				  return s.set_country_code(value);
			  }));
			// Turning the VT off can only be undone in settings.json, so it is last and says so
			r.push_back(boolean("vtEnabled", "Off: no VT after restart", &Settings::is_vt_enabled, &Settings::set_vt_enabled));
			return r;
		}();
		return rows;
	}

	const EditableSetting *find_row(const std::string &key)
	{
		for (const EditableSetting &row : editable_rows())
		{
			if (row.description.key == key)
			{
				return &row;
			}
		}
		return nullptr;
	}
} // namespace

const std::vector<SettingDescription> &Settings::editable_settings()
{
	static const std::vector<SettingDescription> descriptions = [] {
		std::vector<SettingDescription> d;
		for (const EditableSetting &row : editable_rows())
		{
			d.push_back(row.description);
		}
		return d;
	}();
	return descriptions;
}

std::optional<std::int64_t> Settings::get_number(const std::string &key) const
{
	const EditableSetting *row = find_row(key);
	if (!row || !row->getNumber)
	{
		return std::nullopt;
	}
	return row->getNumber(*this);
}

std::optional<std::string> Settings::get_text(const std::string &key) const
{
	const EditableSetting *row = find_row(key);
	if (!row)
	{
		return std::nullopt;
	}
	if (row->getText)
	{
		return row->getText(*this);
	}
	const std::int64_t value = row->getNumber(*this);
	if (SettingKind::Boolean == row->description.kind)
	{
		return std::string(value ? "on" : "off");
	}
	return std::to_string(value);
}

SettingWrite Settings::set_number(const std::string &key, std::int64_t value)
{
	const EditableSetting *row = find_row(key);
	if (!row)
	{
		return SettingWrite::UnknownKey;
	}
	if (!row->setNumber || value < row->description.minimum || value > row->description.maximum)
	{
		return SettingWrite::Invalid;
	}
	return row->setNumber(*this, value) ? SettingWrite::Saved : SettingWrite::NotSaved;
}

SettingWrite Settings::set_text(const std::string &key, const std::string &value)
{
	const EditableSetting *row = find_row(key);
	if (!row)
	{
		return SettingWrite::UnknownKey;
	}
	if (!row->setText)
	{
		return SettingWrite::Invalid;
	}
	const auto saved = row->setText(*this, value);
	if (!saved)
	{
		return SettingWrite::Invalid;
	}
	return *saved ? SettingWrite::Saved : SettingWrite::NotSaved;
}
