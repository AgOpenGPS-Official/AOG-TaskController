/**
 * @author Daan Steenbergen
 * @brief An interface to store/load AOG-TC settings to/from a file
 * @version 0.1
 * @date 2025-1-14
 *
 * @copyright 2025 Daan Steenbergen
 */

#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

/// @brief How a setting is edited in the generic settings editor
enum class SettingKind
{
	Boolean, ///< On/off; read and written as 0/1 with get_number/set_number
	Number, ///< Whole number within [minimum, maximum]
	Text ///< Free text, checked by the setting itself
};

/// @brief One editable key of settings.json, as listed by the VT settings editor
struct SettingDescription
{
	std::string key; ///< The key in settings.json
	SettingKind kind;
	std::int64_t minimum = 0; ///< Number only
	std::int64_t maximum = 1; ///< Number only
	std::string effect; ///< When a change takes effect, e.g. "Applies after a restart"
};

/// @brief The result of setting a value through the generic editor
enum class SettingWrite
{
	Saved,
	Invalid, ///< Out of range or not a valid value; nothing changed
	NotSaved, ///< The file could not be written; the old value is kept
	UnknownKey
};

/// @brief A class to store/load AOG-TC settings to/from a file
class Settings
{
public:
	/// @brief Every key the generic settings editor can change, in display order.
	/// A new setting needs one entry in the table in settings.cpp to show up here.
	static const std::vector<SettingDescription> &editable_settings();

	/// @brief Current value of a Boolean (0/1) or Number setting, nullopt for an unknown key or a Text setting
	std::optional<std::int64_t> get_number(const std::string &key) const;

	/// @brief Current value of any setting as text ("on"/"off" for a Boolean), nullopt for an unknown key
	std::optional<std::string> get_text(const std::string &key) const;

	/// @brief Set a Boolean (0/1) or Number setting and save the file
	SettingWrite set_number(const std::string &key, std::int64_t value);

	/// @brief Set a Text setting and save the file
	SettingWrite set_text(const std::string &key, const std::string &value);

	/**
     * @brief (re)load the settings from specified file
     * @return True if the settings were loaded successfully, false otherwise
     */
	bool load();

	/**
     * @brief Save the settings to specified file
     * @return True if the settings were saved successfully, false otherwise
     */
	bool save() const;

	/**
	 * @brief Get the configured subnet
	 * @return The configured subnet (by value; the copy is made under the lock)
	 */
	std::array<std::uint8_t, 3> get_subnet() const;

	/**
	 * @brief Get the configured subnet as a string
	 * @return The configured subnet as a string
	 */
	std::string get_subnet_string() const;

	/**
	 * @brief Set the configured subnet
	 * @param subnet The subnet to set
	 * @param save Whether or not to save the settings to file
	 * @return True if the subnet was set successfully, false otherwise
	 */
	bool set_subnet(std::array<std::uint8_t, 3> subnet, bool save = true);

	/**
	 * @brief Check if Tractor ECU is enabled
	 * @return True if TECU is enabled, false otherwise
	 */
	bool is_tecu_enabled() const;

	/**
	 * @brief Set the Tractor ECU enabled state
	 * @param enabled Whether to enable the Tractor ECU
	 * @param save Whether or not to save the settings to file
	 * @return True if the setting was set successfully, false otherwise
	 */
	bool set_tecu_enabled(bool enabled, bool save = true);

	/// @brief Check whether cyclic NMEA messages are transmitted.
	bool is_nmea_send_enabled() const;

	/// @brief Enable or disable cyclic NMEA message transmission.
	bool set_nmea_send_enabled(bool enabled, bool save = true);

	/**
	 * @brief Check if AOG heartbeat is enabled
	 * @return True if heartbeat is enabled, false otherwise
	 */
	bool is_aog_heartbeat_enabled() const;

	/**
	 * @brief Set the AOG heartbeat enabled state
	 * @param enabled Whether to enable the AOG heartbeat
	 * @param save Whether or not to save the settings to file
	 * @return True if the setting was set successfully, false otherwise
	 */
	bool set_aog_heartbeat_enabled(bool enabled, bool save = true);

	/**
	 * @brief Check if the Virtual Terminal client UI is enabled
	 * @return True if the VT UI is enabled, false otherwise
	 */
	bool is_vt_enabled() const;

	/**
	 * @brief Set the Virtual Terminal client UI enabled state
	 * @param enabled Whether to enable the VT UI
	 * @param save Whether or not to save the settings to file
	 * @return True if the setting was set successfully, false otherwise
	 */
	bool set_vt_enabled(bool enabled, bool save = true);

	/// @brief Check whether section control is switched on automatically when an implement connects.
	bool is_section_control_on_connect() const;

	/// @brief Set whether section control is switched on automatically when an implement connects.
	bool set_section_control_on_connect(bool enabled, bool save = true);

	/// @brief Check whether TC-GEO (without position-based control: the TC sends the rate setpoints) is announced.
	/// Some implements only accept rates from a TC that announces it. Read at start.
	bool is_announce_tc_geo() const;

	/// @brief Set whether TC-GEO is announced. Takes effect after restart.
	bool set_announce_tc_geo(bool enabled, bool save = true);

	/// @brief Check whether section control is switched on when AOG opens a field, as if AOG's SC button was pressed.
	bool is_section_control_on_field_open() const;

	/// @brief Set whether section control is switched on when AOG opens a field.
	bool set_section_control_on_field_open(bool enabled, bool save = true);

	/**
	 * @brief Get the configured TC version
	 * @return The configured version (0-4, default 3)
	 */
	std::uint8_t get_tc_version() const;

	/**
	 * @brief Set the TC version
	 * @param version The version to set (0=DIS, 1=FDIS.1, 2=FirstEdition, 3=SecondEditionDraft, 4=SecondPublishedEdition)
	 * @param save Whether or not to save the settings to file
	 * @return True if the version was set successfully, false otherwise
	 */
	bool set_tc_version(std::uint8_t version, bool save = true);

	/**
	 * @brief Get the configured language code
	 * @return The language code (default "en")
	 */
	std::string get_language_code() const;

	/**
	 * @brief Set the language code
	 * @param code The language code
	 * @param save Whether or not to save the settings to file
	 * @return True if the setting was set successfully, false otherwise
	 */
	bool set_language_code(std::string code, bool save = true);

	/**
	 * @brief Get the configured country code
	 * @return The country code (default "US")
	 */
	std::string get_country_code() const;

	/**
	 * @brief Set the country code
	 * @param code The country code
	 * @param save Whether or not to save the settings to file
	 * @return True if the setting was set successfully, false otherwise
	 */
	bool set_country_code(std::string code, bool save = true);

	/**
	 * @brief Get the absolute path to the settings file
	 * @param filename The filename to get the path for
	 * @return The absolute path to the settings file
	 */
	static std::string get_filename_path(std::string);

private:
	bool set_boolean(bool &setting, bool enabled, bool save);

	// Serializes all access: VT config toggles are dispatched on AgIsoStack's
	// CAN update thread, while reads and subnet updates run on the main thread.
	// Recursive because the public setters call save(), and set_boolean() calls
	// save() as well, so a locked setter re-enters a locked save() on one thread.
	mutable std::recursive_mutex settingsMutex;

	constexpr static std::array<std::uint8_t, 3> DEFAULT_SUBNET = { 192, 168, 5 };
	constexpr static bool DEFAULT_TECU_ENABLED = true;
	constexpr static bool DEFAULT_NMEA_SEND_ENABLED = true;
	constexpr static bool DEFAULT_AOG_HEARTBEAT_ENABLED = true;
	constexpr static bool DEFAULT_VT_ENABLED = true;
	constexpr static bool DEFAULT_SECTION_CONTROL_ON_CONNECT = true;
	constexpr static bool DEFAULT_SECTION_CONTROL_ON_FIELD_OPEN = true;
	constexpr static bool DEFAULT_ANNOUNCE_TC_GEO = false;
	constexpr static std::uint8_t DEFAULT_TC_VERSION = 3; ///< SecondEditionDraft (V3 default for maximum implement compatibility)
	static const std::string DEFAULT_LANGUAGE_CODE;
	static const std::string DEFAULT_COUNTRY_CODE;
	std::array<std::uint8_t, 3> configuredSubnet = DEFAULT_SUBNET;
	bool tecuEnabled = DEFAULT_TECU_ENABLED;
	bool nmeaSendEnabled = DEFAULT_NMEA_SEND_ENABLED;
	bool aogHeartbeatEnabled = DEFAULT_AOG_HEARTBEAT_ENABLED;
	bool vtEnabled = DEFAULT_VT_ENABLED;
	bool sectionControlOnConnect = DEFAULT_SECTION_CONTROL_ON_CONNECT;
	bool sectionControlOnFieldOpen = DEFAULT_SECTION_CONTROL_ON_FIELD_OPEN;
	bool announceTcGeo = DEFAULT_ANNOUNCE_TC_GEO;
	std::uint8_t tcVersion = DEFAULT_TC_VERSION;
	std::string languageCode = DEFAULT_LANGUAGE_CODE;
	std::string countryCode = DEFAULT_COUNTRY_CODE;
};
