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
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string>

/// @brief A class to store/load AOG-TC settings to/from a file
class Settings
{
public:
	constexpr static std::uint8_t MAX_TECU_NUMBER = 32; ///< Same limit as MAX_TC_NUMBER
	constexpr static std::uint8_t TC_NUMBER_AUTOMATIC = 0; ///< Use the number of the last start, or the first one no other TC on the bus has
	constexpr static std::uint8_t MAX_TC_NUMBER = 32; ///< The NAME function instance has 5 bits (0-31)

	/**
     * @brief (re)load the settings from specified file
     * @return True if the settings were loaded successfully, false otherwise
     */
	bool load();

	/// @brief Loads the settings from this file. Never throws: when the file is not valid JSON, the settings keep
	/// their defaults and the file is renamed to <name>.<Unix time>.bad
	/// @returns true if the file was read
	bool load(const std::filesystem::path &path);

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
	 * @brief Get the configured TC number (ISO 11783-10: function instance + 1)
	 * @return The TC number (1-32, default 1), or 0 for automatic
	 */
	std::uint8_t get_tc_number() const;

	/// @brief Whether the TC number is picked at startup from the numbers free on the bus (tcNumber 0)
	bool is_tc_number_automatic() const;

	/**
	 * @brief Set the TC number. Takes effect after a restart, since it is part of the TC's NAME.
	 * @param number The TC number (1-32), or 0 for automatic; out of range sets the default
	 * @param save Whether or not to save the settings to file
	 * @return True if the setting was set successfully; false if saving failed, which keeps the old number
	 */
	bool set_tc_number(std::uint8_t number, bool save = true);

	/// @brief The Tractor ECU number (function instance + 1): 1 is the primary, 0 picks it automatically (default)
	std::uint8_t get_tecu_number() const;

	/**
	 * @brief Set the Tractor ECU number. Takes effect after a restart, since it is part of the TECU's NAME.
	 * @param number The number (1-32), or 0 for automatic
	 * @param save Whether or not to save the settings to file
	 * @return True if the setting was set; false if it is out of range or saving failed, which keeps the old number
	 */
	bool set_tecu_number(std::uint8_t number, bool save = true);

	/// @returns the number the automatic setting uses first at the next start, 0: none yet
	std::uint8_t get_last_automatic_tc_number() const;

	/// @returns false if saving failed; the number then holds until the program stops
	bool set_last_automatic_tc_number(std::uint8_t number);

	/// @returns the CAN address the TC last had with this TC number, to claim first at the next start
	std::optional<std::uint8_t> get_tc_address(std::uint8_t number) const;

	/// @returns false if saving failed; the address then holds until the program stops
	bool set_tc_address(std::uint8_t number, std::uint8_t address);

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
	 * @brief Get the configured language formats
	 * @return Bytes 3 to 6 of the Language Command (decimal symbol and time format, date format, units)
	 */
	std::array<std::uint8_t, 4> get_language_formats() const;

	/**
	 * @brief Set the language formats
	 * @param formats Bytes 3 to 6 of the Language Command (decimal symbol and time format, date format, units)
	 * @param save Whether or not to save the settings to file
	 * @return True if the setting was set successfully, false otherwise
	 */
	bool set_language_formats(std::array<std::uint8_t, 4> formats, bool save = true);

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
	constexpr static std::uint8_t DEFAULT_TC_NUMBER = 1; ///< TC #1 = function instance 0
	static const std::string DEFAULT_LANGUAGE_CODE;
	static const std::string DEFAULT_COUNTRY_CODE;
	constexpr static std::array<std::uint8_t, 4> DEFAULT_LANGUAGE_FORMATS = { 0x50, 3, 0, 0 }; ///< Decimal point, 12 h, mm/dd/yyyy, metric
	std::array<std::uint8_t, 3> configuredSubnet = DEFAULT_SUBNET;
	bool tecuEnabled = DEFAULT_TECU_ENABLED;
	bool nmeaSendEnabled = DEFAULT_NMEA_SEND_ENABLED;
	bool aogHeartbeatEnabled = DEFAULT_AOG_HEARTBEAT_ENABLED;
	bool vtEnabled = DEFAULT_VT_ENABLED;
	bool sectionControlOnConnect = DEFAULT_SECTION_CONTROL_ON_CONNECT;
	bool sectionControlOnFieldOpen = DEFAULT_SECTION_CONTROL_ON_FIELD_OPEN;
	bool announceTcGeo = DEFAULT_ANNOUNCE_TC_GEO;
	std::uint8_t tcVersion = DEFAULT_TC_VERSION;
	std::uint8_t tcNumber = DEFAULT_TC_NUMBER;
	std::uint8_t tecuNumber = 0; ///< 0 = automatic
	std::uint8_t lastAutomaticTcNumber = 0; ///< 0: none yet
	std::map<std::uint8_t, std::uint8_t> tcAddresses; ///< By TC number, as each number is a NAME of its own
	std::string languageCode = DEFAULT_LANGUAGE_CODE;
	std::string countryCode = DEFAULT_COUNTRY_CODE;
	std::array<std::uint8_t, 4> languageFormats = DEFAULT_LANGUAGE_FORMATS;
};
