/**
 * @file developer_mode.hpp
 * @brief The VT's developer mode: a soft key held for HOLD_MS turns it on, and while it is on the user taps
 * section demand by hand.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

class DeveloperMode
{
public:
	static constexpr std::uint32_t HOLD_MS = 5000;
	static constexpr std::uint32_t HELD_REPEAT_TIMEOUT_MS = 300; ///< ISO 11783-6 H.2: a longer gap counts as released
	static constexpr std::int32_t MAX_AOG_SPEED_MM_PER_S = 278; ///< 1 km/h
	static constexpr std::uint32_t FEED_INTERVAL_MS = 100; ///< Well inside SectionDemand::TIMEOUT_MS
	static constexpr std::size_t SECTIONS = 64;

	enum class KeyActivation : std::uint8_t
	{
		Released = 0,
		Pressed = 1,
		StillHeld = 2,
		Aborted = 3
	}; ///< ISO 11783-6 key activation codes

	/// @returns true once per press, when the key has been held HOLD_MS
	bool settings_key(KeyActivation activation, std::uint32_t nowMs);
	void reset_key();
	/// @returns false, and stays off, while a connected AOG reports more than MAX_AOG_SPEED_MM_PER_S either way
	bool enter(bool aogConnected, std::int32_t aogSpeedMmPerS);
	void leave();
	bool is_on() const;
	/// @returns true while on and the speed AOG just sent is over MAX_AOG_SPEED_MM_PER_S either way
	bool should_leave(std::int32_t aogSpeedMmPerS) const;
	void toggle_section(std::uint8_t section); ///< 64 and above are ignored
	std::vector<bool> &demand(); ///< Non-const because MyTCServer::update_section_states takes a reference

private:
	bool pressed = false;
	bool stillHeldSeen = false;
	std::uint32_t pressedMs = 0;
	std::uint32_t lastMessageMs = 0;
	bool on = false;
	std::vector<bool> sections = std::vector<bool>(SECTIONS, false);
};
