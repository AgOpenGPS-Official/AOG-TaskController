/**
 * @file developer_mode.hpp
 * @brief The VT's developer mode: a soft key held for HOLD_MS turns it on, and while it is on the user taps
 * section demand by hand.
 */
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

class DeveloperMode
{
public:
	static constexpr std::uint32_t HOLD_MS = 5000;
	static constexpr std::uint32_t HELD_REPEAT_TIMEOUT_MS = 300; ///< ISO 11783-6 H.2: a longer gap counts as released
	static constexpr std::int32_t MAX_SPEED_MM_PER_S = 278; ///< 1 km/h
	static constexpr std::uint32_t TRACTOR_SPEED_TIMEOUT_MS = 1000; ///< Tractor speed messages come every 100 ms
	static constexpr std::uint32_t IDLE_TIMEOUT_MS = 600000; ///< 10 min without a VT press turns it off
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
	/// @returns false, and stays off, while a connected AOG or a Tractor ECU reports more than MAX_SPEED_MM_PER_S
	/// either way. On success it counts as a VT press.
	bool enter(bool aogConnected, std::int32_t aogSpeedMmPerS, std::uint32_t nowMs);
	void leave(); ///< Also drops a hold in progress, so it can't turn it on again
	bool is_on() const;
	/// @returns true while on and the speed just given is over MAX_SPEED_MM_PER_S either way
	bool should_leave(std::int32_t speedMmPerS) const;
	/// @brief Restarts the idle time
	void pressed_on_vt(std::uint32_t nowMs);
	/// @returns true while on and no VT press for IDLE_TIMEOUT_MS
	bool is_idle(std::uint32_t nowMs) const;
	/// @brief Called on the stack's thread with the speed of a Tractor ECU's message; only speeds over the limit are kept
	void set_tractor_speed(std::uint16_t speedMmPerS);
	/// @brief Takes the speed set_tractor_speed kept. Call it every loop, also while off, so an old speed never counts as new
	void update_tractor_speed(std::uint32_t nowMs);
	/// @returns the last speed taken, or 0 once it is older than TRACTOR_SPEED_TIMEOUT_MS
	std::int32_t tractor_speed() const;
	void toggle_section(std::uint8_t section); ///< 64 and above are ignored
	std::vector<bool> &demand(); ///< Non-const because MyTCServer::update_section_states takes a reference

private:
	bool pressed = false;
	bool stillHeldSeen = false;
	std::uint32_t pressedMs = 0;
	std::uint32_t lastMessageMs = 0;
	bool on = false;
	std::uint32_t lastVtPressMs = 0;
	std::atomic<std::int32_t> reportedTractorSpeedMmPerS{ 0 }; ///< Written on the stack's thread, taken on main
	std::int32_t tractorSpeedMmPerS = 0;
	std::uint32_t tractorSpeedMs = 0;
	std::vector<bool> sections = std::vector<bool>(SECTIONS, false);
};
