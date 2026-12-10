/**
 * @file tc_quiet_period.hpp
 * @brief Holds TC Status long enough that connected implements drop their connection and reconnect.
 */
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>

class TcQuietPeriod
{
public:
	/// Longer than the 6 s a client waits for TC Status before it drops the connection and starts over
	static constexpr std::uint32_t DURATION_MS = 6500;
	/// Minimum time between two quiet periods started for stale clients, so reconnecting clients get time to finish
	static constexpr std::uint32_t RECOVERY_COOLDOWN_MS = 30000;
	/// A client still stale after this many quiet periods does not reconnect this way; stop disturbing the others
	static constexpr std::uint8_t MAX_RECOVERIES = 3;

	enum class Recovery
	{
		Wait,
		Start,
		GiveUp
	};

	/// @param reason Logged, so the log shows why clients are about to reconnect
	void start(const std::string &reason, std::uint32_t nowMs);
	/// @returns true when the quiet period ended on this call
	bool end_if_over(std::uint32_t nowMs);
	bool is_quiet() const;

	/// @brief Decides what to do about a client that talks to us as if connected while it is not one of our clients
	/// @param client its address and NAME, for the log
	Recovery recover(std::uint64_t name, const std::string &client, std::uint32_t nowMs);
	bool has_recoveries() const;
	/// @brief A client that reconnected gets its full number of recoveries back for a later stale episode
	void reconnected(std::uint64_t name);

private:
	std::optional<std::uint32_t> quietUntilMs;
	std::optional<std::uint32_t> lastRecoveryMs;
	std::map<std::uint64_t, std::uint8_t> recoveries; ///< Quiet periods started per client NAME
};
