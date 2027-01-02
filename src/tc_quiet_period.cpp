#include "tc_quiet_period.hpp"

#include "logging_utils.hpp"

void TcQuietPeriod::start(const std::string &reason, std::uint32_t nowMs)
{
	quietUntilMs = nowMs + DURATION_MS;
	log("TC") << "Holding TC Status for " << DURATION_MS << " ms (" << reason
	          << ") so connected implements drop their connection and reconnect" << std::endl;
}

bool TcQuietPeriod::end_if_over(std::uint32_t nowMs)
{
	// Signed difference so the comparison survives timestamp wrap-around
	if (!quietUntilMs || (static_cast<std::int32_t>(nowMs - *quietUntilMs) < 0))
	{
		return false;
	}
	quietUntilMs.reset();
	log("TC") << "Quiet period over, sending TC Status again" << std::endl;
	return true;
}

bool TcQuietPeriod::is_quiet() const
{
	return quietUntilMs.has_value();
}

TcQuietPeriod::Recovery TcQuietPeriod::recover(std::uint64_t name, const std::string &client, std::uint32_t nowMs)
{
	if (lastRecoveryMs && ((nowMs - *lastRecoveryMs) < RECOVERY_COOLDOWN_MS))
	{
		return Recovery::Wait; // Give the clients of the last quiet period time to reconnect
	}

	auto &attempts = recoveries[name];
	if (attempts > MAX_RECOVERIES)
	{
		return Recovery::Wait;
	}
	if (MAX_RECOVERIES == attempts)
	{
		attempts++; // Log once
		lastRecoveryMs = nowMs; // The next recovery's messages would replace the power-cycle alert in AgOpenGPS
		log("TC") << "Client " << client << " is still talking to us without being connected after "
		          << static_cast<int>(MAX_RECOVERIES)
		          << " quiet periods; giving up. Power-cycle the implement to reconnect it." << std::endl;
		return Recovery::GiveUp;
	}

	attempts++;
	lastRecoveryMs = nowMs;
	log("TC") << "Client " << client << " is talking to us as if connected, but it is not one of our clients "
	          << "(it missed a TC restart or timeout). Reconnecting it, attempt " << static_cast<int>(attempts)
	          << " of " << static_cast<int>(MAX_RECOVERIES) << "." << std::endl;
	return Recovery::Start;
}

bool TcQuietPeriod::has_recoveries() const
{
	return !recoveries.empty();
}

void TcQuietPeriod::reconnected(std::uint64_t name)
{
	recoveries.erase(name);
}
