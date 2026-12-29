#include "developer_mode.hpp"

namespace
{
	constexpr std::uint16_t MAX_VALID_SPEED_MM_PER_S = 0xFAFF; ///< Above it: not a speed

	bool over_speed_limit(std::int32_t speedMmPerS)
	{
		return (speedMmPerS > DeveloperMode::MAX_SPEED_MM_PER_S) || (speedMmPerS < -DeveloperMode::MAX_SPEED_MM_PER_S);
	}
}

bool DeveloperMode::settings_key(KeyActivation activation, std::uint32_t nowMs)
{
	switch (activation)
	{
		case KeyActivation::Pressed:
		{
			pressed = true;
			stillHeldSeen = false;
			pressedMs = nowMs;
			lastMessageMs = nowMs;
			return false;
		}

		case KeyActivation::StillHeld:
		{
			if (!pressed)
			{
				return false;
			}
			if ((nowMs - lastMessageMs) > HELD_REPEAT_TIMEOUT_MS)
			{
				pressed = false;
				return false;
			}
			lastMessageMs = nowMs;
			stillHeldSeen = true;
			if ((nowMs - pressedMs) >= HOLD_MS)
			{
				pressed = false;
				return true;
			}
			return false;
		}

		case KeyActivation::Released:
		{
			const bool held = pressed && !stillHeldSeen && ((nowMs - pressedMs) >= HOLD_MS);
			pressed = false;
			return held;
		}

		case KeyActivation::Aborted:
		default:
		{
			pressed = false;
			return false;
		}
	}
}

void DeveloperMode::reset_key()
{
	pressed = false;
}

bool DeveloperMode::enter(bool aogConnected, std::int32_t aogSpeedMmPerS, std::uint32_t nowMs)
{
	if ((aogConnected && over_speed_limit(aogSpeedMmPerS)) || (0 != tractorSpeedMmPerS))
	{
		return false;
	}
	on = true;
	pressed_on_vt(nowMs);
	return true;
}

void DeveloperMode::leave()
{
	on = false;
	reset_key();
	sections.assign(SECTIONS, false);
}

bool DeveloperMode::is_on() const
{
	return on;
}

bool DeveloperMode::should_leave(std::int32_t speedMmPerS) const
{
	return on && over_speed_limit(speedMmPerS);
}

void DeveloperMode::pressed_on_vt(std::uint32_t nowMs)
{
	lastVtPressMs = nowMs;
}

bool DeveloperMode::is_idle(std::uint32_t nowMs) const
{
	return on && ((nowMs - lastVtPressMs) >= IDLE_TIMEOUT_MS);
}

void DeveloperMode::set_tractor_speed(std::uint16_t speedMmPerS)
{
	if ((speedMmPerS > MAX_VALID_SPEED_MM_PER_S) || !over_speed_limit(speedMmPerS))
	{
		return;
	}
	// The wheel-based and ground-based messages are separate: a standstill from one must not wipe out the other's "moving"
	reportedTractorSpeedMmPerS = speedMmPerS;
}

void DeveloperMode::update_tractor_speed(std::uint32_t nowMs)
{
	const std::int32_t reported = reportedTractorSpeedMmPerS.exchange(0);
	if (0 != reported)
	{
		tractorSpeedMmPerS = reported;
		tractorSpeedMs = nowMs;
	}
	else if ((nowMs - tractorSpeedMs) > TRACTOR_SPEED_TIMEOUT_MS)
	{
		tractorSpeedMmPerS = 0;
	}
}

std::int32_t DeveloperMode::tractor_speed() const
{
	return tractorSpeedMmPerS;
}

void DeveloperMode::toggle_section(std::uint8_t section)
{
	if (section < SECTIONS)
	{
		sections[section] = !sections[section];
	}
}

std::vector<bool> &DeveloperMode::demand()
{
	return sections;
}
