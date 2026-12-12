#include "developer_mode.hpp"

namespace
{
	bool over_speed_limit(std::int32_t speedMmPerS)
	{
		return (speedMmPerS > DeveloperMode::MAX_AOG_SPEED_MM_PER_S) || (speedMmPerS < -DeveloperMode::MAX_AOG_SPEED_MM_PER_S);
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

bool DeveloperMode::enter(bool aogConnected, std::int32_t aogSpeedMmPerS)
{
	if (aogConnected && over_speed_limit(aogSpeedMmPerS))
	{
		return false;
	}
	on = true;
	return true;
}

void DeveloperMode::leave()
{
	on = false;
	sections.assign(SECTIONS, false);
}

bool DeveloperMode::is_on() const
{
	return on;
}

bool DeveloperMode::should_leave(std::int32_t aogSpeedMmPerS) const
{
	return on && over_speed_limit(aogSpeedMmPerS);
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
