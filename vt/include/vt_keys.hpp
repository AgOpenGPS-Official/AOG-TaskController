/**
 * @brief Maps VT soft keys and buttons to actions for the main loop
 */
#pragma once

#include "isobus/isobus/isobus_virtual_terminal_client.hpp"

#include <cstdint>
#include <optional>

// The pool defines WorkingSet, so include it after the stack headers.
#include "AOG_TC.iop.h"

namespace vt_keys
{
	inline std::optional<std::uint16_t> button_action(const isobus::VirtualTerminalClient::VTKeyEvent &event)
	{
		if (isobus::VirtualTerminalClient::KeyActivationCode::ButtonUnlatchedOrReleased == event.keyEvent)
		{
			return event.objectID;
		}
		return std::nullopt;
	}

	inline std::optional<std::uint16_t> soft_key_action(const isobus::VirtualTerminalClient::VTKeyEvent &event)
	{
		// The VT's alarm ACK uses soft key 0 and can arrive with any activation code.
		if (0 == event.keyNumber)
		{
			return MaskAlarm;
		}
		return button_action(event);
	}
} // namespace vt_keys
