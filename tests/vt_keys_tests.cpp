/**
 * @brief VT key events that queue actions for the main loop
 */
#include "vt_keys.hpp"

#include <gtest/gtest.h>

using Activation = isobus::VirtualTerminalClient::KeyActivationCode;
using KeyEvent = isobus::VirtualTerminalClient::VTKeyEvent;

TEST(VtKeys, AlarmAckUsesSoftKeyZeroForEveryActivation)
{
	for (const auto activation : { Activation::ButtonUnlatchedOrReleased, Activation::ButtonPressedOrLatched, Activation::ButtonStillHeld, Activation::ButtonPressAborted })
	{
		const KeyEvent ack{ nullptr, isobus::NULL_OBJECT_ID, MaskAlarm, 0, activation };
		EXPECT_EQ(MaskAlarm, vt_keys::soft_key_action(ack)) << "activation " << static_cast<int>(activation);
	}
}

TEST(VtKeys, NormalSoftKeysAndTapButtonZeroActOnlyOnRelease)
{
	KeyEvent key{ nullptr, KeyHome, MaskHome, 1, Activation::ButtonPressedOrLatched };
	KeyEvent tap{ nullptr, TapButton0, MaskHome, 0, Activation::ButtonPressedOrLatched };
	EXPECT_FALSE(vt_keys::soft_key_action(key));
	EXPECT_FALSE(vt_keys::button_action(tap));

	key.keyEvent = Activation::ButtonUnlatchedOrReleased;
	tap.keyEvent = Activation::ButtonUnlatchedOrReleased;
	EXPECT_EQ(KeyHome, vt_keys::soft_key_action(key));
	EXPECT_EQ(TapButton0, vt_keys::button_action(tap));
}
