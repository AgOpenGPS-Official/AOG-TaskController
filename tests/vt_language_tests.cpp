#include "vt_language.hpp"

#include "isobus/isobus/isobus_language_command_interface.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

class VtLanguage : public testing::Test
{
protected:
	/// @param bytes Byte 1 of the message first
	static std::uint64_t message_of(const std::array<std::uint8_t, 8> &bytes)
	{
		std::uint64_t message = 0;
		for (std::size_t i = 0; i < bytes.size(); i++)
		{
			message |= static_cast<std::uint64_t>(bytes[i]) << (8 * i);
		}
		return message;
	}

	const LanguageSetup current{ "en", "US", { 0x50, 3, 0, 0 } };
};

TEST_F(VtLanguage, CompleteMessageIsTaken)
{
	const auto setup = LanguageSetup::from_message(message_of({ 'd', 'e', 0x90, 4, 0xE4, 0x1B, 'A', 'T' }), current);
	EXPECT_EQ((LanguageSetup{ "de", "AT", { 0x90, 4, 0xE4, 0x1B } }), setup.value());
}

TEST_F(VtLanguage, MissingCountryAndLanguage)
{
	EXPECT_EQ("", LanguageSetup::from_message(message_of({ 'd', 'e', 0x90, 4, 0xE4, 0x1B, 0xFF, 0xFF }), current).value().country);

	const auto setup = LanguageSetup::from_message(message_of({ 0xFF, 0xFF, 0x90, 4, 0xE4, 0x1B, 'A', 'T' }), current);
	EXPECT_EQ((LanguageSetup{ "en", "AT", { 0x90, 4, 0xE4, 0x1B } }), setup.value());
}

TEST_F(VtLanguage, EmptyMessageIsNoSetup)
{
	EXPECT_EQ(std::nullopt, LanguageSetup::from_message(message_of({ 0, 0, 0, 0, 0, 0, 0, 0 }), current));
	EXPECT_EQ(std::nullopt, LanguageSetup::from_message(message_of({ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), current));
	EXPECT_TRUE(LanguageSetup::from_message(message_of({ 'd', 'e', 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }), current).has_value());
}

TEST_F(VtLanguage, ReservedBitsOfByte3AreDropped)
{
	const auto setup = LanguageSetup::from_message(message_of({ 'd', 'e', 0x9F, 4, 0xE4, 0x1B, 'A', 'T' }), current);
	EXPECT_EQ(0x90, setup.value().formats[0]);
}

TEST_F(VtLanguage, AppliedSetupIsWhatTheInterfaceSends)
{
	isobus::LanguageCommandInterface languageInterface(nullptr, true);
	LanguageSetup{ "de", "AT", { 0x90, 4, 0xE4, 0x1B } }.apply_to(languageInterface);

	const auto data = languageInterface.get_localization_raw_data();
	const std::array<std::uint8_t, 6> expected{ 'd', 'e', 0x90, 4, 0xE4, 0x1B };
	for (std::size_t i = 0; i < expected.size(); i++)
	{
		EXPECT_EQ(expected[i], data[i]) << "byte " << i + 1;
	}
	EXPECT_EQ("AT", languageInterface.get_country_code());
}
