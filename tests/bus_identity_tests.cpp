/**
 * @brief Tests for the log of who the other Task Controllers and Tractor ECUs are: the answers' layouts, and the requests
 *        on a virtual CAN bus.
 */

#include "bus_identity.hpp"

#include "isobus/hardware_integration/can_hardware_interface.hpp"
#include "isobus/hardware_integration/virtual_can_plugin.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_diagnostic_protocol.hpp"
#include "isobus/isobus/isobus_functionalities.hpp"
#include "isobus/utility/system_timing.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <string>
#include <thread>

namespace
{
	std::vector<std::uint8_t> bytes(const std::string &text)
	{
		return { text.begin(), text.end() };
	}
} // namespace

TEST(DescribeFunctionalities, NamesGenerationsAndOptions)
{
	EXPECT_EQ("Minimum CF gen 1, TC-BAS server gen 1, TC-GEO server gen 1 (options 01), TC-SC server gen 1 (1 booms, 64 sections)",
	          describe_functionalities({ 0xFF, 4, 0, 1, 0, 7, 1, 0, 9, 1, 1, 0x01, 11, 1, 2, 1, 64 }));
	EXPECT_EQ("functionality 200 gen 3", describe_functionalities({ 0xFF, 1, 200, 3, 0, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ("none", describe_functionalities({ 0xFF, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
}

TEST(DescribeFunctionalities, CutOffAnswerIsShownRaw)
{
	EXPECT_EQ("not understood: FF 02 07 01 00", describe_functionalities({ 0xFF, 2, 7, 1, 0 }));
	EXPECT_EQ("not understood: FF 01 0B 01 02 01", describe_functionalities({ 0xFF, 1, 11, 1, 2, 1 })) << "an option byte is missing";
	EXPECT_EQ("not understood: ", describe_functionalities({}));
}

TEST(DescribeIdentification, Texts)
{
	EXPECT_EQ("code \"T7\", brand \"New Holland\", model \"T7.210\"", describe_product_identification(bytes("T7*New Holland*T7.210*")));
	EXPECT_EQ("code \"A\"", describe_product_identification({ 'A', '*', '*', '*', 0xFF, 0xFF, 0xFF, 0xFF })) << "padding is no field";
	EXPECT_EQ("empty", describe_product_identification({}));
	EXPECT_EQ("\"1.2.3\", \"boot 4\"", describe_software_identification(bytes("\x02"
	                                                                          "1.2.3*boot 4*")));
	EXPECT_EQ("part number \"P1\", serial number \"S2\", hardware ID \"H?\"", describe_ecu_identification(bytes("P1*S2****H\n*")));
}

TEST(DescribeCertification, Fields)
{
	// 2016, revision 5 (split over bytes 1 and 2), AEF laboratory, laboratory 300, reference 0x1234
	const std::uint8_t revision = 5;
	const std::uint16_t laboratory = 300;
	EXPECT_EQ("test protocol 2016, revision 5, AEF certified laboratory, laboratory 300, reference 4660",
	          describe_compliance_certification({ static_cast<std::uint8_t>(((revision & 3) << 6) | 16), static_cast<std::uint8_t>(((laboratory & 7) << 5) | (((revision >> 3) & 3) << 3) | (1 << 1) | ((revision >> 2) & 1)), static_cast<std::uint8_t>(laboratory >> 3), 0, 0, 0x80, 0x34, 0x12 }));
	EXPECT_EQ("not certified", describe_compliance_certification({ 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
	EXPECT_EQ("not understood: 01 02", describe_compliance_certification({ 1, 2 }));
}

TEST(DescribeTractorFacilities, ClassAndFacilities)
{
	EXPECT_EQ("class 1, ground speed, ground distance, ground direction (02 00 60 00 00 00 00 00)", describe_tractor_facilities({ 0x02, 0, 0x60, 0, 0, 0, 0, 0 }));
	EXPECT_EQ("not understood: 02", describe_tractor_facilities({ 0x02 }));
}

namespace
{
	class FakeClock : public isobus::TimeSource
	{
	public:
		std::atomic<std::uint64_t> us{ 1000000 };

		std::uint32_t get_current_time_ms() const override
		{
			return static_cast<std::uint32_t>(us / 1000);
		}

		std::uint64_t get_current_time_us() const override
		{
			return us;
		}
	};
	FakeClock fakeClock;

	isobus::NAME make_name(std::uint8_t function, std::uint8_t functionInstance, std::uint16_t manufacturer, std::uint32_t identity)
	{
		isobus::NAME name(0);
		name.set_arbitrary_address_capable(true);
		name.set_industry_group(2);
		name.set_function_code(function);
		name.set_function_instance(functionInstance);
		name.set_manufacturer_code(manufacturer);
		name.set_identity_number(identity);
		return name;
	}
} // namespace

// Our TC on channel 0, the tractor's control functions on channel 1.
class BusIdentity : public testing::Test
{
protected:
	void SetUp() override
	{
		isobus::SystemTiming::override_time_source(&fakeClock);
		isobus::CANHardwareInterface::set_number_of_can_channels(2);
		isobus::CANHardwareInterface::assign_can_channel_frame_handler(0, std::make_shared<isobus::VirtualCANPlugin>("bus_identity"));
		isobus::CANHardwareInterface::assign_can_channel_frame_handler(1, std::make_shared<isobus::VirtualCANPlugin>("bus_identity"));
		isobus::CANHardwareInterface::start(false);
		ours = claim(make_name(130, 0, 1407, 20), 0, 247);
		logger = std::make_unique<BusIdentityLogger>(ours, [this](const std::string &line) { lines.push_back(line); });
	}

	void TearDown() override
	{
		logger.reset();
		for (const auto &controlFunction : claimed)
		{
			isobus::CANNetworkManager::CANNetwork.deactivate_control_function(controlFunction);
		}
		isobus::CANHardwareInterface::stop();
	}

	void pump(std::uint32_t ms)
	{
		for (std::uint32_t i = 0; i < ms / 10; i++)
		{
			fakeClock.us += 10000;
			isobus::CANHardwareInterface::update();
			if (logger)
			{
				logger->update();
			}
			if (functionalities)
			{
				functionalities->update();
			}
			if (diagnostics)
			{
				diagnostics->update();
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
	}

	std::shared_ptr<isobus::InternalControlFunction> claim(isobus::NAME name, std::uint8_t channel, std::uint8_t address)
	{
		auto controlFunction = isobus::CANNetworkManager::CANNetwork.create_internal_control_function(name, channel, address);
		claimed.push_back(controlFunction);
		for (int i = 0; (i < 500) && !controlFunction->get_address_valid(); i++)
		{
			pump(10);
		}
		EXPECT_TRUE(controlFunction->get_address_valid());
		return controlFunction;
	}

	std::size_t count(const std::string &part) const
	{
		return static_cast<std::size_t>(std::count_if(lines.begin(), lines.end(), [&](const std::string &line) { return std::string::npos != line.find(part); }));
	}

	std::string all_lines() const
	{
		std::string text;
		for (const auto &line : lines)
		{
			text += line + "\n";
		}
		return text;
	}

	std::shared_ptr<isobus::InternalControlFunction> ours;
	std::vector<std::shared_ptr<isobus::InternalControlFunction>> claimed;
	std::unique_ptr<BusIdentityLogger> logger;
	std::unique_ptr<isobus::ControlFunctionFunctionalities> functionalities;
	std::unique_ptr<isobus::DiagnosticProtocol> diagnostics;
	std::vector<std::string> lines;
};

TEST_F(BusIdentity, LogsAnswersOnceIncludingMultiFrameOnes)
{
	const auto tractorTc = claim(make_name(130, 0, 94, 680742), 1, 200);
	functionalities = std::make_unique<isobus::ControlFunctionFunctionalities>(tractorTc);
	functionalities->set_functionality_is_supported(isobus::ControlFunctionFunctionalities::Functionalities::TaskControllerBasicServer, 1, true);
	diagnostics = std::make_unique<isobus::DiagnosticProtocol>(tractorTc);
	ASSERT_TRUE(diagnostics->initialize());
	diagnostics->set_product_identification_code("IV4");
	diagnostics->set_product_identification_brand("Test tractor brand");
	diagnostics->set_product_identification_model("Terminal");
	diagnostics->set_software_id_field(0, "31.22.0.0");

	pump(40000);
	EXPECT_EQ(1u, count("Task controller at address 200: function instance 0 (TC number 1), manufacturer 94, identity 680742")) << all_lines();
	EXPECT_EQ(1u, count("Task controller at address 200 answered:")) << all_lines();
	EXPECT_EQ(1u, count("Functionalities: Minimum CF gen 1, TC-BAS server gen 1")) << all_lines();
	EXPECT_EQ(1u, count("Product: code \"IV4\", brand \"Test tractor brand\", model \"Terminal\"")) << all_lines();
	EXPECT_EQ(1u, count("Software: \"31.22.0.0\"")) << all_lines();
	EXPECT_EQ(0u, count("Tractor facilities")) << "only a Tractor ECU is asked for those\n"
	                                           << all_lines();
	EXPECT_EQ(1u, count("Certification: not certified")) << all_lines();
	EXPECT_EQ(0u, count("address 247")) << "never our own TC\n"
	                                    << all_lines();
}

TEST_F(BusIdentity, RefusedRequestsAreNamed)
{
	claim(make_name(134, 0, 94, 1), 1, 240); // the stack NACKs what nothing in it answers
	pump(5000);
	EXPECT_EQ(1u, count("Tractor ECU at address 240 answered:")) << all_lines();
	EXPECT_EQ(1u, count("Tractor facilities: not supported (NACK)")) << all_lines();
}

TEST_F(BusIdentity, SilentDeviceIsGivenUp)
{
	// Only an address claim, nothing behind it
	const std::uint64_t name = make_name(130, 1, 94, 7).get_full_name();
	isobus::CANMessageFrame frame{};
	frame.channel = 1;
	frame.identifier = 0x18EEFF00 | 201;
	frame.isExtendedFrame = true;
	frame.dataLength = 8;
	for (std::size_t i = 0; i < 8; i++)
	{
		frame.data[i] = static_cast<std::uint8_t>(name >> (8 * i));
	}
	ASSERT_TRUE(isobus::CANHardwareInterface::transmit_can_frame(frame));

	pump(40000);
	EXPECT_EQ(1u, count("Task controller at address 201: function instance 1 (TC number 2)")) << all_lines();
	EXPECT_EQ(5u, count(": no answer")) << all_lines();
	EXPECT_EQ(1u, count("has sent no TC Status for 15 s")) << all_lines();
}

TEST_F(BusIdentity, SaysWhetherATcSendsItsStatus)
{
	const auto tractorTc = claim(make_name(130, 2, 94, 9), 1, 202);
	pump(20000);
	EXPECT_EQ(1u, count("Task controller number 3 of manufacturer 94 has sent no TC Status")) << all_lines();

	// It can still start later, e.g. once the operator turns it on
	const std::array<std::uint8_t, 8> status = { 0xFE, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0xFF };
	for (int i = 0; i < 2; i++)
	{
		ASSERT_TRUE(isobus::CANNetworkManager::CANNetwork.send_can_message(0xCB00, status.data(), 8, tractorTc));
		pump(2000);
	}
	EXPECT_EQ(1u, count("Task controller number 3 of manufacturer 94 sends TC Status")) << all_lines();
}

TEST_F(BusIdentity, OtherDevicesAreAskedOnlyWhenOpened)
{
	const auto device = claim(make_name(25, 0, 94, 11), 1, 150);
	diagnostics = std::make_unique<isobus::DiagnosticProtocol>(device);
	ASSERT_TRUE(diagnostics->initialize());
	diagnostics->set_product_identification_brand("Test brand");
	pump(5000);
	EXPECT_EQ(0u, count("address 150")) << all_lines();

	std::shared_ptr<isobus::ControlFunction> seen;
	for (const auto &controlFunction : isobus::CANNetworkManager::CANNetwork.get_control_functions(false))
	{
		if (controlFunction && 150 == controlFunction->get_address() && isobus::ControlFunction::Type::Internal != controlFunction->get_type())
		{
			seen = controlFunction;
		}
	}
	ASSERT_TRUE(seen);
	const isobus::NAME name = seen->get_NAME();
	ASSERT_EQ(5u, logger->answers(name).size()) << "tractor facilities are for Tractor ECUs only";
	EXPECT_EQ("not asked", logger->answers(name)[1].text);

	logger->ask(seen);
	EXPECT_EQ("asking...", logger->answers(name)[1].text);
	pump(15000);
	EXPECT_EQ("Product", logger->answers(name)[1].label);
	EXPECT_NE(std::string::npos, logger->answers(name)[1].text.find("Test brand")) << logger->answers(name)[1].text;
	EXPECT_EQ(1u, count("Device at address 150 answered:")) << all_lines();
	for (const auto &answer : logger->answers(name))
	{
		EXPECT_LE(answer.label.size(), 13u);
		EXPECT_NE("asking...", answer.text);
	}
}
