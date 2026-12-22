/**
 * @brief Unit tests for isoxml_export: the whole TASKDATA.XML, and that it refers to the stack's DVC element.
 */

#include "isoxml_export.hpp"

#include <gtest/gtest.h>

constexpr std::uint64_t SPRAYER_NAME = 0xA00C8400073FFFC7;
constexpr std::uint64_t SPREADER_NAME = 0xA00C8400073FFFC8;

class IsoxmlExportTest : public testing::Test
{
protected:
	using Element = isobus::task_controller_object::DeviceElementObject;
	using ProcessData = isobus::task_controller_object::DeviceProcessDataObject;

	isobus::DeviceDescriptorObjectPool make_pool()
	{
		isobus::DeviceDescriptorObjectPool built(3);
		bool ok = built.add_device("Sprayer & Co", "1.0", "SN1", "TEST001", { 'e', 'n', 0x50, 0x00, 0x55, 0x55, 0xFF }, {}, SPRAYER_NAME);
		ok = ok && built.add_device_element("Device", 0, 0, Element::Type::Device, 1);
		ok = ok && built.add_device_element("Boom", 1, 1, Element::Type::Function, 2);
		ok = ok && built.add_device_process_data("Area", 116, 2000, static_cast<std::uint8_t>(ProcessData::PropertiesBit::Settable), static_cast<std::uint8_t>(ProcessData::AvailableTriggerMethods::Total), 1000);
		ok = ok && built.add_device_property("Width", 24000, 67, 0xFFFF, 1001);
		ok = ok && built.add_device_value_presentation("ac", 0, 0.00024710537f, 2, 2000);
		EXPECT_TRUE(ok) << "pool builds";
		auto boom = std::dynamic_pointer_cast<Element>(built.get_object_by_id(2));
		boom->add_reference_to_child_object(1000);
		boom->add_reference_to_child_object(1001);
		return built;
	}

	TaskStore make_store()
	{
		TaskStore store;
		store.devices.push_back({ SPRAYER_NAME, "31303054534554", "<DVC/>\n" });
		store.devices.push_back({ SPREADER_NAME, "31303054534554", "<DVC/>\n" });
		store.tasks.push_back({ "North 40", false, { { "2026-12-10T08:10:00", "2026-12-10T12:04:23", { { 0, 1, 116, 123400 }, { 1, 1, 117, 5600 } }, { { 0, "2026-12-10T08:10:00", "2026-12-10T12:04:23" }, { 1, "2026-12-10T08:10:00", "2026-12-10T09:30:00" }, { 1, "2026-12-10T10:00:00", "2026-12-10T12:04:23" } } } } });
		store.tasks.push_back({ "South", true, { { "2026-12-10T13:00:00", "2026-12-10T15:30:00", {} } } });
		store.tasks.push_back({ "East", false, { { "2026-12-11T08:00:00", "", {}, { { 0, "2026-12-11T08:00:00", "" } } } } });
		return store;
	}

	std::string field_attribute(const std::string &field)
	{
		TaskStore store;
		store.tasks.push_back({ field, false, {} });
		const std::string xml = isoxml::task_data_xml(store);
		const auto begin = xml.find("B=\"") + 3;
		return xml.substr(begin, xml.find('"', begin) - begin);
	}
};

TEST_F(IsoxmlExportTest, TotalsPointToTheElementsOfTheStacksDevice)
{
	auto pool = make_pool();
	std::string first;
	std::string second;
	ASSERT_TRUE(pool.generate_device_iso_xml(first, 1));
	ASSERT_TRUE(pool.generate_device_iso_xml(second, 2));
	EXPECT_NE(std::string::npos, first.find("<DET A=\"DET-10001\""));
	EXPECT_NE(std::string::npos, second.find("<DET A=\"DET-20001\""));

	TaskStore store = make_store();
	store.tasks[0].periods[0].values.push_back({ 1, 1, 116, 5 });
	const std::string xml = isoxml::task_data_xml(store);
	EXPECT_NE(std::string::npos, xml.find(" C=\"DET-10001\""));
	EXPECT_NE(std::string::npos, xml.find(" C=\"DET-20001\""));
}

TEST_F(IsoxmlExportTest, StructureLabelIsHexWithTheLastByteFirst)
{
	auto pool = make_pool();
	EXPECT_EQ("31303054534554", isoxml::structure_label_hex(pool));
}

TEST_F(IsoxmlExportTest, ExtendedLabelIsOnlyInTheFullLabel)
{
	auto pool = make_pool();
	std::dynamic_pointer_cast<isobus::task_controller_object::DeviceObject>(pool.get_object_by_id(0))->set_extended_structure_label({ 'A', 'B' });
	EXPECT_EQ("424131303054534554", isoxml::structure_label_hex(pool));
	std::string device;
	ASSERT_TRUE(pool.generate_device_iso_xml(device, 1));
	EXPECT_NE(std::string::npos, device.find(" F=\"31303054534554\""));
}

TEST_F(IsoxmlExportTest, PoolWithoutDeviceHasNoStructureLabel)
{
	isobus::DeviceDescriptorObjectPool empty(3);
	EXPECT_EQ("", isoxml::structure_label_hex(empty));
}

TEST_F(IsoxmlExportTest, TasksHoldTheirPeriodsAndTotals)
{
	EXPECT_EQ(
	  "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
	  "<ISO11783_TaskData VersionMajor=\"3\" VersionMinor=\"3\" ManagementSoftwareManufacturer=\"AgOpenGPS\" ManagementSoftwareVersion=\"1.2.3\" TaskControllerManufacturer=\"AgOpenGPS\" TaskControllerVersion=\"1.2.3\" DataTransferOrigin=\"2\">\n"
	  "<DVC/>\n"
	  "<DVC/>\n"
	  "<TSK A=\"TSK-1\" B=\"North 40\" G=\"3\">\n"
	  "<DAN A=\"A00C8400073FFFC7\" C=\"DVC-1\">\n"
	  "<ASP A=\"2026-12-10T08:10:00\" B=\"2026-12-10T12:04:23\" D=\"4\"/>\n"
	  "</DAN>\n"
	  "<DAN A=\"A00C8400073FFFC8\" C=\"DVC-2\">\n"
	  "<ASP A=\"2026-12-10T08:10:00\" B=\"2026-12-10T09:30:00\" D=\"4\"/>\n"
	  "</DAN>\n"
	  "<DAN A=\"A00C8400073FFFC8\" C=\"DVC-2\">\n"
	  "<ASP A=\"2026-12-10T10:00:00\" B=\"2026-12-10T12:04:23\" D=\"4\"/>\n"
	  "</DAN>\n"
	  "<TIM A=\"2026-12-10T08:10:00\" B=\"2026-12-10T12:04:23\" D=\"4\">\n"
	  "<DLV A=\"0074\" B=\"123400\" C=\"DET-10001\"/>\n"
	  "<DLV A=\"0075\" B=\"5600\" C=\"DET-20001\"/>\n"
	  "</TIM>\n"
	  "</TSK>\n"
	  "<TSK A=\"TSK-2\" B=\"South\" G=\"4\">\n"
	  "<TIM A=\"2026-12-10T13:00:00\" B=\"2026-12-10T15:30:00\" D=\"4\">\n"
	  "</TIM>\n"
	  "</TSK>\n"
	  "<TSK A=\"TSK-3\" B=\"East\" G=\"2\">\n"
	  "<DAN A=\"A00C8400073FFFC7\" C=\"DVC-1\">\n"
	  "<ASP A=\"2026-12-11T08:00:00\" D=\"4\"/>\n"
	  "</DAN>\n"
	  "<TIM A=\"2026-12-11T08:00:00\" D=\"4\">\n"
	  "</TIM>\n"
	  "</TSK>\n"
	  "</ISO11783_TaskData>\n",
	  isoxml::task_data_xml(make_store()));
}

TEST_F(IsoxmlExportTest, TextIsSafeForXml)
{
	EXPECT_EQ("a&lt;b&gt;&quot;c&apos;D?nger", field_attribute("a<b>\"c'\x01"
	                                                           "D\xFCnger"));

	EXPECT_EQ("Boom", field_attribute(std::string("Boom\0xyz", 8)));

	std::string umlauts;
	for (int i = 0; i < 40; i++)
	{
		umlauts += "\xC3\xBC";
	}
	std::string expected;
	for (int i = 0; i < 32; i++)
	{
		expected += "\xC3\xBC";
	}
	EXPECT_EQ(expected, field_attribute(umlauts));
}
