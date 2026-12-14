/**
 * @brief Unit tests for isoxml_export: a device's DVC element and the whole TASKDATA.XML.
 */

#include "isoxml_export.hpp"

#include <gtest/gtest.h>

constexpr std::uint64_t SPRAYER_NAME = 0xA00C8400073FFFC7;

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
		store.tasks.push_back({ "North 40", false, { { "2026-12-10T08:10:00", "2026-12-10T12:04:23", { { 0, 1, 116, 123400 } } } } });
		store.tasks.push_back({ "South", true, {} });
		store.tasks.push_back({ "East", false, { { "2026-12-11T08:00:00", "", {} } } });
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

TEST_F(IsoxmlExportTest, DeviceComesFromItsPool)
{
	auto pool = make_pool();
	EXPECT_EQ(
	  "<DVC A=\"DVC-1\" B=\"Sprayer &amp; Co\" C=\"1.0\" D=\"A00C8400073FFFC7\" E=\"SN1\" F=\"31303054534554\" G=\"FF555500506E65\">\n"
	  "<DET A=\"DET-10000\" B=\"1\" C=\"1\" D=\"Device\" E=\"0\" F=\"0\"/>\n"
	  "<DET A=\"DET-10001\" B=\"2\" C=\"2\" D=\"Boom\" E=\"1\" F=\"1\">\n"
	  "<DOR A=\"1000\"/>\n"
	  "<DOR A=\"1001\"/>\n"
	  "</DET>\n"
	  "<DPD A=\"1000\" B=\"0074\" C=\"2\" D=\"16\" E=\"Area\" F=\"2000\"/>\n"
	  "<DPT A=\"1001\" B=\"0043\" C=\"24000\" D=\"Width\"/>\n"
	  "<DVP A=\"2000\" B=\"0\" C=\"0.00024710537\" D=\"2\" E=\"ac\"/>\n"
	  "</DVC>\n",
	  isoxml::device_xml(pool, SPRAYER_NAME, 1));
	EXPECT_EQ("31303054534554", isoxml::structure_label_hex(pool));
}

TEST_F(IsoxmlExportTest, UnavailableUnitsFitTheSchema)
{
	auto pool = make_pool();
	std::dynamic_pointer_cast<isobus::task_controller_object::DeviceObject>(pool.get_object_by_id(0))->set_localization_label({ 'd', 'e', 0x4F, 0x00, 0x00, 0xFF, 0xFF });
	EXPECT_NE(std::string::npos, isoxml::device_xml(pool, SPRAYER_NAME, 1).find(" G=\"FFFE00004F6564\""));
}

TEST_F(IsoxmlExportTest, ExtendedLabelIsOnlyInTheFullLabel)
{
	auto pool = make_pool();
	std::dynamic_pointer_cast<isobus::task_controller_object::DeviceObject>(pool.get_object_by_id(0))->set_extended_structure_label({ 'A', 'B' });
	EXPECT_EQ("424131303054534554", isoxml::structure_label_hex(pool));
	EXPECT_NE(std::string::npos, isoxml::device_xml(pool, SPRAYER_NAME, 1).find(" F=\"31303054534554\""));
}

TEST_F(IsoxmlExportTest, PoolWithoutDeviceGivesNothing)
{
	isobus::DeviceDescriptorObjectPool empty(3);
	EXPECT_EQ("", isoxml::device_xml(empty, SPRAYER_NAME, 1));
	EXPECT_EQ("", isoxml::structure_label_hex(empty));
}

TEST_F(IsoxmlExportTest, TasksHoldTheirPeriodsAndTotals)
{
	EXPECT_EQ(
	  "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
	  "<ISO11783_TaskData VersionMajor=\"3\" VersionMinor=\"3\" ManagementSoftwareManufacturer=\"AgOpenGPS\" ManagementSoftwareVersion=\"1.2.3\" TaskControllerManufacturer=\"AgOpenGPS\" TaskControllerVersion=\"1.2.3\" DataTransferOrigin=\"2\">\n"
	  "<DVC/>\n"
	  "<TSK A=\"TSK-1\" B=\"North 40\" G=\"3\">\n"
	  "<TIM A=\"2026-12-10T08:10:00\" B=\"2026-12-10T12:04:23\" D=\"4\">\n"
	  "<DLV A=\"0074\" B=\"123400\" C=\"DET-10001\"/>\n"
	  "</TIM>\n"
	  "</TSK>\n"
	  "<TSK A=\"TSK-2\" B=\"South\" G=\"4\">\n"
	  "</TSK>\n"
	  "<TSK A=\"TSK-3\" B=\"East\" G=\"2\">\n"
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
