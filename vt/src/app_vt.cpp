/**
 * @brief The Virtual Terminal side of the main application class
 */
#include "app.hpp"
#include "device_details.hpp"

#include "AOG_TC_iop_data.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool_helpers.hpp"
#include "isobus/utility/iop_file_interface.hpp"
#include "isobus/utility/system_timing.hpp"

#include "task_controller.hpp"
#include "vt_keys.hpp"

#include "AOG_TC.iop.h"

#include "logging_utils.hpp"
#include "rate_page.hpp"
#include "task_list.hpp"
#include "task_page.hpp"

#include <algorithm>
#include <array>
#include <ctime>
#include <iterator>
#include <mutex>
#include <optional>

static_assert(TASK_TOTAL_NAME_LENGTH == TaskTotal0_LEN);
static_assert(TASK_FIELD_LENGTH == TaskField_LEN);
static_assert(TASK_LIST_NAME_LENGTH == TaskListName0_LEN);
static_assert(TASK_LIST_FIELD_LENGTH == TaskListField0_LEN);
static_assert(TASK_LIST_WORK_LENGTH == TaskListWork_LEN);
static_assert(TASK_LIST_ROWS == TaskListRow0_COUNT);
static_assert(BOOM_LABEL_LENGTH == BoomLabel0_LEN);

namespace
{
	using ClientMap = std::map<std::shared_ptr<isobus::ControlFunction>, ClientState>;

	constexpr std::uint8_t FILL_ATTRIBUTE = 7;
	constexpr std::uint8_t RECTANGLE_FILL_ATTRIBUTE = 5;
	// Must match the colour the pool gives the Working Set
	constexpr std::uint8_t WORKING_SET_COLOUR = 7;
	// Blue, not the header's navy: the dark green logo is hard to see on navy
	constexpr std::uint8_t DEVELOPER_TILE_COLOUR = 9;
	constexpr std::uint32_t VT_REFRESH_MS = 100;
	constexpr std::uint32_t BAR_REFRESH_MS = 200;
	constexpr std::uint8_t FONT_ATTRIBUTE = 4;
	constexpr std::uint8_t LINE_ATTRIBUTE = 1;
	constexpr std::uint32_t RATE_REFUSAL_MS = 5000;
	// The VT takes one command at a time, so for a moment after a change it still shows the rows from before
	constexpr std::uint32_t TASK_LIST_SETTLE_MS = 1000;
	constexpr const char *VT_VERSIONS[] = { "2", "3", "4", "5", "6" };
	constexpr std::uint16_t BOOM_CELLS_X = 46; ///< Where the cells start in BoomRows, right of the distances between the rows
	constexpr std::uint16_t BOOM_CELLS_WIDTH = 399;
	constexpr std::uint16_t BOOM_ROWS_HEIGHT = 96;

	std::string subnet_text(const std::array<std::uint8_t, 3> &subnet)
	{
		return std::to_string(subnet[0]) + "." + std::to_string(subnet[1]) + "." + std::to_string(subnet[2]);
	}

	/// @returns the implements with sections, in address order
	std::vector<ClientMap::iterator> implements_with_sections(ClientMap &clients)
	{
		std::vector<ClientMap::iterator> found;
		for (auto client = clients.begin(); client != clients.end(); ++client)
		{
			if (client->second.get_number_of_sections() > 0)
			{
				found.push_back(client);
			}
		}
		std::sort(found.begin(), found.end(), [](const auto &a, const auto &b) { return a->first->get_address() < b->first->get_address(); });
		return found;
	}

	std::vector<std::uint64_t> names_of(const std::vector<ClientMap::iterator> &implements)
	{
		std::vector<std::uint64_t> names;
		for (const auto &implement : implements)
		{
			names.push_back(implement->first->get_NAME().get_full_name());
		}
		return names;
	}

	/// @returns the implement the Sections page and Home show, see implement_to_show(); without any sections the first one
	ClientMap::iterator shown_implement(ClientMap &clients, std::uint64_t picked, std::uint64_t shown)
	{
		const auto withSections = implements_with_sections(clients);
		const auto names = names_of(withSections);
		return withSections.empty() ? clients.begin() : withSections[implement_page(names, implement_to_show(names, picked, shown))];
	}

	std::uint32_t sections_reported_on(const ClientState &implement)
	{
		std::uint32_t on = 0;
		for (std::uint8_t i = 0; i < implement.get_number_of_sections(); ++i)
		{
			on += (SectionState::ON == implement.get_section_actual_state(i)) ? 1 : 0;
		}
		return on;
	}

	std::shared_ptr<isobus::task_controller_object::DeviceElementObject> first_element(isobus::DeviceDescriptorObjectPool &pool, isobus::task_controller_object::DeviceElementObject::Type type)
	{
		for (std::uint16_t i = 0; i < pool.size(); ++i)
		{
			const auto element = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(pool.get_object_by_index(i));
			if (element && type == element->get_type())
			{
				return element;
			}
		}
		return nullptr;
	}

	std::shared_ptr<isobus::task_controller_object::DeviceElementObject> element_by_number(isobus::DeviceDescriptorObjectPool &pool, std::uint16_t elementNumber)
	{
		for (std::uint16_t i = 0; i < pool.size(); ++i)
		{
			const auto element = std::dynamic_pointer_cast<isobus::task_controller_object::DeviceElementObject>(pool.get_object_by_index(i));
			if (element && element->get_element_number() == elementNumber)
			{
				return element;
			}
		}
		return nullptr;
	}

	/// @returns an element's geometry value: its DDOP property, or else what it answered to the geometry request
	std::optional<std::int32_t> element_value(ClientState &implement, const std::shared_ptr<isobus::task_controller_object::DeviceElementObject> &element, isobus::DataDescriptionIndex ddi)
	{
		using namespace isobus::task_controller_object;
		if (!element)
		{
			return std::nullopt;
		}
		auto &pool = implement.get_pool();
		for (std::uint16_t child = 0; child < element->get_number_child_objects(); ++child)
		{
			const auto property = std::dynamic_pointer_cast<DevicePropertyObject>(pool.get_object_by_id(element->get_child_object_id(child)));
			if (property && static_cast<std::uint16_t>(ddi) == property->get_ddi())
			{
				return property->get_value();
			}
		}
		return implement.get_geometry_value(static_cast<std::uint16_t>(ddi), element->get_element_number());
	}

	/// @returns true when the element lists the DDI, as a property or as process data
	bool element_declares(isobus::DeviceDescriptorObjectPool &pool, const std::shared_ptr<isobus::task_controller_object::DeviceElementObject> &element, isobus::DataDescriptionIndex ddi)
	{
		using namespace isobus::task_controller_object;
		for (std::uint16_t child = 0; element && child < element->get_number_child_objects(); ++child)
		{
			const auto object = pool.get_object_by_id(element->get_child_object_id(child));
			const auto property = std::dynamic_pointer_cast<DevicePropertyObject>(object);
			const auto processData = std::dynamic_pointer_cast<DeviceProcessDataObject>(object);
			if ((property && static_cast<std::uint16_t>(ddi) == property->get_ddi()) || (processData && static_cast<std::uint16_t>(ddi) == processData->get_ddi()))
			{
				return true;
			}
		}
		return false;
	}

	/// @returns a label for a device element: its designator; when that is empty, the designator of a Bin element under
	/// it (real DDOPs name the product on the Bin); else its parent's designator
	std::string element_label(isobus::DeviceDescriptorObjectPool &pool, const std::shared_ptr<isobus::task_controller_object::DeviceElementObject> &element)
	{
		using namespace isobus::task_controller_object;
		if (!element)
		{
			return "";
		}
		if (!element->get_designator().empty())
		{
			return element->get_designator();
		}
		for (std::uint16_t i = 0; i < pool.size(); ++i)
		{
			const auto child = std::dynamic_pointer_cast<DeviceElementObject>(pool.get_object_by_index(i));
			if (child && DeviceElementObject::Type::Bin == child->get_type() && child->get_parent_object() == element->get_object_id() && !child->get_designator().empty())
			{
				return child->get_designator();
			}
		}
		const auto parent = std::dynamic_pointer_cast<DeviceElementObject>(pool.get_object_by_id(element->get_parent_object()));
		return parent ? parent->get_designator() : "";
	}

	/// @returns one boom per element that sections hang on, front to back when every boom has its place
	std::vector<BoomInput> boom_inputs(ClientState &implement)
	{
		using isobus::task_controller_object::DeviceElementObject;
		auto &pool = implement.get_pool();
		std::vector<BoomInput> booms;
		std::vector<std::uint16_t> owners;
		const auto count = static_cast<std::uint8_t>((std::min)(implement.get_number_of_sections(), MAX_UI_SECTIONS));
		for (std::uint8_t i = 0; i < count; ++i)
		{
			const auto section = element_by_number(pool, implement.get_element_number_for_section(i));
			const auto owner = section ? std::dynamic_pointer_cast<DeviceElementObject>(pool.get_object_by_id(section->get_parent_object())) : nullptr;
			const std::uint16_t ownerNumber = owner ? owner->get_element_number() : 0xFFFF;
			auto found = std::find(owners.begin(), owners.end(), ownerNumber);
			if (found == owners.end())
			{
				owners.push_back(ownerNumber);
				BoomInput boom;
				boom.label = element_label(pool, owner);
				if (boom.label.empty())
				{
					boom.label = "Boom " + std::to_string(booms.size() + 1);
				}
				boom.xOffset_mm = element_value(implement, owner, isobus::DataDescriptionIndex::DeviceElementOffsetX);
				booms.push_back(boom);
				found = owners.end() - 1;
			}
			booms[static_cast<std::size_t>(found - owners.begin())].sections.push_back(i);
		}
		if (std::all_of(booms.begin(), booms.end(), [](const BoomInput &boom) { return boom.xOffset_mm.has_value(); }))
		{
			std::stable_sort(booms.begin(), booms.end(), [](const BoomInput &a, const BoomInput &b) { return *a.xOffset_mm > *b.xOffset_mm; });
		}
		return booms;
	}

	/// @returns each section's lateral offset and width, from the DDOP or the geometry answers
	std::vector<CellGeometry> section_geometry(ClientState &implement)
	{
		std::vector<CellGeometry> geometry;
		const auto count = static_cast<std::uint8_t>((std::min)(implement.get_number_of_sections(), MAX_UI_SECTIONS));
		for (std::uint8_t i = 0; i < count; ++i)
		{
			const auto section = element_by_number(implement.get_pool(), implement.get_element_number_for_section(i));
			CellGeometry cell;
			cell.yOffset_mm = element_value(implement, section, isobus::DataDescriptionIndex::DeviceElementOffsetY);
			if (const std::int32_t width = implement.get_section_width_mm(i); width > 0)
			{
				cell.width_mm = width;
			}
			geometry.push_back(cell);
		}
		return geometry;
	}

	std::uint16_t fill_for(UiColour colour)
	{
		switch (colour)
		{
			case UiColour::Green:
				return FillGreen;
			case UiColour::Red:
				return FillRed;
			case UiColour::Amber:
				return FillAmber;
			default:
				return FillGrey;
		}
	}

	const char *vt_version_text(const isobus::VirtualTerminalClient &vt)
	{
		const auto version = static_cast<std::size_t>(vt.get_connected_vt_version());
		return version < std::size(VT_VERSIONS) ? VT_VERSIONS[version] : "?";
	}

	constexpr std::uint16_t DEVICE_SEPARATOR_WIDTH = 448;

	std::uint16_t device_picture(DevicePicture picture)
	{
		switch (picture)
		{
			case DevicePicture::TaskController:
				return PicTaskController;
			case DevicePicture::Tractor:
				return PicTractor;
			case DevicePicture::Terminal:
				return PicTerminal;
			case DevicePicture::Seeder:
				return PicSeeder;
			case DevicePicture::Sprayer:
				return PicSprayer;
			case DevicePicture::Spreader:
				return PicSpreader;
			case DevicePicture::Cultivator:
				return PicCultivator;
			case DevicePicture::Implement:
				break;
		}
		return PicImplement;
	}

	std::string describe_vt(const isobus::VirtualTerminalClient &vt)
	{
		return "screen=" + std::to_string(vt.get_number_x_pixels()) + "x" + std::to_string(vt.get_number_y_pixels()) +
		  ", softkey=" + std::to_string(vt.get_softkey_x_axis_pixels()) + "x" + std::to_string(vt.get_softkey_y_axis_pixels()) +
		  ", virtual softkeys=" + std::to_string(vt.get_number_virtual_softkeys()) +
		  ", physical softkeys=" + std::to_string(vt.get_number_physical_softkeys());
	}
} // namespace

void Application::setup_vt_client()
{
	vtDataMask = MaskHome;
	vtObjectPool.assign(std::begin(AOG_TC_IOP_DATA), std::end(AOG_TC_IOP_DATA));
	log("VT") << "Loaded embedded object pool (" << vtObjectPool.size() << " bytes)" << std::endl;

	const isobus::NAMEFilter filterVirtualTerminal(isobus::NAME::NAMEParameters::FunctionCode, static_cast<std::uint8_t>(isobus::NAME::Function::VirtualTerminal));
	const auto partnerVT = isobus::CANNetworkManager::CANNetwork.create_partnered_control_function(0, { filterVirtualTerminal });

	vtClient = std::make_shared<isobus::VirtualTerminalClient>(partnerVT, tcCF);
	vtCommands = std::make_unique<VtCommandCache>(vtClient, WorkingSet);

	// Include the scaling contract in the VT cache key so terminals do not
	// reuse an unscaled pool stored by an older build with the same IOP bytes.
	auto poolVersionData = vtObjectPool;
	const std::string scalingCacheSalt =
	  "scaled:" + std::to_string(ISO_MASK_SIZE) + ":" + std::to_string(ISO_DESIGNATOR_HEIGHT) + ":v2";
	poolVersionData.insert(poolVersionData.end(), scalingCacheSalt.begin(), scalingCacheSalt.end());
	const std::string poolHash = isobus::IOPFileInterface::hash_object_pool_to_version(poolVersionData);
	vtClient->set_object_pool(0, vtObjectPool.data(), static_cast<std::uint32_t>(vtObjectPool.size()), poolHash);
	vtClient->set_object_pool_scaling(0, ISO_MASK_SIZE, ISO_DESIGNATOR_HEIGHT);

	vtClient->get_vt_soft_key_event_dispatcher().add_listener([this](const isobus::VirtualTerminalClient::VTKeyEvent &event) {
		queue_vt_soft_key(event);
	});
	vtClient->get_vt_button_event_dispatcher().add_listener([this](const isobus::VirtualTerminalClient::VTKeyEvent &event) {
		log("VT") << "Button event, key=" << static_cast<int>(event.keyNumber) << std::endl;
		if (const auto action = vt_keys::button_action(event))
		{
			const std::lock_guard<std::mutex> lock(vtEventsMutex);
			pendingVtKeys.push_back(*action);
		}
	});
	vtClient->get_vt_change_numeric_value_event_dispatcher().add_listener([this](const isobus::VirtualTerminalClient::VTChangeNumericValueEvent &event) {
		if (SetNmea == event.objectID || SetTecu == event.objectID || SetScOnConnect == event.objectID || SetScOnField == event.objectID || SetTcNumber == event.objectID || SetTecuNumber == event.objectID || TestSpeed == event.objectID)
		{
			const std::lock_guard<std::mutex> lock(vtEventsMutex);
			pendingVtValues[event.objectID] = event.value;
		}
	});

	log("VT") << "VT client created; waiting for a VT server on the bus." << std::endl;
}

void Application::queue_vt_soft_key(const isobus::VirtualTerminalClient::VTKeyEvent &event)
{
	const auto action = vt_keys::soft_key_action(event);
	const bool settingsKey = KeySettings == event.objectID;
	if (action || settingsKey)
	{
		const std::lock_guard<std::mutex> lock(vtEventsMutex);
		if (action)
		{
			pendingVtKeys.push_back(*action);
		}
		if (settingsKey)
		{
			pendingSettingsKey.push_back({ static_cast<DeveloperMode::KeyActivation>(event.keyEvent), isobus::SystemTiming::get_timestamp_ms() });
		}
	}
}

void Application::update_vt_client()
{
	if (!vtClientStarted)
	{
		try_start_vt_client();
		return;
	}

	vtClient->update();
	process_vt_events();

	if (!vtClient->get_is_connected())
	{
		handle_vt_disconnected();
		return;
	}

	const bool firstRun = !vtWasConnected;
	if (firstRun)
	{
		vtWasConnected = true;
		vtDisconnectedSinceMs = 0;
		vtConnectionWarningLogged = false;
		log_vt_capabilities();
		vtClient->send_enable_disable_object(
		  SetNmea,
		  nmea2000MessageInterface ? isobus::VirtualTerminalClient::EnableDisableObjectCommand::EnableObject : isobus::VirtualTerminalClient::EnableDisableObjectCommand::DisableObject);
	}

	if (firstRun || isobus::SystemTiming::time_expired_ms(lastVtStatusUpdateMs, VT_REFRESH_MS))
	{
		update_vt_pages(firstRun);
		lastVtStatusUpdateMs = isobus::SystemTiming::get_timestamp_ms();
	}
}

void Application::process_vt_events()
{
	std::vector<std::uint16_t> keys;
	std::vector<SettingsKeyEvent> settingsKeys;
	std::map<std::uint16_t, std::uint32_t> values;
	{
		const std::lock_guard<std::mutex> lock(vtEventsMutex);
		keys.swap(pendingVtKeys);
		settingsKeys.swap(pendingSettingsKey);
		values.swap(pendingVtValues);
	}
	if (!keys.empty() || !settingsKeys.empty() || !values.empty())
	{
		developerMode.pressed_on_vt(isobus::SystemTiming::get_timestamp_ms());
	}
	for (const auto &[objectID, value] : values)
	{
		handle_vt_numeric_value(objectID, value);
	}
	// Queued VT commands survive a reconnect, so a press from before a VT timeout would change the mask in the next session
	if (vtClient->get_is_connected())
	{
		for (const SettingsKeyEvent &e : settingsKeys)
		{
			if (!developerMode.settings_key(e.activation, e.ms))
			{
				continue;
			}
			if (developerMode.is_on())
			{
				leave_developer_mode("Settings held 5 s");
			}
			else
			{
				enter_developer_mode();
			}
		}
		for (const std::uint16_t key : keys)
		{
			handle_vt_soft_key(key);
		}
	}
}

void Application::handle_vt_soft_key(std::uint16_t objectID)
{
	if (KeySettings != objectID)
	{
		developerRefusal.clear();
	}
	switch (objectID)
	{
		case KeyHome:
			vtDataMask = MaskHome;
			break;
		case KeySections:
			// Pressed again on the Sections page, it turns to the next implement; Home shows the same one
			if (MaskSections == vtDataMask)
			{
				sectionsImplement = next_implement(sectionsPages, sectionsImplement);
				pickedImplement = sectionsImplement;
			}
			vtDataMask = MaskSections;
			break;
		case KeyDevices:
			// Pressed again on the Devices page, it turns to the next page
			if (MaskDeviceDetails != vtDataMask) // From the details it goes back to the page they were opened from
			{
				devicesPage = (MaskDevices == vtDataMask) ? devicesPage + 1 : 0;
			}
			vtDataMask = MaskDevices;
			break;
		case DetailsBack:
			vtDataMask = MaskDevices;
			break;
		case DetailsNext:
			++detailsPage;
			break;
		case KeyEvents:
			vtDataMask = MaskEvents;
			break;
		case KeySettings:
			vtDataMask = MaskSettings;
			break;
		case KeyRate:
			vtDataMask = MaskRate;
			break;
		case KeyTask:
			taskPage = 0;
			vtDataMask = MaskTask;
			break;
		case TaskFinish:
			toggle_shown_task_finished();
			break;
		case TaskImport:
			import_office_file();
			break;
		case TaskPrev:
			if (taskPage > 0)
			{
				--taskPage;
			}
			break;
		case TaskNext:
			++taskPage;
			break;
		case TaskListOpen:
			taskListPage = 0;
			vtDataMask = MaskTaskList;
			break;
		case TaskListPrev:
			if (taskListPage > 0)
			{
				--taskListPage;
			}
			break;
		case TaskListNext:
			++taskListPage;
			break;
		case TaskListBack:
			vtDataMask = MaskTask;
			break;
		case TaskListNone:
			pick_office_task(std::nullopt);
			break;
		case RatePrev:
			if (ratePage > 0)
			{
				--ratePage;
			}
			ratePressed = RateAssignmentRow();
			break;
		case RateNext:
			++ratePage;
			ratePressed = RateAssignmentRow();
			break;
		case RateAskAgain:
			tcServer->ask_again_all();
			break;
		case KeyAlarmHome:
		case MaskAlarm:
			if (alarmShown)
			{
				alarmShown = false;
				vtDataMask = MaskHome;
				log("VT") << "Alarm closed by the operator" << std::endl;
			}
			break;
		case KeyAllOff:
			log("VT") << "All off pressed on the alarm: turning every section off" << std::endl;
			tcServer->turn_all_sections_off();
			add_event({ "", "All off requested", "All off pressed on the alarm", UiColour::Grey });
			break;
		default:
			if (developerMode.is_on() && objectID >= TapButton0 && objectID < TapButton0 + MAX_UI_SECTIONS)
			{
				const auto section = static_cast<std::uint8_t>(objectID - TapButton0);
				if (section < barSections && barSections <= MAX_UI_SECTIONS)
				{
					developerMode.toggle_section(section);
					feed_developer_demand();
					log("VT") << "Developer mode: section " << section + 1 << (developerMode.demand()[section] ? " on" : " off") << std::endl;
				}
			}
			else if (objectID >= DevButton0 && objectID < DevButton0 + DEVICE_ROWS_PER_PAGE)
			{
				open_device_details(objectID - DevButton0);
			}
			else if (objectID >= RateElementButton0 && objectID < RateElementButton0 + RATE_ROWS_PER_PAGE)
			{
				const std::size_t row = objectID - RateElementButton0;
				if (row < rateShown.size())
				{
					ratePressed = rateShown[row];
				}
			}
			else if (objectID >= RateSourceButton0 && objectID < RateSourceButton0 + RATE_ROWS_PER_PAGE)
			{
				change_rate_source(objectID - RateSourceButton0);
			}
			else if (objectID >= TaskListButton0 && objectID < TaskListButton0 + TASK_LIST_ROWS)
			{
				const std::size_t row = objectID - TaskListButton0;
				if (row < taskListShown.size() && !taskListShown[row].task.empty())
				{
					pick_office_task(taskListShown[row]);
				}
			}
			break;
	}
}

void Application::handle_vt_numeric_value(std::uint16_t objectID, std::uint32_t value)
{
	if (TestSpeed == objectID)
	{
		if (developerMode.is_on())
		{
			// TestSpeed is in 0.1 km/h; 0.1 km/h = 1000/36 mm/s
			const auto speedMmPerS = static_cast<std::int32_t>(static_cast<std::uint64_t>(value) * 1000 / 36);
			set_tecu_speed(speedMmPerS);
			log("VT") << "Developer mode: test speed " << speedMmPerS << " mm/s" << std::endl;
			vtCommands->remember_number(TestSpeed, value);
		}
		return;
	}
	if (SetTcNumber == objectID || SetTecuNumber == objectID)
	{
		// The list's item index is the setting: 0 is automatic. A VT reports 255 when no item is chosen.
		const bool isTc = SetTcNumber == objectID;
		if (value <= (isTc ? Settings::MAX_TC_NUMBER : Settings::MAX_TECU_NUMBER))
		{
			const auto number = static_cast<std::uint8_t>(value);
			const bool saved = isTc ? settings->set_tc_number(number) : settings->set_tecu_number(number);
			log("VT") << (saved ? "Saved " : "Failed to save ") << (isTc ? "TC" : "Tractor ECU") << " number " << value << (0 == value ? " (automatic)" : "") << ", used after a restart" << std::endl;
		}
		vtCommands->remember_number(objectID, value);
		vtCommands->number(objectID, isTc ? settings->get_tc_number() : settings->get_tecu_number());
		return;
	}
	const bool enabled = (value != 0);
	bool handled = true;
	bool saved = true;
	bool storedValue = false;
	switch (objectID)
	{
		case SetNmea:
			if (nmea2000MessageInterface)
			{
				saved = settings->set_nmea_send_enabled(enabled);
				if (saved)
				{
					nmea2000MessageInterface->set_enable_sending_cog_sog_cyclically(enabled && tecuPlan.sends(TecuMessage::CogSogRapidUpdate));
				}
			}
			else
			{
				saved = false;
			}
			storedValue = settings->is_nmea_send_enabled();
			break;
		case SetTecu:
			saved = settings->set_tecu_enabled(enabled);
			storedValue = settings->is_tecu_enabled();
			break;
		case SetScOnConnect:
			saved = settings->set_section_control_on_connect(enabled);
			if (saved)
			{
				tcServer->set_section_control_on_connect(enabled);
			}
			storedValue = settings->is_section_control_on_connect();
			break;
		case SetScOnField:
			saved = settings->set_section_control_on_field_open(enabled);
			storedValue = settings->is_section_control_on_field_open();
			break;
		default:
			handled = false;
			break;
	}
	if (handled)
	{
		log("VT") << (saved ? "Saved" : "Failed to save") << " configuration object " << objectID << " = " << enabled << std::endl;
		// The VT shows the new value already; the sender takes the value back if it was not saved
		vtCommands->remember_number(objectID, value);
		vtCommands->number(objectID, storedValue ? 1U : 0U);
	}
}

void Application::change_rate_source(std::size_t row)
{
	if (row >= rateShown.size() || 0 == rateShown[row].ddi)
	{
		return;
	}
	const RateAssignmentRow &shown = rateShown[row];
	const RateAssignmentSnapshot snapshot = tcServer->get_rate_assignments(vtUnits);
	const RateAssignmentRow *current = find_rate_row(snapshot, shown);
	const RateSourceChoice next = next_rate_source(current ? *current : shown, snapshot.sources);
	const RateAssignResult result = tcServer->set_rate_assignment(shown.clientName, shown.elementNumber, shown.ddi, next.mode, next.source);
	rateRefusal = MyTCServer::rate_assign_result_text(result);
	rateRefusedMs = isobus::SystemTiming::get_timestamp_ms();
}

void Application::toggle_shown_task_finished()
{
	if (!taskShown)
	{
		return;
	}
	const bool finish = !taskShownFinished;
	if (!tcServer->set_task_finished(taskShown->index, finish))
	{
		return;
	}
	taskShownFinished = finish;
	log("VT") << (finish ? "Task finished" : "Task kept open") << " by the operator: \"" << taskShownField << "\"" << std::endl;
	add_event({ "", finish ? "Task finished" : "Task kept open", taskShownField, UiColour::Grey });
}

void Application::import_office_file()
{
	sectionDemand.update_arriving(isobus::SystemTiming::get_timestamp_ms()); // Else a field opened in the last second is missed
	if (is_field_open() || !officeImport.look())
	{
		return; // The page says why
	}
	const OfficeImport::Result result = officeImport.import_folder();
	tcServer->set_office_folder(officeImport.get_current_folder());
	UiEvent event{ "", "Office file not imported", result.reason, UiColour::Amber };
	officeImportResult = "Not imported: " + result.reason;
	if (OfficeImport::Outcome::Imported == result.outcome)
	{
		const std::size_t tasks = officeImport.get_current()->tasks.size();
		const std::string count = std::to_string(tasks) + (1 == tasks ? " task" : " tasks");
		event = { "", "Office file imported", count, UiColour::Green };
		officeImportResult = "Imported: " + count;
	}
	else if (OfficeImport::Outcome::Same == result.outcome)
	{
		event = { "", "Office file already imported", "Nothing has changed in it", UiColour::Grey };
		officeImportResult = "Already imported, nothing has changed in it";
	}
	log("Tasks") << event.title << ": " << event.detail << std::endl;
	add_event(event);
	officeFolderReady = officeImport.look(); // So the next check keeps the result on the page
}

void Application::pick_office_task(const std::optional<OfficeLink> &link)
{
	if (!taskListVisit)
	{
		return;
	}
	if (!isobus::SystemTiming::time_expired_ms(taskListChangedMs, TASK_LIST_SETTLE_MS))
	{
		log("VT") << "The task list has just changed, nothing picked" << std::endl;
		return;
	}
	if (!tcServer->move_visit(*taskListVisit, link))
	{
		log("VT") << "The visit or the task changed, nothing picked" << std::endl;
		return;
	}
	const TaskStore store = tcServer->get_task_store();
	const auto visit = tcServer->current_visit();
	const Task &record = store.tasks[visit->task];
	officeAnsweredStart = record.periods[visit->period].start;
	officeTasksToPick = 0;
	const std::string title = record.office ? "Office task picked" : "No office task";
	const std::string detail = record.office ? record.office->display_name() : record.field;
	log("VT") << title << " by the operator: \"" << detail << "\"" << std::endl;
	add_event({ "", title, detail, UiColour::Grey });
	taskShown.reset(); // Else a quick "Finish task" would finish the record the visit left
	vtDataMask = MaskTask;
	taskPage = 0;
}

void Application::try_start_vt_client()
{
	const auto vtPartner = vtClient->get_partner_control_function();
	if (vtPartner && vtPartner->get_address_valid())
	{
		vtClient->initialize(false);
		vtClientStarted = true;
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
		log("VT") << "VT server detected at address " << static_cast<int>(vtPartner->get_address()) << ", VT client initialized (manual update mode)." << std::endl;
	}
}

void Application::handle_vt_disconnected()
{
	const bool sessionEnded = vtWasConnected || vtCommands->empty();
	if (vtWasConnected)
	{
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
		vtConnectionWarningLogged = false;
	}
	else if (vtDisconnectedSinceMs == 0)
	{
		vtDisconnectedSinceMs = isobus::SystemTiming::get_timestamp_ms();
	}
	vtWasConnected = false;

	if ((!vtConnectionWarningLogged) &&
	    isobus::SystemTiming::time_expired_ms(vtDisconnectedSinceMs, 30000))
	{
		log("VT") << "WARNING: VT address was detected, but the client did not connect within 30 seconds. "
		          << "Reported VT version " << vt_version_text(*vtClient) << ", capabilities: " << describe_vt(*vtClient)
		          << ". If the VT rejected the object pool, the faulty object is logged above. The pool requires six navigation softkeys. Check VT paging support and clear the terminal's cached/stored object pool before retrying. "
		          << "If the VT rejected the pool, set another tcNumber in settings.json: some VTs reject our NAME after its address changed."
		          << std::endl;
		send_hardware_message("VT did not load our pages. Upload error? Change the TC number", 20, HW_MSG_ALERT);
		vtConnectionWarningLogged = true;
	}

	if (sessionEnded)
	{
		vtCommands->reset();
		// Every VT session starts from the stored pool, where all bar slots are NULL and all section numbers blank
		for (std::uint8_t i = 0; i < MAX_UI_SECTIONS; ++i)
		{
			vtCommands->remember_number(HomeSlot0 + i, 0xFFFF);
			vtCommands->remember_number(SectionsSlot0 + i, 0xFFFF);
			vtCommands->remember_string(SectionsNumber0 + i, "");
		}
		barSections = 0xFF;
		if (developerMode.is_on())
		{
			leave_developer_mode("The VT disconnected");
		}
		developerMode.reset_key();
		developerRefusal.clear();
		alarmShown = false;
		alarmRaisedThisLoss = false;
		vtDataMask = MaskHome;
		ratePage = 0;
		taskPage = 0;
		taskShown.reset();
		taskListPage = 0;
		taskListVisit.reset();
		taskListShown.clear();
		rateShown.clear();
		rateRefusal.clear();
		{
			const std::lock_guard<std::mutex> lock(vtEventsMutex);
			pendingVtKeys.clear();
			pendingSettingsKey.clear();
		}
	}
}

void Application::log_vt_capabilities()
{
	const auto virtualSoftkeys = vtClient->get_number_virtual_softkeys();
	const auto physicalSoftkeys = vtClient->get_number_physical_softkeys();
	log("VT") << "Connected to VT version " << vt_version_text(*vtClient) << ": " << describe_vt(*vtClient) << std::endl;
	if (virtualSoftkeys < 6)
	{
		log("VT") << "WARNING: This object pool requires six virtual softkeys, but the VT reports "
		          << static_cast<int>(virtualSoftkeys) << "." << std::endl;
	}
	else if (physicalSoftkeys < 6)
	{
		log("VT") << "NOTICE: This object pool uses six navigation softkeys; this VT must provide softkey paging because it reports only "
		          << static_cast<int>(physicalSoftkeys) << " physical softkeys." << std::endl;
	}
}

void Application::add_event(UiEvent event)
{
	event.time = get_timestamp().substr(0, 5);
	events.add(std::move(event));
}

void Application::update_events()
{
	// get_clients() copies every pool, which is too much work for each pass of the main loop
	static std::uint32_t lastCheckMs = 0;
	if (!isobus::SystemTiming::time_expired_ms(lastCheckMs, VT_REFRESH_MS))
	{
		return;
	}
	lastCheckMs = isobus::SystemTiming::get_timestamp_ms();

	auto clients = tcServer->get_clients();
	const auto shown = shown_implement(clients, pickedImplement, sectionsImplement);
	const bool implementShown = shown != clients.end();

	const bool connected = 0 != lastAogPacketMs && !isobus::SystemTiming::time_expired_ms(lastAogPacketMs, AOG_CONNECTED_MS);
	if (connected && !aogSeen)
	{
		aogSeen = true;
		add_event({ "", "AgOpenGPS connected", "This PC " + udpConnections->get_local_ip_address(), UiColour::Green });
	}
	else if (aogSeen && !connected && !aogLostAtMs && !developerMode.is_on())
	{
		aogLostAtMs = lastAogPacketMs;
		std::uint32_t sectionsOn = 0;
		std::size_t implementsOn = 0;
		for (const auto &client : clients)
		{
			const std::uint32_t on = sections_reported_on(client.second);
			sectionsOn += on;
			implementsOn += on > 0 ? 1 : 0;
		}
		add_event({ "", "AgOpenGPS lost", sectionsOn > 0 ? (implementsOn > 1 ? "The implements reported " : "The implement reported ") + std::to_string(sectionsOn) + " sections on" : "No sections were on", UiColour::Red, "aog", true });
	}
	else if (connected && aogLostAtMs)
	{
		events.resolve("aog");
		add_event({ "", "AgOpenGPS back", "Data was missing for " + std::to_string((lastAogPacketMs - *aogLostAtMs) / 1000) + " s", UiColour::Green });
		aogLostAtMs.reset();
	}

	const std::string subnetText = subnet_text(settings->get_subnet());
	const std::string ignoredSender = udpConnections->get_ignored_sender();
	if (ignoredSender.empty())
	{
		eventIgnoredSender.clear();
	}
	else if (ignoredSender != eventIgnoredSender)
	{
		add_event({ "", "AgOpenGPS on another subnet", "Sent from " + ignoredSender + ", not " + subnetText + ".x", UiColour::Red });
		eventIgnoredSender = ignoredSender;
	}

	const std::string pcNow = udpConnections->has_address_on_subnet() ? udpConnections->get_local_ip_address() : "";
	if (eventPcAddress && (pcNow != *eventPcAddress))
	{
		add_event({ "", "Network changed", pcNow.empty() ? "This PC has no address on " + subnetText + ".x" : "This PC is now " + pcNow, UiColour::Grey });
	}
	eventPcAddress = pcNow;

	const std::uint64_t implementName = implementShown ? shown->first->get_NAME().get_full_name() : 0;
	const bool sectionControlOn = implementShown && shown->second.is_section_control_enabled();
	if (implementName == scImplementName && sectionControlOn != scWasOn)
	{
		add_event({ "", sectionControlOn ? "Section control on" : "Section control off", derive_implement_details(shown->second).displayName, UiColour::Grey });
	}
	scImplementName = implementName;
	scWasOn = sectionControlOn;
}

void Application::update_mismatch_events(const std::vector<SectionView> &views, ClientState *implement, std::uint64_t implementName)
{
	const auto mismatched = [](SectionView view) { return SectionView::ShouldBeOn == view || SectionView::ShouldBeOff == view; };
	const auto key = [](std::size_t index) { return "mismatch:" + std::to_string(index + 1); };

	if (implementName != mismatchImplementName)
	{
		for (std::size_t i = 0; i < lastViews.size(); ++i)
		{
			if (mismatched(lastViews[i]))
			{
				events.resolve(key(i));
			}
		}
		lastViews.clear();
		mismatchImplementName = implementName;
	}

	const std::uint32_t nowMs = isobus::SystemTiming::get_timestamp_ms();
	std::vector<SectionView> newViews = views;
	for (std::size_t i = 0; i < views.size(); ++i)
	{
		const SectionView was = i < lastViews.size() ? lastViews[i] : SectionView::Off;
		const std::string number = std::to_string(i + 1);
		if (mismatched(views[i]) && views[i] != was)
		{
			events.resolve(key(i));
			mismatchSinceMs[i] = nowMs - SectionMismatchTracker::HOLD_MS;
			const std::string asker = developerMode.is_on() ? "The TC" : "AgOpenGPS";
			add_event({ "", "Section " + number + " not following", asker + (SectionView::ShouldBeOn == views[i] ? " asks on, the implement reports off" : " asks off, the implement reports on"), UiColour::Red, key(i), true });
		}
		else if (mismatched(was) && !mismatched(views[i]))
		{
			const auto index = static_cast<std::uint8_t>(i);
			if (!implement || implement->get_section_setpoint_state(index) != implement->get_section_actual_state(index))
			{
				newViews[i] = was;
				continue;
			}
			events.resolve(key(i));
			const std::string seconds = std::to_string((nowMs - mismatchSinceMs[i]) / 1000);
			add_event({ "", "Section " + number + " follows again", SectionView::ShouldBeOn == was ? "It was off for " + seconds + " s while asked on" : "It was on for " + seconds + " s while asked off", UiColour::Green });
		}
	}
	for (std::size_t i = views.size(); i < lastViews.size(); ++i)
	{
		if (mismatched(lastViews[i]))
		{
			events.resolve(key(i));
		}
	}
	lastViews = std::move(newViews);
}

UiInputs Application::gather_ui_inputs(ClientState *implement, std::uint64_t implementName, std::uint32_t otherSectionsOn)
{
	UiInputs inputs;
	inputs.otherSectionsOn = otherSectionsOn;
	if (0 != lastAogPacketMs)
	{
		inputs.aogSilentMs = isobus::SystemTiming::get_time_elapsed_ms(lastAogPacketMs);
	}
	inputs.aogSendsFieldName = aogSendsFieldName;
	inputs.fieldName = openFieldName;
	const std::optional<ShownTask> shown = tcServer->shown_task();
	inputs.taskRunning = shown && shown->running;
	inputs.workingWithoutTask = sectionDemand.is_unrecorded();
	inputs.interruptedField = tcServer->interrupted_field().value_or("");
	inputs.officeTasks = officeTasksToPick;
	inputs.sectionDemandArriving = sectionDemand.is_arriving();
	inputs.xteRaw = lastXteValue;
	inputs.tcAddressOk = tcCF && tcCF->get_address_valid();
	inputs.tecuClaimFailed = tecuClaimFailed;
	inputs.developerMode = developerMode.is_on();
	inputs.aogSubnet = subnet_text(settings->get_subnet());
	inputs.pcOnAogSubnet = udpConnections->has_address_on_subnet();
	inputs.pcAddress = udpConnections->get_pc_address();
	inputs.aogIgnoredSender = udpConnections->get_ignored_sender();

	std::vector<bool> setpoint;
	std::vector<bool> actual;
	if (implement)
	{
		inputs.implementPresent = true;
		inputs.implementName = derive_implement_details(*implement).displayName;
		inputs.sectionCount = implement->get_number_of_sections();
		inputs.sectionControlOn = implement->is_section_control_enabled();
		for (std::uint8_t section = 0; section < std::min<std::uint8_t>(inputs.sectionCount, MAX_UI_SECTIONS); ++section)
		{
			setpoint.push_back(SectionState::ON == implement->get_section_setpoint_state(section));
			actual.push_back(SectionState::ON == implement->get_section_actual_state(section));
		}
		for (std::uint8_t section = MAX_UI_SECTIONS; section < inputs.sectionCount; ++section)
		{
			if (SectionState::ON == implement->get_section_actual_state(section))
			{
				++inputs.reportedOnBeyondBars;
			}
		}
		inputs.workingWithoutDemand = sectionDemand.is_warned(implementName);
	}
	inputs.anySectionAsked = std::find(setpoint.begin(), setpoint.end(), true) != setpoint.end();

	const bool aogConnected = inputs.aogSilentMs && (*inputs.aogSilentMs < AOG_CONNECTED_MS);
	const bool checking = inputs.sectionControlOn && (inputs.developerMode || (aogConnected && inputs.sectionDemandArriving));
	inputs.sections = mismatchTracker.update(setpoint, actual, checking, isobus::SystemTiming::get_timestamp_ms(), inputs.sectionControlOn);
	return inputs;
}

void Application::update_vt_pages(bool full)
{
	auto clients = tcServer->get_clients();
	const auto shown = shown_implement(clients, pickedImplement, sectionsImplement);
	sectionsPages = names_of(implements_with_sections(clients));
	// Hold on to it, so that an implement connecting at a lower address does not take its place
	sectionsImplement = implement_to_show(sectionsPages, pickedImplement, sectionsImplement);
	const std::size_t page = implement_page(sectionsPages, sectionsImplement);
	if (0 == pickedImplement)
	{
		pickedImplement = sectionsImplement;
	}
	vtCommands->string(SectionsTitle, sectionsPages.size() > 1 ? "Sections " + std::to_string(page + 1) + "/" + std::to_string(sectionsPages.size()) : "Sections", SectionsTitle_LEN);
	ClientState *implement = (shown == clients.end()) ? nullptr : &shown->second;
	const std::uint64_t implementName = implement ? shown->first->get_NAME().get_full_name() : 0;
	std::uint32_t otherSectionsOn = 0;
	for (auto client = clients.begin(); client != clients.end(); ++client)
	{
		if (client != shown && client->second.is_section_control_enabled())
		{
			otherSectionsOn += sections_reported_on(client->second);
		}
	}
	const UiInputs inputs = gather_ui_inputs(implement, implementName, otherSectionsOn);
	update_mismatch_events(inputs.sections, implement, implementName);
	const UiStatus status = compute_ui_status(inputs);
	update_vt_alarm(status);
	// VT commands go one at a time, so after a reconnect the page switch would otherwise wait behind every page's content
	vtCommands->active_mask(alarmShown ? MaskAlarm : vtDataMask);
	if (0 != lastRateControllerMs)
	{
		for (const std::uint16_t dataMask : { MaskHome, MaskSections, MaskDevices, MaskDeviceDetails, MaskEvents, MaskSettings, MaskRate, MaskTask, MaskTaskList })
		{
			vtCommands->soft_key_mask(dataMask, SoftKeyMaskRate);
		}
	}
	update_vt_home(status, implement);
	update_vt_sections(status, implement);
	const BoomRowsLayout boomRows = (implement && implement->get_number_of_sections() > 0) ? layout_boom_rows(boom_inputs(*implement), section_geometry(*implement), BOOM_CELLS_WIDTH, BOOM_ROWS_HEIGHT) : BoomRowsLayout{};
	sectionsBoomRows = shows_boom_rows(boomRows, developerMode.is_on());
	{
		// Sections past 64 are not drawn: say so
		const std::size_t total = implement ? implement->get_number_of_sections() : 0;
		const std::size_t hidden = total > MAX_UI_SECTIONS ? total - MAX_UI_SECTIONS : 0;
		vtCommands->string(SectionsHidden, hidden_sections_text(hidden, total), SectionsHidden_LEN);
	}
	update_vt_bars(inputs.sections, full);
	update_vt_boom_rows(boomRows, inputs.sections);
	update_vt_events();
	update_vt_rate();
	update_vt_task();
	update_vt_task_list();
	update_vt_devices(status, clients, implement);
	update_vt_device_details(clients);
	update_vt_settings();
	const bool developer = developerMode.is_on();
	vtCommands->shown(DeveloperGroup, developer);
	vtCommands->shown(DeveloperTapLayer, developer);
	vtCommands->attribute(HeaderBar, RECTANGLE_FILL_ATTRIBUTE, developer ? FillDeveloper : FillDark);
	vtCommands->background(WorkingSet, developer ? DEVELOPER_TILE_COLOUR : WORKING_SET_COLOUR);
	if (!developer)
	{
		vtCommands->number(TestSpeed, 0);
	}
}

void Application::update_vt_home(const UiStatus &status, ClientState *implement)
{
	const auto row = [this](std::uint16_t dot, std::uint16_t value, std::size_t capacity, const UiRow &uiRow) {
		vtCommands->attribute(dot, FILL_ATTRIBUTE, fill_for(uiRow.colour));
		vtCommands->string(value, uiRow.text, capacity);
	};
	row(HeaderDot, HeaderStatus, HeaderStatus_LEN, status.header);
	vtCommands->attribute(TileDot, FILL_ATTRIBUTE, fill_for(status.header.colour));
	row(RowAogDot, RowAogValue, RowAogValue_LEN, status.aog);
	row(RowImplementDot, RowImplementValue, RowImplementValue_LEN, status.implement);
	row(RowSectionControlDot, RowSectionControlValue, RowSectionControlValue_LEN, status.sectionControl);
	row(RowFieldDot, RowFieldValue, RowFieldValue_LEN, status.field);
	row(RowTaskDot, RowTaskValue, RowTaskValue_LEN, status.task);
	row(RowGuidanceDot, RowGuidanceValue, RowGuidanceValue_LEN, status.guidance);

	const std::uint8_t sectionCount = implement ? implement->get_number_of_sections() : 0;
	const ImplementDetails details = implement ? derive_implement_details(*implement) : ImplementDetails{};
	vtCommands->string(HomeSectionsCount, "Sections " + std::to_string(status.sectionsReportedOn) + "/" + std::to_string(sectionCount), HomeSectionsCount_LEN);
	vtCommands->string(HomeWidth, working_width_text(details.widthMm, details.defaultWidthMm), HomeWidth_LEN);
	const bool aogConnected = (UiColour::Green == status.aog.colour);
	vtCommands->string(HomeSpeed, (developerMode.is_on() || aogConnected) ? format_speed(lastSpeedValue) : "-- km/h", HomeSpeed_LEN);

	// The problem box is drawn over the hint, so the hint keeps its last text while the box is up
	if (status.problem.empty())
	{
		vtCommands->string(HomeHint, status.homeHint, HomeHint_LEN);
	}
	else
	{
		vtCommands->string(ProblemText, status.problem, ProblemText_LEN);
	}
	vtCommands->shown(ProblemBox, !status.problem.empty());
}

void Application::update_vt_alarm(const UiStatus &status)
{
	if (UiColour::Green == status.aog.colour)
	{
		alarmRaisedThisLoss = false;
	}

	if (status.alarm && !alarmRaisedThisLoss)
	{
		alarmShown = true;
		alarmRaisedThisLoss = true;
		std::string reported = status.alarmText.substr(0, status.alarmText.find("\n\n"));
		std::replace(reported.begin(), reported.end(), '\n', ' ');
		log("VT") << "AgOpenGPS lost alarm raised: " << reported << std::endl;
	}
	else if (alarmShown && !status.alarm)
	{
		alarmShown = false;
		log("VT") << "AgOpenGPS lost alarm closed" << std::endl;
	}

	if (alarmShown)
	{
		vtCommands->string(AlarmText, status.alarmText, AlarmText_LEN);
	}
}

void Application::update_vt_sections(const UiStatus &status, ClientState *implement)
{
	using isobus::task_controller_object::DeviceElementObject;
	const std::uint8_t sectionCount = implement ? implement->get_number_of_sections() : 0;
	std::string width = "No sections to switch";
	std::optional<std::int32_t> hitchToBoom;
	std::optional<std::int32_t> hitchToWheel;
	std::int32_t sideShift = 0; ///< Middle of the sections, right+ of the hitch
	std::optional<std::int32_t> connectorType;
	if (implement)
	{
		auto &pool = implement->get_pool();
		// From the DDOP, or what the implement answered to the geometry request (many keep these as process data)
		const auto connector = first_element(pool, DeviceElementObject::Type::Connector);
		// An offset that is not in the DDOP is 0. One listed as process data has not answered yet: wait for it rather than take 0.
		const auto offsetOrZero = [&](const std::shared_ptr<DeviceElementObject> &element, isobus::DataDescriptionIndex ddi) {
			const auto offset = element_value(*implement, element, ddi);
			return (offset || element_declares(pool, element, ddi)) ? offset : std::optional<std::int32_t>(0);
		};
		const auto connectorX = offsetOrZero(connector, isobus::DataDescriptionIndex::DeviceElementOffsetX);
		const auto connectorY = offsetOrZero(connector, isobus::DataDescriptionIndex::DeviceElementOffsetY);
		connectorType = element_value(*implement, connector, isobus::DataDescriptionIndex::ConnectorType);
		const auto xOf = [&](const std::shared_ptr<DeviceElementObject> &element) {
			// Sections right on a device element without an X: it is the reference point, X 0
			const bool isDevice = element && DeviceElementObject::Type::Device == element->get_type();
			return isDevice ? offsetOrZero(element, isobus::DataDescriptionIndex::DeviceElementOffsetX) : element_value(*implement, element, isobus::DataDescriptionIndex::DeviceElementOffsetX);
		};
		// The distance goes to the closest sections: a section's own X, else the X of the boom it hangs on
		std::optional<std::int32_t> boomY;
		std::optional<std::int64_t> left;
		std::optional<std::int64_t> right;
		bool spanKnown = sectionCount > 0;
		for (std::uint8_t i = 0; i < sectionCount && i < MAX_UI_SECTIONS; ++i)
		{
			const auto section = element_by_number(pool, implement->get_element_number_for_section(i));
			const auto boom = boom_of_section(pool, section);
			const auto sectionY = element_value(*implement, section, isobus::DataDescriptionIndex::DeviceElementOffsetY);
			const std::int32_t sectionWidth = implement->get_section_width_mm(i);
			if (sectionY && sectionWidth > 0)
			{
				// Doubled to keep the half widths whole; std::int64_t is long on Linux, so 2LL would not match it
				const std::int64_t sectionLeft = std::int64_t{ *sectionY } * 2 - sectionWidth;
				const std::int64_t sectionRight = std::int64_t{ *sectionY } * 2 + sectionWidth;
				left = (std::min)(left.value_or(sectionLeft), sectionLeft);
				right = (std::max)(right.value_or(sectionRight), sectionRight);
			}
			else
			{
				spanKnown = false;
			}
			const auto ownX = element_value(*implement, section, isobus::DataDescriptionIndex::DeviceElementOffsetX);
			const auto x = ownX ? ownX : xOf(boom);
			if (!x || !connectorX)
			{
				continue;
			}
			const std::int32_t fromHitch = *x - *connectorX;
			if (!hitchToBoom || std::abs(fromHitch) < std::abs(*hitchToBoom))
			{
				hitchToBoom = fromHitch;
				// The reference point (X 0, usually a trailed implement's axle) between hitch and sections
				const bool given = ownX || element_value(*implement, boom, isobus::DataDescriptionIndex::DeviceElementOffsetX);
				hitchToWheel = (given && connector && (*connectorX > 0) != (*x > 0) && 0 != *x) ? std::optional<std::int32_t>(-*connectorX) : std::nullopt;
				boomY = element_value(*implement, boom, isobus::DataDescriptionIndex::DeviceElementOffsetY);
			}
		}
		// Sideways: the middle of the sections when all of them are known, else the boom's own offset
		if (!connectorY)
		{
			// Not known from the hitch yet: leave it out
		}
		else if (spanKnown && left && right)
		{
			sideShift = static_cast<std::int32_t>((*left + *right) / 4) - *connectorY;
		}
		else if (boomY)
		{
			sideShift = *boomY - *connectorY;
		}
		if (sectionCount > 0)
		{
			const ImplementDetails details = derive_implement_details(*implement);
			// In the order of the boom rows above (front to back), not the section numbers, so they read alike
			std::vector<std::int32_t> sectionWidths;
			std::vector<bool> listed(sectionCount, false);
			for (const auto &boom : boom_inputs(*implement))
			{
				for (const std::uint8_t i : boom.sections)
				{
					sectionWidths.push_back(implement->get_section_width_mm(i));
					listed[i] = true;
				}
			}
			for (std::uint8_t i = 0; i < sectionCount; i++)
			{
				if (!listed[i])
				{
					sectionWidths.push_back(implement->get_section_width_mm(i));
				}
			}
			// The lateral offset goes at the end, when it fits
			const std::string lateral = (0 != sideShift) ? ", " + format_metres(std::abs(sideShift)) + (sideShift > 0 ? " right" : " left") : "";
			width = sections_width_text(details.widthMm, sectionWidths, SectionsWidth_LEN - lateral.size());
			if (!width.empty())
			{
				width += lateral;
			}
		}
	}
	vtCommands->string(SectionsName, shorten(status.implement.text, SectionsName_LEN), SectionsName_LEN);
	vtCommands->string(SectionsWidth, width, SectionsWidth_LEN);

	const MountLayout mount = layout_mount(mount_kind(connectorType, hitchToBoom), hitchToBoom, hitchToWheel);
	vtCommands->shown(MountDiagram, nullptr != implement);
	// The tractor faces left, so its right is up: an implement shifted right puts the tractor below its middle
	vtCommands->position(MountTractor, MountDiagram, mount.tractorX, static_cast<std::int16_t>(4 + mount_side_offset(sideShift)));
	vtCommands->position(MountBox, MountDiagram, mount.boxX, 18);
	vtCommands->size(MountHitch, mount.hitchX ? MOUNT_HITCH_WIDTH : 0, mount.hitchX ? MOUNT_HITCH_WIDTH : 0);
	vtCommands->position(MountHitch, MountDiagram, mount.hitchX.value_or(0), 29);
	vtCommands->position(MountLine1, MountDiagram, mount.line1X, 31);
	vtCommands->size(MountLine1, mount.line1Width, mount.line1Width ? 2 : 0);
	vtCommands->position(MountLine2, MountDiagram, mount.line2X, 31);
	vtCommands->size(MountLine2, mount.line2Width, mount.line2Width ? 2 : 0);
	vtCommands->size(MountWheel, mount.wheelX ? MOUNT_WHEEL_WIDTH : 0, mount.wheelX ? MOUNT_WHEEL_WIDTH : 0);
	vtCommands->position(MountWheel, MountDiagram, mount.wheelX.value_or(0), 26);
	vtCommands->position(MountLine3, MountDiagram, mount.line3X, 31);
	vtCommands->size(MountLine3, mount.line3Width, mount.line3Width ? 2 : 0);
	const auto textX = [](std::int16_t lineX, std::uint16_t lineWidth) {
		return static_cast<std::int16_t>(lineX + lineWidth / 2 - MOUNT_TEXT_WIDTH / 2);
	};
	vtCommands->position(MountText1, MountDiagram, textX(mount.line1X, mount.line1Width), 14);
	vtCommands->string(MountText1, mount.text1, MountText1_LEN);
	vtCommands->position(MountText2, MountDiagram, textX(mount.line2X, mount.line2Width), 14);
	vtCommands->string(MountText2, mount.text2, MountText2_LEN);
	vtCommands->position(MountText3, MountDiagram, textX(mount.line3X, mount.line3Width), 14);
	vtCommands->string(MountText3, mount.text3, MountText3_LEN);
	vtCommands->attribute(RowSectionsOnDot, FILL_ATTRIBUTE, fill_for(status.sectionsOn.colour));
	vtCommands->string(RowSectionsOnValue, status.sectionsOn.text, RowSectionsOnValue_LEN);
	vtCommands->string(SectionsHint, status.sectionsHint, SectionsHint_LEN);
}

void Application::update_vt_bars(const std::vector<SectionView> &views, bool full)
{
	const auto sections = static_cast<std::uint8_t>(std::min<std::size_t>(views.size(), MAX_UI_SECTIONS));
	const bool relayout = full || sections != barSections || sectionsBoomRows != barBoomRows || developerMode.is_on() != barDeveloper;
	if (relayout)
	{
		layout_vt_bars(sections);
	}
	const bool showsBar = MaskHome == vtDataMask || MaskSections == vtDataMask;
	if (!showsBar || !(relayout || vtDataMask != barMask || isobus::SystemTiming::time_expired_ms(lastBarUpdateMs, BAR_REFRESH_MS)))
	{
		return;
	}
	const bool onHome = MaskHome == vtDataMask;
	const std::array<std::uint16_t, 5> glyphs = onHome ? std::array<std::uint16_t, 5>{ HomeGlyphOn, HomeGlyphOff, HomeGlyphShouldOn, HomeGlyphShouldOff, HomeGlyphManual } : std::array<std::uint16_t, 5>{ SectionsGlyphOn, SectionsGlyphOff, SectionsGlyphShouldOn, SectionsGlyphShouldOff, SectionsGlyphManual };
	for (std::uint8_t i = 0; i < sections && (onHome || !sectionsBoomRows); ++i)
	{
		// The glyph arrays are in SectionView order
		vtCommands->number((onHome ? HomeSlot0 : SectionsSlot0) + i, glyphs[static_cast<std::size_t>(views[i])]);
	}
	barMask = vtDataMask;
	lastBarUpdateMs = isobus::SystemTiming::get_timestamp_ms();
}

void Application::layout_vt_bars(std::uint8_t sections)
{
	const BarLayout layout = layout_bar(sections);
	const bool developer = developerMode.is_on();
	const TapLayout taps = layout_taps(layout);
	bool ok = true;
	static constexpr struct
	{
		std::uint16_t parent, y, height, glyphOn, glyphOff, glyphShouldOn, glyphShouldOff, glyphManual;
		std::uint16_t blockOn, blockOff, blockShouldOn, markShouldOn, blockShouldOff, markShouldOff, blockManual, slot0;
	} bars[] = {
		{ MaskHome, 306, 30, HomeGlyphOn, HomeGlyphOff, HomeGlyphShouldOn, HomeGlyphShouldOff, HomeGlyphManual, HomeGlyphOnBlock, HomeGlyphOffBlock, HomeGlyphShouldOnBlock, HomeGlyphShouldOnMark, HomeGlyphShouldOffBlock, HomeGlyphShouldOffMark, HomeGlyphManualBlock, HomeSlot0 },
		{ MaskSections, 190, 40, SectionsGlyphOn, SectionsGlyphOff, SectionsGlyphShouldOn, SectionsGlyphShouldOff, SectionsGlyphManual, SectionsGlyphOnBlock, SectionsGlyphOffBlock, SectionsGlyphShouldOnBlock, SectionsGlyphShouldOnMark, SectionsGlyphShouldOffBlock, SectionsGlyphShouldOffMark, SectionsGlyphManualBlock, SectionsSlot0 }
	};
	for (const auto &bar : bars)
	{
		const std::uint16_t width = (developer && MaskSections == bar.parent) ? taps.barWidth : layout.width;
		for (const std::uint16_t glyph : { bar.glyphOn, bar.glyphOff, bar.glyphShouldOn, bar.glyphShouldOff, bar.glyphManual })
		{
			ok &= vtCommands->size(glyph, width, bar.height);
		}
		ok &= vtCommands->size(bar.blockOn, width, bar.height);
		ok &= vtCommands->size(bar.blockOff, width, bar.height);
		ok &= vtCommands->size(bar.blockShouldOn, width, bar.height - 6);
		ok &= vtCommands->size(bar.blockShouldOff, width, bar.height - 6);
		ok &= vtCommands->size(bar.markShouldOn, width, 4);
		ok &= vtCommands->size(bar.markShouldOff, width, 4);
		ok &= vtCommands->size(bar.blockManual, width, bar.height);
		ok &= vtCommands->attribute(bar.blockOff, LINE_ATTRIBUTE, width >= 8 ? LineGrey2 : LineGrey1);
		ok &= vtCommands->attribute(bar.blockShouldOn, LINE_ATTRIBUTE, width >= 8 ? LineRed2 : LineRed1);
		// The Sections page's single bar gives way to the boom rows
		const std::uint8_t shownSections = (MaskSections == bar.parent && sectionsBoomRows) ? 0 : sections;
		for (std::uint8_t i = 0; i < MAX_UI_SECTIONS; ++i)
		{
			if (i < shownSections)
			{
				ok &= vtCommands->position(bar.slot0 + i, bar.parent, 16 + layout.x[i], bar.y);
			}
			else
			{
				ok &= vtCommands->number(bar.slot0 + i, 0xFFFF);
			}
		}
	}

	for (std::uint8_t i = 0; i < MAX_UI_SECTIONS; ++i)
	{
		const bool labelled = !sectionsBoomRows && i < sections && (layout.numbersInside || layout.labelBelow[i]);
		if (labelled)
		{
			const auto x = static_cast<std::int16_t>(16 + layout.x[i] + layout.width / 2 - 12);
			ok &= vtCommands->attribute(SectionsNumber0 + i, FONT_ATTRIBUTE, (layout.numbersInside && (!developer || taps.largeNumbers)) ? FontNumberLarge : FontNumberSmall);
			ok &= vtCommands->size(SectionsNumber0 + i, 24, layout.numbersInside ? 16 : 12);
			ok &= vtCommands->position(SectionsNumber0 + i, MaskSections, x, layout.numbersInside ? 202 : 232);
		}
		ok &= vtCommands->string(SectionsNumber0 + i, labelled ? std::to_string(i + 1) : "", SectionsNumber0_LEN);
	}
	const bool numbersBelow = !sectionsBoomRows && sections > 0 && !layout.numbersInside;
	ok &= vtCommands->position(SectionsWidth, MaskSections, 16, numbersBelow ? 246 : 238);

	if (developer)
	{
		ok &= vtCommands->position(DeveloperTapLayer, MaskSections, 16, taps.layerY);
		for (std::uint8_t i = 0; i < MAX_UI_SECTIONS; ++i)
		{
			ok &= vtCommands->size(TapButton0 + i, i < sections ? layout.width : 0, i < sections ? TAP_BUTTON_HEIGHT : 0);
			if (i < sections)
			{
				ok &= vtCommands->position(TapButton0 + i, DeveloperTapLayer, layout.x[i], 0);
				ok &= vtCommands->position(SectionsNumber0 + i, TapButton0 + i, taps.numberX, taps.numberY);
			}
		}
	}
	barSections = ok ? sections : 0xFF;
	barBoomRows = sectionsBoomRows;
	barDeveloper = developer;
}

void Application::update_vt_boom_rows(const BoomRowsLayout &layout, const std::vector<SectionView> &views)
{
	vtCommands->shown(BoomRows, sectionsBoomRows);
	vtCommands->size(SectionsBoomLine, sectionsBoomRows ? 0 : 445, sectionsBoomRows ? 0 : 6);
	if (!sectionsBoomRows || MaskSections != vtDataMask)
	{
		return;
	}
	for (std::uint8_t gap = 0; gap < BoomGap0_COUNT; ++gap)
	{
		const bool used = gap < layout.gaps.size();
		vtCommands->string(BoomGap0 + gap, used ? layout.gaps[gap].text : "", BoomGap0_LEN);
		if (used)
		{
			vtCommands->position(BoomGap0 + gap, BoomRows, 0, layout.gaps[gap].y);
		}
	}
	for (std::uint8_t k = 0; k < BoomLabel0_COUNT; ++k)
	{
		const bool used = k < layout.labels.size();
		vtCommands->string(BoomLabel0 + k, used ? layout.labels[k].text : "", BoomLabel0_LEN);
		if (used)
		{
			vtCommands->position(BoomLabel0 + k, BoomRows, static_cast<std::int16_t>(BOOM_CELLS_X + layout.labels[k].x), layout.labels[k].y);
		}
	}
	for (std::uint8_t k = 0; k < BoomSep0_COUNT; ++k)
	{
		const bool used = k < layout.separators.size();
		vtCommands->size(BoomSep0 + k, used ? 2 : 0, used ? layout.separators[k].height : 0);
		if (used)
		{
			vtCommands->position(BoomSep0 + k, BoomRows, static_cast<std::int16_t>(BOOM_CELLS_X + layout.separators[k].x), layout.separators[k].y);
		}
	}
	for (std::uint8_t i = 0; i < BoomCell0_COUNT; ++i)
	{
		const auto cell = static_cast<std::uint16_t>(BoomCell0 + i);
		if (i >= layout.cells.size())
		{
			vtCommands->size(cell, 0, 0);
			continue;
		}
		const auto &c = layout.cells[i];
		vtCommands->position(cell, BoomRows, static_cast<std::int16_t>(BOOM_CELLS_X + c.x), c.y);
		vtCommands->size(cell, c.width, layout.height);
		const SectionView view = c.section < views.size() ? views[c.section] : SectionView::Off;
		std::uint16_t fill = FillWhite;
		std::uint16_t line = LineDark;
		switch (view)
		{
			case SectionView::On:
				fill = FillGreen;
				break;
			case SectionView::Off:
				line = LineGrey2;
				break;
			case SectionView::ShouldBeOn:
				line = LineRed2;
				break;
			case SectionView::ShouldBeOff:
				fill = FillAmber;
				break;
			case SectionView::Manual:
				fill = FillGrey;
				break;
		}
		vtCommands->attribute(cell, RECTANGLE_FILL_ATTRIBUTE, fill);
		vtCommands->attribute(cell, LINE_ATTRIBUTE, line);
	}
}

void Application::update_vt_events()
{
	const auto &rows = events.rows();
	for (std::uint16_t i = 0; i < EventList::CAPACITY; ++i)
	{
		const UiEvent *row = i < rows.size() ? &rows[i] : nullptr;
		vtCommands->attribute(EventDot0 + i, FILL_ATTRIBUTE, row ? fill_for(row->colour) : FillWhite);
		vtCommands->string(EventTime0 + i, row ? to_latin1(row->time) : "", EventTime0_LEN);
		vtCommands->string(EventTitle0 + i, row ? to_latin1(row->title) : "", EventTitle0_LEN);
		vtCommands->string(EventDetail0 + i, row ? to_latin1(row->detail) : "", EventDetail0_LEN);
		vtCommands->string(EventActive0 + i, row && row->active ? "active" : "", EventActive0_LEN);
	}
}

void Application::update_vt_rate()
{
	if (!rateRefusal.empty() && isobus::SystemTiming::time_expired_ms(rateRefusedMs, RATE_REFUSAL_MS))
	{
		rateRefusal.clear();
	}
	const RateAssignmentSnapshot snapshot = tcServer->get_rate_assignments(vtUnits);
	const RateAssignmentRow *pressed = MaskRate == vtDataMask ? find_rate_row(snapshot, ratePressed) : nullptr;
	if (!pressed || pressed->hint.empty())
	{
		ratePressed = RateAssignmentRow();
	}
	const RatePage view = compute_rate_page(snapshot, ratePage, rateRefusal, pressed ? pressed->hint : std::string());
	ratePage = view.page;
	rateShown.resize(RATE_ROWS_PER_PAGE);
	for (std::uint16_t i = 0; i < RATE_ROWS_PER_PAGE; ++i)
	{
		if (i >= view.rows.size())
		{
			if (vtCommands->shown(RateRow0 + i, false))
			{
				rateShown[i] = RateAssignmentRow();
			}
			continue;
		}
		const RateRowText &row = view.rows[i];
		bool ok = vtCommands->shown(RateRow0 + i, true);
		ok &= vtCommands->string(RateElement0 + i, row.element, RateElement0_LEN);
		ok &= vtCommands->string(RateType0 + i, row.type, RateType0_LEN);
		ok &= vtCommands->string(RateSource0 + i, row.source, RateSource0_LEN);
		ok &= vtCommands->string(RateNow0 + i, row.now, RateNow0_LEN);
		if (ok)
		{
			rateShown[i] = snapshot.rows[view.page * RATE_ROWS_PER_PAGE + i];
		}
	}
	vtCommands->string(RateWarning, view.warning, RateWarning_LEN);
	vtCommands->string(RatePageText, std::to_string(view.page + 1) + " / " + std::to_string(view.pages), RatePageText_LEN);
	vtCommands->shown(RatePaging, view.pages > 1);
	vtCommands->shown(RateAskAgainGroup, view.canAskAgain);
}

void Application::update_vt_task()
{
	const TaskStore store = tcServer->get_task_store();
	const std::optional<ShownTask> shown = tcServer->shown_task();
	const auto implementName = [this](std::uint64_t name) {
		const auto found = implementSnapshots.find(name);
		return found != implementSnapshots.end() ? found->second.displayName : std::string();
	};
	const TaskPageInputs inputs{ implementName, tcServer->read_times(), std::time(nullptr) };
	const TaskPage view = compute_task_page(store, shown, inputs, taskPage);
	taskPage = view.page;
	vtCommands->string(TaskTitle, shorten(view.title, TaskTitle_LEN), TaskTitle_LEN);
	bool ok = vtCommands->string(TaskField, shorten(view.field, TaskField_LEN), TaskField_LEN);
	ok &= vtCommands->string(TaskState, shorten(view.state, TaskState_LEN), TaskState_LEN);
	vtCommands->string(TaskStarted, shorten(view.started, TaskStarted_LEN), TaskStarted_LEN);
	vtCommands->string(TaskImplement, shorten(view.implement, TaskImplement_LEN), TaskImplement_LEN);
	for (std::uint16_t i = 0; i < TASK_TOTALS_PER_PAGE; ++i)
	{
		const bool used = i < view.totals.size();
		vtCommands->shown(TaskTotalRow0 + i, used);
		if (used)
		{
			vtCommands->string(TaskTotal0 + i, shorten(view.totals[i].name, TaskTotal0_LEN), TaskTotal0_LEN);
			vtCommands->string(TaskValue0 + i, shorten(view.totals[i].value, TaskValue0_LEN), TaskValue0_LEN);
		}
	}
	vtCommands->string(TaskPageText, shorten(std::to_string(view.page + 1) + "/" + std::to_string(view.pages), TaskPageText_LEN), TaskPageText_LEN);
	vtCommands->shown(TaskPaging, view.pages > 1);
	vtCommands->shown(TaskListGroup, officeImport.get_current().has_value());
	ok &= vtCommands->shown(TaskFinishGroup, !view.finishButton.empty());
	if (!view.finishButton.empty())
	{
		ok &= vtCommands->string(TaskFinishText, view.finishButton, TaskFinishText_LEN);
	}
	const ImportStatus importStatus = import_status(officeFolderReady, is_field_open(), officeImportResult);
	vtCommands->string(TaskImportStatus, shorten(importStatus.text, TaskImportStatus_LEN), TaskImportStatus_LEN);
	// Only VTs from version 4 can disable a button, so it is greyed by its font
	vtCommands->attribute(TaskImportText, FONT_ATTRIBUTE, importStatus.enabled ? FontButtonOn : FontButtonOff);
	if (!ok)
	{
		return;
	}
	if (view.finishButton.empty())
	{
		taskShown.reset();
		return;
	}
	taskShown = shown;
	taskShownFinished = store.tasks[shown->index].finished;
	taskShownField = store.tasks[shown->index].field;
}

void Application::update_vt_task_list()
{
	if (!officeImport.get_current())
	{
		taskListVisit.reset();
		taskListShown.clear();
		return;
	}
	const TaskStore store = tcServer->get_task_store();
	const std::optional<Visit> visit = tcServer->current_visit();
	const std::vector<office_tasks::Offered> offered = offered_office_tasks(store);
	const TaskListPage view = compute_task_list(store, visit, offered, std::time(nullptr), taskListPage);
	taskListPage = view.page;
	vtCommands->string(TaskListTitle, shorten(view.title, TaskListTitle_LEN), TaskListTitle_LEN);
	if (vtCommands->string(TaskListWork, shorten(view.work, TaskListWork_LEN), TaskListWork_LEN))
	{
		if (taskListVisit != visit)
		{
			taskListChangedMs = isobus::SystemTiming::get_timestamp_ms();
		}
		taskListVisit = visit;
	}
	vtCommands->string(TaskListNoneState, shorten(view.noneState, TaskListNoneState_LEN), TaskListNoneState_LEN);
	vtCommands->shown(TaskListNoneGroup, view.canPick);
	taskListShown.resize(TASK_LIST_ROWS);
	const auto remember_row = [this](std::size_t i, const OfficeLink &link) {
		if (taskListShown[i].folder != link.folder || taskListShown[i].task != link.task)
		{
			taskListChangedMs = isobus::SystemTiming::get_timestamp_ms();
		}
		taskListShown[i] = link;
	};
	for (std::uint16_t i = 0; i < TASK_LIST_ROWS; ++i)
	{
		if (i >= view.rows.size())
		{
			if (vtCommands->shown(TaskListRow0 + i, false))
			{
				remember_row(i, OfficeLink());
			}
			continue;
		}
		const TaskListRow &row = view.rows[i];
		bool ok = vtCommands->shown(TaskListRow0 + i, true);
		ok &= vtCommands->string(TaskListName0 + i, shorten(row.name, TaskListName0_LEN), TaskListName0_LEN);
		ok &= vtCommands->string(TaskListField0 + i, shorten(row.field, TaskListField0_LEN), TaskListField0_LEN);
		ok &= vtCommands->string(TaskListState0 + i, shorten(row.state, TaskListState0_LEN), TaskListState0_LEN);
		if (ok)
		{
			remember_row(i, offered[view.page * TASK_LIST_ROWS + i].link);
		}
	}
	vtCommands->string(TaskListPageText, shorten(std::to_string(view.page + 1) + "/" + std::to_string(view.pages), TaskListPageText_LEN), TaskListPageText_LEN);
	vtCommands->shown(TaskListPaging, view.pages > 1);
}

void Application::update_vt_devices(const UiStatus &status, ClientMap &clients, const ClientState *implement)
{
	DevicesInputs in;
	if (tcCF && tcCF->get_address_valid())
	{
		in.tcAddress = tcCF->get_address();
	}
	if (tcCF)
	{
		in.tcFunctionInstance = tcCF->get_NAME().get_function_instance();
	}
	in.tcVersion = settings->get_tc_version();
	if (tecuClaimFailed)
	{
		in.tecu = OwnTecu::ClaimFailed;
	}
	else if (!speedMessagesInterface || !tecuCF || !tecuCF->get_address_valid())
	{
		// A claim is still running: at start-up, or after stepping down to a secondary
		in.tecu = OwnTecu::Claiming;
	}
	else if (TecuRole::Secondary == tecuRole)
	{
		// The tractor's own Tractor ECU leads; ours only sends what it lacks (ISO 11783-9 4.4.2.1)
		in.tecu = OwnTecu::Secondary;
		in.tecuAddress = tecuCF->get_address();
	}
	else
	{
		// Another Tractor ECU can take 240 from us after start-up; the interface stays, the address does not
		const bool holds240 = tecuCF && tecuCF->get_address_valid() && PRIMARY_TECU_ADDRESS == tecuCF->get_address();
		in.tecu = holds240 ? OwnTecu::Running : OwnTecu::LostAddress;
	}
	in.speedText = format_speed(lastSpeedValue);
	const auto vt = vtClient->get_partner_control_function();
	if (vt && vt->get_address_valid())
	{
		in.vtAddress = vt->get_address();
	}
	in.vtVersion = vt_version_text(*vtClient);
	in.vtScreen = "Screen " + std::to_string(vtClient->get_number_x_pixels()) + " × " + std::to_string(vtClient->get_number_y_pixels()) + " · " + std::to_string(vtClient->get_number_virtual_softkeys()) + " soft keys";

	for (auto &[client, state] : clients)
	{
		if (!client || !client->get_address_valid())
		{
			continue;
		}
		ImplementEntry entry;
		entry.address = client->get_address();
		entry.name = derive_implement_details(state).displayName;
		entry.deviceClass = client->get_NAME().get_device_class();
		entry.sections = state.get_number_of_sections();
		const auto device = state.get_pool().get_object_by_index(0);
		if (device && isobus::task_controller_object::ObjectTypes::Device == device->get_object_type())
		{
			entry.software = std::static_pointer_cast<isobus::task_controller_object::DeviceObject>(device)->get_software_version();
			// Fixed-width texts come padded, with spaces or zero bytes
			entry.software.erase(entry.software.find_last_not_of(std::string(" \0", 2)) + 1);
		}
		// The section control status is worked out for the implement the other pages show
		if (implement == &state && UiColour::Red == status.sectionControl.colour)
		{
			entry.fault = status.sectionControl.text;
		}
		in.implements.push_back(entry);
	}
	for (const auto &cf : isobus::CANNetworkManager::CANNetwork.get_control_functions(false))
	{
		if (!cf || !cf->get_address_valid() || isobus::ControlFunction::Type::Internal == cf->get_type())
		{
			continue;
		}
		const isobus::NAME name = cf->get_NAME();
		in.others.push_back({ cf->get_address(), name.get_function_code(), name.get_function_instance(), name.get_device_class(), name.get_manufacturer_code(), name.get_industry_group() });
	}

	const std::vector<DeviceRow> rows = device_rows(in);
	const std::size_t pages = device_page_count(rows.size());
	devicesPage %= pages;
	vtCommands->string(DevicesTitle, devices_title(devicesPage, pages), DevicesTitle_LEN);
	devicesShown.clear();
	for (std::size_t slot = 0; slot < DEVICE_ROWS_PER_PAGE; slot++)
	{
		const std::size_t index = devicesPage * DEVICE_ROWS_PER_PAGE + slot;
		const auto id = static_cast<std::uint16_t>(slot);
		if (index >= rows.size())
		{
			vtCommands->shown(DevButtonGroup0 + id, false);
			vtCommands->size(DevDot0 + id, 0, 0);
			vtCommands->number(DevPicture0 + id, 0xFFFF);
			vtCommands->string(DevName0 + id, "", DevName0_LEN);
			vtCommands->string(DevLineA0 + id, "", DevLineA0_LEN);
			vtCommands->string(DevLineB0 + id, "", DevLineB0_LEN);
			continue;
		}
		const DeviceRow &row = rows[index];
		devicesShown.push_back({ row.address, row.name, row.lineB });
		vtCommands->shown(DevButtonGroup0 + id, true);
		vtCommands->size(DevDot0 + id, 20, 20);
		vtCommands->attribute(DevDot0 + id, FILL_ATTRIBUTE, fill_for(row.colour));
		vtCommands->number(DevPicture0 + id, device_picture(row.picture));
		vtCommands->string(DevName0 + id, shorten(to_latin1(row.name), DevName0_LEN), DevName0_LEN);
		vtCommands->string(DevLineA0 + id, shorten(to_latin1(row.lineA), DevLineA0_LEN), DevLineA0_LEN);
		vtCommands->string(DevLineB0 + id, shorten(to_latin1(row.lineB), DevLineB0_LEN), DevLineB0_LEN);
	}
	// A separator is drawn below a row only when another row follows it
	for (std::size_t slot = 0; slot + 1 < DEVICE_ROWS_PER_PAGE; slot++)
	{
		const bool next = devicesPage * DEVICE_ROWS_PER_PAGE + slot + 1 < rows.size();
		vtCommands->size(DevSeparator0 + static_cast<std::uint16_t>(slot), next ? DEVICE_SEPARATOR_WIDTH : 0, 1);
	}
}

void Application::open_device_details(std::size_t row)
{
	if (row >= devicesShown.size() || !devicesShown[row].address)
	{
		return; // Our own Tractor ECU when it is off
	}
	for (const auto &cf : isobus::CANNetworkManager::CANNetwork.get_control_functions(false))
	{
		if (cf && cf->get_address_valid() && cf->get_address() == *devicesShown[row].address)
		{
			detailsName = cf->get_NAME().get_full_name();
			detailsTitle = devicesShown[row].name;
			detailsInfo = devicesShown[row].info;
			detailsPage = 0;
			vtDataMask = MaskDeviceDetails;
			busIdentityLogger->ask(cf);
			return;
		}
	}
}

void Application::update_vt_device_details(const ClientMap &clients)
{
	if (MaskDeviceDetails != vtDataMask)
	{
		return;
	}
	std::vector<DetailLine> details;
	const isobus::NAME name(detailsName);
	std::shared_ptr<isobus::ControlFunction> device;
	for (const auto &cf : isobus::CANNetworkManager::CANNetwork.get_control_functions(false))
	{
		if (cf && cf->get_address_valid() && cf->get_NAME().get_full_name() == detailsName)
		{
			device = cf;
		}
	}
	details.push_back({ "Status", device ? to_latin1(detailsInfo) : "Not on the bus any more" });
	if (device)
	{
		DeviceName decoded;
		decoded.address = device->get_address();
		decoded.fullName = detailsName;
		decoded.manufacturer = name.get_manufacturer_code();
		decoded.identity = name.get_identity_number();
		decoded.functionCode = name.get_function_code();
		decoded.functionInstance = name.get_function_instance();
		decoded.ecuInstance = name.get_ecu_instance();
		decoded.deviceClass = name.get_device_class();
		decoded.deviceClassInstance = name.get_device_class_instance();
		decoded.industryGroup = name.get_industry_group();
		decoded.canChangeAddress = name.get_arbitrary_address_capable();
		const std::vector<DetailLine> nameLines = name_details(decoded);
		details.insert(details.end(), nameLines.begin(), nameLines.end());
	}
	if (device && isobus::ControlFunction::Type::Internal == device->get_type())
	{
		details.push_back({ "Software", to_latin1("AOG Task Controller " + std::string(git_Describe())) });
	}
	else
	{
		for (const auto &answer : busIdentityLogger->answers(name))
		{
			details.push_back({ answer.label, answer.text });
		}
	}
	for (const auto &[client, state] : clients)
	{
		if (client && client->get_NAME().get_full_name() == detailsName)
		{
			const std::string track = track_level_text(state.get_supported_track_control_levels(), state.get_written_track_control_level(), state.is_track_negotiation_complete());
			if (!track.empty())
			{
				details.push_back({ "Track", track });
			}
		}
	}
	const std::vector<DetailLine> lines = wrap_details(details, DetailValue0_LEN);
	const std::size_t pages = detail_page_count(lines.size());
	detailsPage %= pages;
	vtCommands->string(DetailsTitle, shorten(details_title(to_latin1(detailsTitle)), DetailsTitle_LEN), DetailsTitle_LEN);
	vtCommands->string(DetailsPageText, pages > 1 ? std::to_string(detailsPage + 1) + "/" + std::to_string(pages) : "", DetailsPageText_LEN);
	vtCommands->shown(DetailsNextGroup, pages > 1);
	for (std::size_t slot = 0; slot < DETAIL_LINES_PER_PAGE; slot++)
	{
		const std::size_t index = detailsPage * DETAIL_LINES_PER_PAGE + slot;
		const DetailLine line = index < lines.size() ? lines[index] : DetailLine{};
		vtCommands->string(static_cast<std::uint16_t>(DetailLabel0 + slot), line.label, DetailLabel0_LEN);
		vtCommands->string(static_cast<std::uint16_t>(DetailValue0 + slot), line.text, DetailValue0_LEN);
	}
}

void Application::update_vt_settings()
{
	vtCommands->number(SetTcNumber, settings->get_tc_number());
	vtCommands->string(SetTcNumberDetail, bus_number_text(settings->get_tc_number(), tcNumberAtStart, static_cast<std::uint8_t>(tcCF->get_NAME().get_function_instance() + 1), settings->get_last_automatic_tc_number()), SetTcNumberDetail_LEN);
	vtCommands->number(SetScOnConnect, settings->is_section_control_on_connect());
	vtCommands->number(SetScOnField, settings->is_section_control_on_field_open());
	vtCommands->number(SetTecu, settings->is_tecu_enabled());
	vtCommands->number(SetNmea, settings->is_nmea_send_enabled());
	const bool tecuChanged = settings->get_tecu_number() != tecuNumberAtStart || settings->is_tecu_enabled() != tecuEnabledAtStart;
	const bool tecuRunning = tecuCF && tecuCF->get_address_valid();
	vtCommands->number(SetTecuNumber, settings->get_tecu_number());
	vtCommands->string(SetTecuDetail, tecu_setting_text(tecuChanged, tecuRunning ? std::optional<std::uint8_t>(tecuFunctionInstance + 1) : std::nullopt), SetTecuDetail_LEN);
	std::string hint = "Changes are saved straight away.";
	if (!developerRefusal.empty())
	{
		hint = developerRefusal;
	}
	else if (developerMode.is_on() && !(tecuCF && tecuCF->get_address_valid()))
	{
		hint = "No Tractor ECU: the test speed is not sent.";
	}
	vtCommands->string(SetHint, hint, SetHint_LEN);
	vtCommands->string(SetAbout1, to_latin1("AOG Task Controller " + std::string(git_Describe())), SetAbout1_LEN);
	vtCommands->string(SetAbout2, to_latin1("AgOpenGPS network " + subnet_text(settings->get_subnet()) + ".x · This PC " + (udpConnections->has_address_on_subnet() ? udpConnections->get_local_ip_address() : "not on it")), SetAbout2_LEN);
}
