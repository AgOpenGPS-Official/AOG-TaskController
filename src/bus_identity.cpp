#include "bus_identity.hpp"

#include "tractor_facilities.hpp"

#include "isobus/isobus/can_general_parameter_group_numbers.hpp"
#include "isobus/isobus/can_network_manager.hpp"
#include "isobus/isobus/can_parameter_group_number_request_protocol.hpp"
#include "isobus/isobus/isobus_functionalities.hpp"
#include "isobus/utility/system_timing.hpp"

#include <algorithm>
#include <array>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <utility>

namespace
{
	using Functionality = isobus::ControlFunctionFunctionalities::Functionalities;
	using PGN = isobus::CANLibParameterGroupNumber;

	struct Item
	{
		std::uint32_t pgn;
		const char *label;
		const char *shortLabel; ///< For the VT, at most 13 characters
		std::string (*describe)(const std::vector<std::uint8_t> &);
		bool tractorEcuOnly;
	};

	const std::array<Item, 6> ITEMS = { {
		{ static_cast<std::uint32_t>(PGN::ControlFunctionFunctionalities), "Functionalities", "Supports", describe_functionalities, false },
		{ static_cast<std::uint32_t>(PGN::ProductIdentification), "Product", "Product", describe_product_identification, false },
		{ static_cast<std::uint32_t>(PGN::SoftwareIdentification), "Software", "Software", describe_software_identification, false },
		{ static_cast<std::uint32_t>(PGN::ECUIdentificationInformation), "ECU", "ECU", describe_ecu_identification, false },
		{ static_cast<std::uint32_t>(PGN::ISOBUSComplianceCertification), "Certification", "Certificate", describe_compliance_certification, false },
		{ TractorFacilities::PGN_TRACTOR_FACILITIES, "Tractor facilities", "Provides", describe_tractor_facilities, true },
	} };

	constexpr std::uint32_t ACKNOWLEDGE_PGN = static_cast<std::uint32_t>(PGN::Acknowledge);
	constexpr std::uint32_t PROCESS_DATA_PGN = static_cast<std::uint32_t>(PGN::ProcessData);

	std::string hex_bytes(const std::vector<std::uint8_t> &data, std::size_t begin, std::size_t end)
	{
		std::ostringstream text;
		text << std::hex << std::uppercase << std::setfill('0');
		for (std::size_t i = begin; i < end; i++)
		{
			text << (i > begin ? " " : "") << std::setw(2) << static_cast<int>(data[i]);
		}
		return text.str();
	}

	std::string raw(const std::vector<std::uint8_t> &data)
	{
		return "not understood: " + hex_bytes(data, 0, data.size());
	}

	/// The fields that end in "*", without the 0xFF padding after the last one. A last field without its "*" counts too.
	std::vector<std::string> split_fields(const std::vector<std::uint8_t> &data, std::size_t begin)
	{
		std::vector<std::string> fields;
		std::string field;
		std::size_t end = data.size();
		while ((end > begin) && (0xFF == data[end - 1]))
		{
			end--;
		}
		for (std::size_t i = begin; i < end; i++)
		{
			if ('*' == data[i])
			{
				fields.push_back(field);
				field.clear();
			}
			else
			{
				field += ((data[i] >= 0x20) && (data[i] < 0x7F)) ? static_cast<char>(data[i]) : '?';
			}
		}
		if (!field.empty())
		{
			fields.push_back(field);
		}
		return fields;
	}

	std::string labelled_fields(const std::vector<std::uint8_t> &data, const std::vector<std::string> &labels)
	{
		const std::vector<std::string> fields = split_fields(data, 0);
		std::string text;
		for (std::size_t i = 0; i < fields.size(); i++)
		{
			if (!fields[i].empty())
			{
				text += (text.empty() ? "" : ", ") + (i < labels.size() ? labels[i] : "field " + std::to_string(i + 1)) + " \"" + fields[i] + "\"";
			}
		}
		return text.empty() ? "empty" : text;
	}

	std::string functionality_name(std::uint8_t code)
	{
		switch (static_cast<Functionality>(code))
		{
			case Functionality::MinimumControlFunction:
				return "Minimum CF";
			case Functionality::UniversalTerminalServer:
				return "UT server";
			case Functionality::UniversalTerminalWorkingSet:
				return "UT working set";
			case Functionality::AuxOInputs:
				return "AUX-O inputs";
			case Functionality::AuxOFunctions:
				return "AUX-O functions";
			case Functionality::AuxNInputs:
				return "AUX-N inputs";
			case Functionality::AuxNFunctions:
				return "AUX-N functions";
			case Functionality::TaskControllerBasicServer:
				return "TC-BAS server";
			case Functionality::TaskControllerBasicClient:
				return "TC-BAS client";
			case Functionality::TaskControllerGeoServer:
				return "TC-GEO server";
			case Functionality::TaskControllerGeoClient:
				return "TC-GEO client";
			case Functionality::TaskControllerSectionControlServer:
				return "TC-SC server";
			case Functionality::TaskControllerSectionControlClient:
				return "TC-SC client";
			case Functionality::BasicTractorECUServer:
				return "TECU server";
			case Functionality::BasicTractorECUImplementClient:
				return "TECU client";
			case Functionality::TractorImplementManagementServer:
				return "TIM server";
			case Functionality::TractorImplementManagementClient:
				return "TIM client";
			case Functionality::FileServer:
				return "File server";
			case Functionality::FileServerClient:
				return "File server client";
			case Functionality::SequenceControllerServer:
				return "Sequence control server";
			case Functionality::SequenceControllerClient:
				return "Sequence control client";
			case Functionality::ShortcutButtonServer:
				return "Shortcut button server";
			case Functionality::ShortcutButtonClient:
				return "Shortcut button client";
			case Functionality::DiagnosticTool:
				return "Diagnostic tool";
			case Functionality::DataLoggerServer:
				return "Data logger server";
			case Functionality::DataLoggerClient:
				return "Data logger client";
			case Functionality::SystemInformationServer:
				return "System information server";
			case Functionality::TaskControllerTramlineServer:
				return "TC-TRACK server";
			case Functionality::TaskControllerTramlineClient:
				return "TC-TRACK client";
			default:
				return "functionality " + std::to_string(code);
		}
	}

	bool is_agricultural_function(const isobus::NAME &name, isobus::NAME::Function function)
	{
		// Function codes above 127 mean something else in other industry groups and device classes
		return (static_cast<std::uint8_t>(function) == name.get_function_code()) && (2 == name.get_industry_group()) && (0 == name.get_device_class());
	}

	std::string describe_name(const isobus::NAME &name, bool isTc)
	{
		std::ostringstream text;
		text << "function instance " << static_cast<int>(name.get_function_instance());
		if (isTc)
		{
			text << " (TC number " << static_cast<int>(name.get_function_instance()) + 1 << ")";
		}
		text << ", manufacturer " << name.get_manufacturer_code()
		     << ", identity " << name.get_identity_number()
		     << ", ECU instance " << static_cast<int>(name.get_ecu_instance())
		     << ", device class instance " << static_cast<int>(name.get_device_class_instance())
		     << ", " << (name.get_arbitrary_address_capable() ? "can" : "cannot") << " change its address"
		     << ", NAME " << std::hex << std::uppercase << std::setfill('0') << std::setw(16) << name.get_full_name();
		return text.str();
	}
} // namespace

std::string describe_functionalities(const std::vector<std::uint8_t> &data)
{
	// Byte 1 is 0xFF, byte 2 the number of functionalities; each one is its code, generation, number of option bytes
	// and the option bytes
	if (data.size() < 2)
	{
		return raw(data);
	}
	std::string text;
	std::size_t at = 2;
	for (std::size_t i = 0; i < data[1]; i++)
	{
		if ((at + 3 > data.size()) || (at + 3 + data[at + 2] > data.size()))
		{
			return raw(data);
		}
		const std::uint8_t code = data[at];
		const std::size_t options = data[at + 2];
		text += (text.empty() ? "" : ", ") + functionality_name(code) + " gen " + std::to_string(data[at + 1]);
		if ((static_cast<std::uint8_t>(Functionality::TaskControllerSectionControlServer) == code) && (2 == options))
		{
			text += " (" + std::to_string(data[at + 3]) + " booms, " + std::to_string(data[at + 4]) + " sections)";
		}
		else if (options > 0)
		{
			text += " (options " + hex_bytes(data, at + 3, at + 3 + options) + ")";
		}
		at += 3 + options;
	}
	return text.empty() ? "none" : text;
}

std::string describe_product_identification(const std::vector<std::uint8_t> &data)
{
	return labelled_fields(data, { "code", "brand", "model" });
}

std::string describe_software_identification(const std::vector<std::uint8_t> &data)
{
	if (data.empty())
	{
		return raw(data);
	}
	std::string text;
	for (const std::string &field : split_fields(data, 1)) // byte 1 is the number of fields
	{
		text += (text.empty() ? "\"" : ", \"") + field + "\"";
	}
	return text.empty() ? "empty" : text;
}

std::string describe_ecu_identification(const std::vector<std::uint8_t> &data)
{
	return labelled_fields(data, { "part number", "serial number", "location", "type", "manufacturer", "hardware ID" });
}

std::string describe_compliance_certification(const std::vector<std::uint8_t> &data)
{
	if (data.size() < 8)
	{
		return raw(data);
	}
	constexpr std::uint8_t YEAR_NOT_AVAILABLE = 0x3F;
	const std::uint8_t year = data[0] & 0x3F;
	const int revision = (data[0] >> 6) | ((data[1] & 0x01) << 2) | (((data[1] >> 3) & 0x03) << 3);
	const int laboratoryType = (data[1] >> 1) & 0x03;
	constexpr int NOT_CERTIFIED = 3;
	if ((YEAR_NOT_AVAILABLE == year) && (NOT_CERTIFIED == laboratoryType))
	{
		return "not certified";
	}
	const int laboratory = (data[1] >> 5) | (data[2] << 3);
	const int reference = data[6] | (data[7] << 8);
	static const std::array<const char *, 4> LABORATORY_TYPES = { "self-certified or a non-certified laboratory", "AEF certified laboratory", "self-certified, based on an existing certification", "not certified" };
	return (YEAR_NOT_AVAILABLE == year ? std::string("no test year") : "test protocol " + std::to_string(2000 + year)) + ", revision " + std::to_string(revision) +
	  ", " + LABORATORY_TYPES[static_cast<std::size_t>(laboratoryType)] + ", laboratory " + std::to_string(laboratory) + ", reference " + std::to_string(reference);
}

std::string describe_tractor_facilities(const std::vector<std::uint8_t> &data)
{
	std::array<std::uint8_t, 8> payload{};
	if (data.size() != payload.size())
	{
		return raw(data);
	}
	std::copy(data.begin(), data.end(), payload.begin());
	const Facilities facilities = decode_facilities(payload);

	static const std::vector<std::pair<bool Facilities::*, const char *>> NAMES = {
		{ &Facilities::groundBasedSpeed, "ground speed" },
		{ &Facilities::groundBasedDistance, "ground distance" },
		{ &Facilities::groundBasedDirection, "ground direction" },
		{ &Facilities::wheelBasedSpeed, "wheel speed" },
		{ &Facilities::wheelBasedDistance, "wheel distance" },
		{ &Facilities::wheelBasedDirection, "wheel direction" },
		{ &Facilities::selectedSpeed, "selected speed" },
		{ &Facilities::selectedSpeedControl, "selected speed control" },
		{ &Facilities::directionControl, "direction control" },
		{ &Facilities::engineSpeed, "engine speed" },
		{ &Facilities::powerKeySwitch, "key switch" },
		{ &Facilities::powerMaxTime, "maximum time of tractor power" },
		{ &Facilities::powerMaintain, "maintain power" },
		{ &Facilities::rearHitchPosition, "rear hitch position" },
		{ &Facilities::rearHitchInWork, "rear hitch in work" },
		{ &Facilities::rearHitchPositionCommand, "rear hitch command" },
		{ &Facilities::rearDraft, "rear draft" },
		{ &Facilities::rearPtoShaftSpeed, "rear PTO speed" },
		{ &Facilities::rearPtoShaftEngagement, "rear PTO engagement" },
		{ &Facilities::rearPtoSpeedCommand, "rear PTO speed command" },
		{ &Facilities::rearPtoEngagementCommand, "rear PTO engagement command" },
		{ &Facilities::frontHitchPosition, "front hitch position" },
		{ &Facilities::frontHitchInWork, "front hitch in work" },
		{ &Facilities::frontHitchPositionCommand, "front hitch command" },
		{ &Facilities::frontDraft, "front draft" },
		{ &Facilities::frontPtoShaftSpeed, "front PTO speed" },
		{ &Facilities::frontPtoShaftEngagement, "front PTO engagement" },
		{ &Facilities::frontPtoSpeedCommand, "front PTO speed command" },
		{ &Facilities::frontPtoEngagementCommand, "front PTO engagement command" },
		{ &Facilities::estimatedValveStatus, "valve status" },
		{ &Facilities::auxiliaryValveCommands, "valve commands" },
		{ &Facilities::limitRequestStatusReporting, "limit status" },
		{ &Facilities::minimalLighting, "minimal lighting" },
		{ &Facilities::fullImplementLighting, "full lighting" },
		{ &Facilities::operatorExternalLightControls, "external light controls" },
		{ &Facilities::navigationalPositionData, "position" },
		{ &Facilities::navigationalHighOutputPosition, "high output position" },
		{ &Facilities::navigationalPseudoRangeNoise, "pseudo-range noise" },
		{ &Facilities::timeDate, "time and date" },
		{ &Facilities::languageCommandStorage, "language storage" },
	};
	std::string text = 0 == facilities.tecuClass ? "class not given" : "class " + std::to_string(facilities.tecuClass);
	for (const auto &[member, name] : NAMES)
	{
		if (facilities.*member)
		{
			text += std::string(", ") + name;
		}
	}
	return text + " (" + hex_bytes(data, 0, data.size()) + ")";
}

BusIdentityLogger::BusIdentityLogger(std::shared_ptr<isobus::InternalControlFunction> requester, LineSink sink) :
  requester(std::move(requester)), sink(std::move(sink))
{
	auto &network = isobus::CANNetworkManager::CANNetwork;
	for (const Item &item : ITEMS)
	{
		network.add_any_control_function_parameter_group_number_callback(item.pgn, on_message, this);
	}
	network.add_any_control_function_parameter_group_number_callback(ACKNOWLEDGE_PGN, on_message, this);
	network.add_any_control_function_parameter_group_number_callback(PROCESS_DATA_PGN, on_message, this);
}

BusIdentityLogger::~BusIdentityLogger()
{
	auto &network = isobus::CANNetworkManager::CANNetwork;
	for (const Item &item : ITEMS)
	{
		network.remove_any_control_function_parameter_group_number_callback(item.pgn, on_message, this);
	}
	network.remove_any_control_function_parameter_group_number_callback(ACKNOWLEDGE_PGN, on_message, this);
	network.remove_any_control_function_parameter_group_number_callback(PROCESS_DATA_PGN, on_message, this);
}

void BusIdentityLogger::on_message(const isobus::CANMessage &message, void *parent)
{
	auto *self = static_cast<BusIdentityLogger *>(parent);
	const auto source = message.get_source_control_function();
	const auto &data = message.get_data();
	if (!source)
	{
		return;
	}
	const std::uint64_t name = source->get_NAME().get_full_name();
	const std::uint32_t pgn = message.get_identifier().get_parameter_group_number();

	std::lock_guard<std::mutex> lock(self->mutex);
	if (PROCESS_DATA_PGN == pgn)
	{
		constexpr std::uint8_t TC_STATUS = 0x0E;
		const auto watch = self->watchedTcs.find(name);
		if ((watch != self->watchedTcs.end()) && !data.empty() && (TC_STATUS == (data[0] & 0x0F)))
		{
			watch->second.seen = true;
		}
		return;
	}
	if (!self->pending || (self->pending->name != name))
	{
		return;
	}
	if (ACKNOWLEDGE_PGN == pgn)
	{
		if (data.size() < 8)
		{
			return;
		}
		const std::uint32_t acknowledged = data[5] | (static_cast<std::uint32_t>(data[6]) << 8) | (static_cast<std::uint32_t>(data[7]) << 16);
		if (acknowledged == self->pending->pgn)
		{
			switch (data[0])
			{
				case 1:
					self->pending->refusal = "not supported (NACK)";
					break;
				case 2:
					self->pending->refusal = "access denied";
					break;
				case 3:
					self->pending->refusal = "cannot respond";
					break;
				default:
					break;
			}
		}
	}
	else if (pgn == self->pending->pgn)
	{
		self->pending->answer = data;
	}
}

void BusIdentityLogger::find_devices()
{
	for (const auto &controlFunction : isobus::CANNetworkManager::CANNetwork.get_control_functions(false))
	{
		if (!controlFunction || !controlFunction->get_address_valid() || (isobus::ControlFunction::Type::Internal == controlFunction->get_type()))
		{
			continue;
		}
		const isobus::NAME name = controlFunction->get_NAME();
		if (name.get_full_name() == requester->get_NAME().get_full_name())
		{
			continue;
		}
		const Kind kind = kind_of(name);
		if ((Kind::Other == kind) || (std::find(knownDevices.begin(), knownDevices.end(), name.get_full_name()) != knownDevices.end()))
		{
			continue;
		}
		knownDevices.push_back(name.get_full_name());
		const bool isTc = Kind::TaskController == kind;
		Device device;
		device.controlFunction = controlFunction;
		device.kind = kind;
		// Logged now, so that a short log has at least this
		sink(title(device) + ": " + describe_name(name, isTc));
		if (!is_queued(name.get_full_name())) // The operator can have opened it already
		{
			queue.push_back(std::move(device));
		}
		if (isTc)
		{
			std::lock_guard<std::mutex> lock(mutex);
			watchedTcs[name.get_full_name()].sinceMs = isobus::SystemTiming::get_timestamp_ms();
		}
	}
}

void BusIdentityLogger::report_tc_status()
{
	std::vector<std::string> lines;
	{
		std::lock_guard<std::mutex> lock(mutex);
		for (auto &[fullName, watch] : watchedTcs)
		{
			bool &reported = watch.seen ? watch.seenReported : watch.missingReported;
			if (reported || (!watch.seen && !isobus::SystemTiming::time_expired_ms(watch.sinceMs, STATUS_WAIT_MS)))
			{
				continue;
			}
			reported = true;
			const isobus::NAME name(fullName);
			lines.push_back("Task controller number " + std::to_string(name.get_function_instance() + 1) + " of manufacturer " + std::to_string(name.get_manufacturer_code()) +
			                (watch.seen ? " sends TC Status: implements can connect to it" : " has sent no TC Status for " + std::to_string(STATUS_WAIT_MS / 1000) + " s: implements cannot connect to it"));
		}
	}
	for (const std::string &line : lines)
	{
		sink(line);
	}
}

BusIdentityLogger::Kind BusIdentityLogger::kind_of(const isobus::NAME &name)
{
	if (is_agricultural_function(name, isobus::NAME::Function::TaskController))
	{
		return Kind::TaskController;
	}
	return is_agricultural_function(name, isobus::NAME::Function::TractorECU) ? Kind::TractorEcu : Kind::Other;
}

std::string BusIdentityLogger::title(const Device &device)
{
	const char *kind = "Device";
	if (Kind::Other != device.kind)
	{
		kind = Kind::TaskController == device.kind ? "Task controller" : "Tractor ECU";
	}
	return std::string(kind) + " at address " + std::to_string(device.controlFunction->get_address());
}

bool BusIdentityLogger::is_queued(std::uint64_t name) const
{
	return std::any_of(queue.begin(), queue.end(), [name](const Device &device) { return device.controlFunction->get_NAME().get_full_name() == name; });
}

void BusIdentityLogger::ask(const std::shared_ptr<isobus::ControlFunction> &controlFunction)
{
	if (!controlFunction || isobus::ControlFunction::Type::Internal == controlFunction->get_type())
	{
		return;
	}
	const std::uint64_t name = controlFunction->get_NAME().get_full_name();
	if (!queue.empty() && queue.front().controlFunction->get_NAME().get_full_name() == name)
	{
		return;
	}
	const auto queued = std::find_if(queue.begin(), queue.end(), [name](const Device &device) { return device.controlFunction->get_NAME().get_full_name() == name; });
	Device device;
	if (queued != queue.end())
	{
		device = std::move(*queued);
		queue.erase(queued);
	}
	else if (texts.count(name) > 0 && 0 == silent.count(name))
	{
		return; // It has answered everything
	}
	else
	{
		device.controlFunction = controlFunction;
		device.kind = kind_of(controlFunction->get_NAME());
	}
	{
		// The device being asked now sends its request again when it is its turn
		std::lock_guard<std::mutex> lock(mutex);
		if (pending)
		{
			pending.reset();
			if (!queue.empty() && queue.front().attempts > 0)
			{
				queue.front().attempts--;
			}
		}
	}
	silent.erase(name);
	queue.push_front(std::move(device));
}

std::vector<BusIdentityLogger::Answer> BusIdentityLogger::answers(const isobus::NAME &device) const
{
	const std::uint64_t name = device.get_full_name();
	const auto known = texts.find(name);
	const bool queued = is_queued(name);
	std::vector<Answer> result;
	for (std::size_t i = 0; i < ITEMS.size(); i++)
	{
		if (ITEMS[i].tractorEcuOnly && Kind::TractorEcu != kind_of(device))
		{
			continue;
		}
		std::string text = queued ? "asking..." : "not asked";
		if (known != texts.end() && known->second.count(i) > 0)
		{
			text = known->second.at(i);
		}
		result.push_back({ ITEMS[i].shortLabel, text });
	}
	return result;
}

void BusIdentityLogger::finish_item(Device &device, const std::string &text, bool answered)
{
	const std::uint64_t name = device.controlFunction->get_NAME().get_full_name();
	auto &known = texts[name];
	if (!answered)
	{
		silent.insert(name);
		known.emplace(device.item, text); // Keeps an earlier answer
	}
	else
	{
		known[device.item] = text;
	}
	device.lines.push_back(std::string("  ") + ITEMS[device.item].label + ": " + text);
	device.item++;
	device.attempts = 0;
}

void BusIdentityLogger::advance(Device &device)
{
	std::optional<PendingRequest> request;
	{
		std::lock_guard<std::mutex> lock(mutex);
		if (pending && !pending->answer && pending->refusal.empty() && !isobus::SystemTiming::time_expired_ms(pending->sentMs, ANSWER_TIMEOUT_MS))
		{
			return; // still waiting
		}
		request = std::exchange(pending, std::nullopt);
	}

	if (request)
	{
		if (request->answer)
		{
			finish_item(device, ITEMS[device.item].describe(*request->answer), true);
		}
		else if (!request->refusal.empty())
		{
			finish_item(device, request->refusal, true);
		}
		else if (device.attempts >= MAX_ATTEMPTS)
		{
			finish_item(device, "no answer", false);
		}
	}

	while ((device.item < ITEMS.size()) && ITEMS[device.item].tractorEcuOnly && Kind::TractorEcu != device.kind)
	{
		device.item++;
	}
	if (device.item >= ITEMS.size())
	{
		return;
	}

	PendingRequest next;
	next.name = device.controlFunction->get_NAME().get_full_name();
	next.pgn = ITEMS[device.item].pgn;
	next.sentMs = isobus::SystemTiming::get_timestamp_ms();
	{
		// Before sending: the answer can come in on the stack's thread before the send returns
		std::lock_guard<std::mutex> lock(mutex);
		pending = next;
	}
	device.attempts++;
	// A failed send counts as an attempt too, and is retried after the timeout
	isobus::ParameterGroupNumberRequestProtocol::request_parameter_group_number(next.pgn, requester, device.controlFunction);
}

void BusIdentityLogger::update()
{
	if (!requester || !requester->get_address_valid())
	{
		return;
	}
	if (!lastScanMs || isobus::SystemTiming::time_expired_ms(*lastScanMs, SCAN_INTERVAL_MS))
	{
		lastScanMs = isobus::SystemTiming::get_timestamp_ms();
		find_devices();
		report_tc_status();
	}
	if (queue.empty())
	{
		return;
	}

	Device &device = queue.front();
	advance(device);
	if (device.item >= ITEMS.size())
	{
		sink(title(device) + " answered:");
		for (const std::string &line : device.lines)
		{
			sink(line);
		}
		queue.pop_front();
	}
}
