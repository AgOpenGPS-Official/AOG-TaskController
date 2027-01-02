/**
 * @brief Asks every other Task Controller and Tractor ECU on the bus, once per run, who it is and what it supports,
 *        and writes the answers to the log.
 *
 * A tractor's own TC or TECU changes how implements behave with ours, and a log is often all we get to see of a machine.
 */
#pragma once

#include "isobus/isobus/can_NAME.hpp"
#include "isobus/isobus/can_control_function.hpp"
#include "isobus/isobus/can_internal_control_function.hpp"
#include "isobus/isobus/can_message.hpp"

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

/// @name Answers as one line of printable ASCII. A malformed answer is shown as its raw bytes.
/// @{
std::string describe_functionalities(const std::vector<std::uint8_t> &data); ///< PGN 64654, ISO 11783-12
std::string describe_product_identification(const std::vector<std::uint8_t> &data); ///< PGN 64653, ISO 11783-12
std::string describe_software_identification(const std::vector<std::uint8_t> &data); ///< PGN 65242
std::string describe_ecu_identification(const std::vector<std::uint8_t> &data); ///< PGN 64965
std::string describe_compliance_certification(const std::vector<std::uint8_t> &data); ///< PGN 64834, ISO 11783-7
std::string describe_tractor_facilities(const std::vector<std::uint8_t> &data); ///< PGN 65033, ISO 11783-7
/// @}

/// @brief Sends the requests one at a time, so that they add little to the bus load and no answer that takes a transport
/// session collides with another one.
class BusIdentityLogger
{
public:
	using LineSink = std::function<void(const std::string &)>;

	static constexpr std::uint32_t ANSWER_TIMEOUT_MS = 3000; ///< Long enough for an answer in several frames
	static constexpr std::uint8_t MAX_ATTEMPTS = 2;
	static constexpr std::uint32_t SCAN_INTERVAL_MS = 1000;
	/// A TC sends its status every 2 s, but only starts 6 s after claiming its address (ISO 11783-10 6.6.1)
	static constexpr std::uint32_t STATUS_WAIT_MS = 15000;

	/// @param requester the control function the requests come from
	/// @param sink takes the lines to log
	BusIdentityLogger(std::shared_ptr<isobus::InternalControlFunction> requester, LineSink sink);
	~BusIdentityLogger();
	BusIdentityLogger(const BusIdentityLogger &) = delete;
	BusIdentityLogger &operator=(const BusIdentityLogger &) = delete;

	/// @brief Looks for new devices, sends the next request and logs what has come in. Call from the main loop.
	void update();

private:
	struct Device
	{
		std::shared_ptr<isobus::ControlFunction> controlFunction;
		bool isTc = false;
		std::size_t item = 0; ///< The request it is at
		std::uint8_t attempts = 0; ///< Sent for this item
		std::vector<std::string> lines;
	};

	struct TcStatusWatch
	{
		std::uint32_t sinceMs = 0;
		bool seen = false;
		bool seenReported = false;
		bool missingReported = false;
	};

	struct PendingRequest
	{
		std::uint64_t name = 0;
		std::uint32_t pgn = 0;
		std::uint32_t sentMs = 0;
		std::optional<std::vector<std::uint8_t>> answer;
		std::string refusal; ///< Set by an Acknowledgement other than ACK
	};

	static void on_message(const isobus::CANMessage &message, void *parent); ///< Runs on the stack's thread
	void find_devices();
	void report_tc_status();
	void advance(Device &device);
	void finish_item(Device &device, const std::string &text);

	std::shared_ptr<isobus::InternalControlFunction> requester;
	LineSink sink;
	std::deque<Device> queue; ///< The first one is being asked
	std::map<std::uint64_t, TcStatusWatch> watchedTcs; ///< By NAME, guarded by mutex
	std::vector<std::uint64_t> knownDevices; ///< NAMEs asked in this run, or waiting in the queue
	std::optional<PendingRequest> pending; ///< Guarded by mutex
	std::optional<std::uint32_t> lastScanMs;
	std::mutex mutex;
};
