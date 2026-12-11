/**
 * @author Daan Steenbergen
 * @brief UDP connections to communicate with AgOpenGPS
 * @version 0.1
 * @date 2025-1-14
 *
 * @copyright 2025 Daan Steenbergen
 */

#pragma once

#include <array>
#include <boost/asio.hpp>
#include <chrono>
#include <optional>
#include <set>
#include <span>
#include <vector>
#include "settings.hpp"

using boost::asio::ip::udp;

/// @brief A callback interface for handling incoming packets
/// @param src The source of the packet
/// @param pgn The PGN of the packet
/// @param data The data of the packet
using PacketCallback = std::function<void(std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data)>;

/// @brief UDP connections to communicate with AgOpenGPS
class UdpConnections
{
public:
	/**
      * @brief Construct a new UDPConnections object
      * @param settings The settings to use
      * @param ioContext The IO context to use
      */
	UdpConnections(std::shared_ptr<Settings> settings, boost::asio::io_context &ioContext);

	/**
      * @brief Set packet handler
      * @param packetCallback The callback to use for incoming packets
      */
	void set_packet_handler(PacketCallback packetCallback);

	/**
     * @brief Open the UDP connections
     * @param endpoint The endpoint to open the connection on
     * @return True if the connections were opened successfully, false otherwise
     */
	bool open();

	/**
     * @brief Close the UDP connections
     */
	void close();

	/**
     * @brief Handle incoming packets
     */
	void handle_incoming_packets();

	/**
     * @brief Send packet to AOG
     * @param src The source of the packet
     * @param pgn The PGN of the packet
     * @param data The data of the packet
     * @return True if the packet was sent successfully, false otherwise
     */
	bool send(std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data);

	/**
	 * @brief Send a packet to one endpoint instead of the broadcast (e.g. a reply to RateController)
	 * @param endpoint Where to send it
	 * @param src The source of the packet
	 * @param pgn The PGN of the packet
	 * @param data The data of the packet
	 * @return True if the packet was sent successfully, false otherwise
	 */
	bool send_to(const udp::endpoint &endpoint, std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data);

	/**
	 * @brief The sender of the packet being handled (valid inside the packet callback)
	 * @return The sender's address and port
	 */
	udp::endpoint get_last_sender() const;

	/**
	 * @brief Get the local IPv4 address on the AOG subnet
	 * @return The address, 127.0.0.1 when no interface matches the subnet, or "not available" if the socket is not open
	 */
	std::string get_local_ip_address() const;

	/**
	 * @brief Whether this PC has an IPv4 address on the AOG subnet
	 * @return True if one was found at the last refresh
	 */
	bool has_address_on_subnet() const;

	/**
	 * @brief Get the address to show for this PC
	 * @return The address on the AOG subnet, else the first other address of this PC, else an empty string
	 */
	std::string get_pc_address() const;

	/**
	 * @brief Get the last sender whose packets were dropped for being outside the subnet
	 * @return Its address, or an empty string if none was dropped since the subnet last changed
	 */
	std::string get_ignored_sender() const;

private:
	static const std::size_t MAX_PACKET_SIZE = 512; // Mostly arbitrary, but should be large enough to hold any packet
	static const std::size_t MAX_DATAGRAMS_PER_UPDATE = 16; // Drains AgIO's backlog without letting a flood stall the rest of update()

	/**
     * @brief List this PC's addresses and pick the one on the configured subnet
     *
     * Sets localAddress to 127.0.0.1 when none matches. Logs when the result changed since the last call.
     */
	void refresh_local_address();

	/**
     * @brief Whether packets from this address are passed on: loopback, or inside the configured /24
     * @param address The sender's address
     * @return True if the sender is trusted
     */
	bool is_trusted_sender(const boost::asio::ip::address_v4 &address) const;

	/**
     * @brief Adopt the subnet announced by AgIO (PGN 0xC9)
     * @param src The source of the packet
     * @param data The data of the packet
     */
	void handle_subnet_packet(std::uint8_t src, std::span<std::uint8_t> data);

	/// @brief Builds a framed packet into txBuffer, returns its length
	std::size_t build_packet(std::array<std::uint8_t, 512> &txBuffer, std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data);

	PacketCallback packetCallback = nullptr;
	udp::endpoint lastSender; ///< Sender of the packet being handled by handle_incoming_packets
	std::shared_ptr<Settings> settings;
	udp::socket udpConnection;
	boost::asio::ip::address_v4 localAddress;
	std::vector<boost::asio::ip::address_v4> pcAddresses;
	std::set<boost::asio::ip::address_v4> ignoredSenders;
	std::optional<boost::asio::ip::address_v4> lastIgnoredSender;
	std::chrono::steady_clock::time_point lastTrustedPacket;
	std::chrono::steady_clock::time_point lastRefresh;
};
