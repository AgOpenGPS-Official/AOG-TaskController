/**
 * @author Daan Steenbergen
 * @brief UDP connections to communicate with AgOpenGPS
 * @version 0.1
 * @date 2025-1-14
 *
 * @copyright 2025 Daan Steenbergen
 */

#include "udp_connections.hpp"
#include <algorithm>
#include <cassert>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "aog_packet_parser.hpp"
#include "logging_utils.hpp"

#if !defined(_WIN32)
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#else
#include <mstcpip.h> // SIO_UDP_CONNRESET
#endif

// Windows reports an ICMP "port unreachable" for an earlier send (e.g. PGN 0xF5 to a RateController that has
// closed) as WSAECONNRESET on the socket's next receive, logged once a second as "An existing connection was
// forcibly closed by the remote host". UDP has no connection, so that report is switched off.
static void disable_udp_connection_reset(boost::asio::ip::udp::socket &socket)
{
#if defined(_WIN32)
	BOOL report = FALSE;
	DWORD bytesReturned = 0;
	WSAIoctl(socket.native_handle(), SIO_UDP_CONNRESET, &report, sizeof(report), nullptr, 0, &bytesReturned, nullptr, nullptr);
#else
	(void)socket;
#endif
}

UdpConnections::UdpConnections(std::shared_ptr<Settings> settings, boost::asio::io_context &ioContext) :
  settings(settings),
  udpConnection(ioContext)
{
	assert(settings && "Settings must not be null");
}

void UdpConnections::set_packet_handler(PacketCallback packetCallback)
{
	this->packetCallback = packetCallback;
}

bool UdpConnections::open()
{
	udpConnection.open(udp::v4());
	udpConnection.set_option(boost::asio::socket_base::broadcast(true));
	udpConnection.set_option(boost::asio::socket_base::reuse_address(true));
	udpConnection.non_blocking(true);
	disable_udp_connection_reset(udpConnection);
	// Wildcard bind: on Linux a socket bound to the LAN address never receives <subnet>.255 broadcasts or 127.0.0.1 traffic
	udpConnection.bind(udp::endpoint(boost::asio::ip::address_v4::any(), 8888));
	localAddress = get_local_address();

	return true;
}

void UdpConnections::close()
{
	udpConnection.close();
}

namespace
{
	/// Bytes of a datagram shown in the log when it is not (only) AOG packets
	constexpr std::size_t MAX_LOGGED_DATAGRAM_BYTES = 64;

	/// @brief Hex dump with a "|" where parsing stopped, then the printable characters (others as ".")
	std::string describe_datagram(std::span<std::uint8_t> datagram, std::size_t stopOffset)
	{
		const std::size_t count = std::min(datagram.size(), MAX_LOGGED_DATAGRAM_BYTES);
		std::ostringstream hex;
		std::string text;
		hex << std::hex << std::setfill('0');
		for (std::size_t i = 0; i < count; i++)
		{
			hex << ((i == stopOffset) ? ((0 == i) ? "| " : " | ") : ((0 == i) ? "" : " ")) << std::setw(2) << static_cast<int>(datagram[i]);
			text += ((datagram[i] >= 0x20) && (datagram[i] < 0x7F)) ? static_cast<char>(datagram[i]) : '.';
		}
		if (count < datagram.size())
		{
			hex << " ...";
		}
		return hex.str() + "  \"" + text + "\"";
	}

	void log_parse_stop(const udp::endpoint &sender, std::span<std::uint8_t> datagram, const aog_packet::ParseResult &result)
	{
		if (aog_packet::ParseStop::Complete == result.stop)
		{
			return;
		}

		const char *reason = "Unknown start of message";
		if (aog_packet::ParseStop::Truncated == result.stop)
		{
			reason = "Truncated AOG packet";
		}
		else if (aog_packet::ParseStop::BadCrc == result.stop)
		{
			reason = "Bad CRC in AOG packet";
		}

		const std::size_t dropped = datagram.size() - result.offset;
		log() << reason << " from " << sender.address().to_string() << ":" << sender.port()
		      << " (dropped " << dropped << " of " << datagram.size() << " bytes): "
		      << describe_datagram(datagram, result.offset) << std::endl;
	}
}

void UdpConnections::handle_incoming_packets()
{
	static std::array<std::uint8_t, MAX_PACKET_SIZE> rxBuffer;

	for (std::size_t i = 0; i < MAX_DATAGRAMS_PER_UPDATE; i++)
	{
		boost::system::error_code error_code;
		udp::endpoint sender_endpoint;
		const std::size_t bytesReceived = udpConnection.receive_from(boost::asio::buffer(rxBuffer), sender_endpoint, 0, error_code);

		if (error_code == boost::asio::error::would_block)
		{
			return;
		}
		if (error_code)
		{
			log() << "Error while receiving data: " << error_code.message() << std::endl;
			return;
		}

		const auto senderAddress = sender_endpoint.address().to_v4();
		lastSender = sender_endpoint; // for replies from the packet callback (get_last_sender)
		const std::span<std::uint8_t> datagram(rxBuffer.data(), bytesReceived);
		const auto result = aog_packet::parse_datagram(datagram, [&](std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data) {
			// 0xC9 is taken from any sender: AgIO broadcasts it from every NIC, so it often comes from outside the current subnet
			if (0xC9 == pgn)
			{
				handle_subnet_packet(src, data);
			}
			else if (is_trusted_sender(senderAddress))
			{
				if (packetCallback)
				{
					packetCallback(src, pgn, data);
				}
			}
			else if (ignoredSenders.insert(senderAddress).second)
			{
				log() << "Ignoring AOG packets from " << senderAddress.to_string() << ": not loopback and not on the subnet "
				      << settings->get_subnet_string() << std::endl;
			}
		});
		// Parse errors from senders we ignore would only be LAN noise
		if (is_trusted_sender(senderAddress))
		{
			log_parse_stop(sender_endpoint, datagram, result);
		}
	}
}

bool UdpConnections::send(std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data)
{
	std::array<std::uint8_t, 512> txBuffer;
	std::size_t index = 0;

	txBuffer[index++] = aog_packet::START_HIGH;
	txBuffer[index++] = aog_packet::START_LOW;
	txBuffer[index++] = src;
	txBuffer[index++] = pgn;
	txBuffer[index++] = data.size();
	std::copy(data.begin(), data.end(), txBuffer.begin() + index);
	index += data.size();

	txBuffer[index] = aog_packet::crc({ txBuffer.data() + 2, index - 2 });

	const auto subnet = settings->get_subnet();
	const boost::asio::ip::address_v4 broadcast_address = boost::asio::ip::make_address_v4(std::to_string(subnet[0]) + "." +
	                                                                                       std::to_string(subnet[1]) + "." +
	                                                                                       std::to_string(subnet[2]) + ".255");

	const udp::endpoint broadcast_endpoint(broadcast_address, 9999);
	try
	{
		udpConnection.send_to(boost::asio::buffer(txBuffer, index + 1), broadcast_endpoint);
	}
	catch (const boost::system::system_error &)
	{
		// Probably wrong subnet, ignore
		return false;
	}
	return true;
}

std::string UdpConnections::get_local_ip_address() const
{
	if (!udpConnection.is_open())
	{
		return "not available";
	}
	return localAddress.to_string();
}

boost::asio::ip::address_v4 UdpConnections::get_local_address() const
{
	const auto subnet = settings->get_subnet();

#if !defined(_WIN32)
	// On POSIX, enumerate live interfaces via getifaddrs(3). The hostname-based
	// resolver below only returns whatever the resolver maps the hostname to
	// (e.g. 127.0.1.1 on stock Ubuntu), which never matches a LAN subnet.
	{
		struct ifaddrs *ifaList = nullptr;
		if (getifaddrs(&ifaList) == 0)
		{
			std::cout << "Available IP addresses (getifaddrs):" << std::endl;
			for (struct ifaddrs *ifa = ifaList; ifa != nullptr; ifa = ifa->ifa_next)
			{
				if (ifa->ifa_addr == nullptr || ifa->ifa_addr->sa_family != AF_INET)
				{
					continue;
				}
				auto *sin = reinterpret_cast<struct sockaddr_in *>(ifa->ifa_addr);
				char buf[INET_ADDRSTRLEN] = { 0 };
				inet_ntop(AF_INET, &sin->sin_addr, buf, sizeof(buf));
				std::cout << "- " << ifa->ifa_name << " " << buf << std::endl;

				auto raw = ntohl(sin->sin_addr.s_addr);
				std::array<std::uint8_t, 4> octets = {
					static_cast<std::uint8_t>((raw >> 24) & 0xFF),
					static_cast<std::uint8_t>((raw >> 16) & 0xFF),
					static_cast<std::uint8_t>((raw >> 8) & 0xFF),
					static_cast<std::uint8_t>(raw & 0xFF),
				};
				if (std::equal(subnet.begin(), subnet.begin() + 3, octets.begin()))
				{
					std::cout << "Found local endpoint address " << buf << ", which matches the subnet " << settings->get_subnet_string() << std::endl;
					freeifaddrs(ifaList);
					return boost::asio::ip::make_address_v4(buf);
				}
			}
			freeifaddrs(ifaList);
		}
	}
#endif

	try
	{
		boost::asio::io_context io_context;
		boost::asio::ip::tcp::resolver resolver(io_context);
		auto endpoints = resolver.resolve(boost::asio::ip::host_name(), "");

		std::cout << "Available IP addresses (resolver):" << std::endl;
		for (const auto &endpoint : endpoints)
		{
			const auto &addr = endpoint.endpoint().address();
			std::cout << "- " << addr.to_string() << std::endl;

			if (addr.is_v4())
			{
				auto octets = addr.to_v4().to_bytes();
				if (std::equal(subnet.begin(), subnet.begin() + 3, octets.begin()))
				{
					std::cout << "Found local endpoint address " << addr.to_string() << ", which matches the subnet " << settings->get_subnet_string() << std::endl;
					return addr.to_v4();
				}
			}
		}
	}
	catch (const std::exception &e)
	{
		std::cout << "Error: " << e.what() << std::endl;
	}

	std::cout << "No suitable IP address found that matches the subnet " << settings->get_subnet_string() << ", using loopback address.\n";
	return boost::asio::ip::address_v4::loopback();
}

bool UdpConnections::is_trusted_sender(const boost::asio::ip::address_v4 &address) const
{
	const auto subnet = settings->get_subnet();
	const auto octets = address.to_bytes();
	return address.is_loopback() || std::equal(subnet.begin(), subnet.begin() + 3, octets.begin());
}

void UdpConnections::handle_subnet_packet(std::uint8_t src, std::span<std::uint8_t> data)
{
	// AgIO (source 0x7F) sends 0xC9 0xC9 IP0 IP1 IP2
	if ((0x7F != src) || (5 != data.size()) || (0xC9 != data[0]) || (0xC9 != data[1]))
	{
		return;
	}

	const std::array<std::uint8_t, 3> subnet = { data[2], data[3], data[4] };
	if (!settings->set_subnet(subnet))
	{
		log() << "Could not save the subnet from AOG to settings.json" << std::endl;
	}
	localAddress = get_local_address();
	ignoredSenders.clear();
	log() << "Subnet from AOG: " << int(subnet[0]) << "." << int(subnet[1]) << "." << int(subnet[2])
	      << ", local address " << localAddress.to_string() << std::endl;
}

std::size_t UdpConnections::build_packet(std::array<std::uint8_t, 512> &txBuffer, std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data)
{
	std::size_t index = 0;
	txBuffer[index++] = aog_packet::START_HIGH;
	txBuffer[index++] = aog_packet::START_LOW;
	txBuffer[index++] = src;
	txBuffer[index++] = pgn;
	txBuffer[index++] = static_cast<std::uint8_t>(data.size());
	std::copy(data.begin(), data.end(), txBuffer.begin() + index);
	index += data.size();
	txBuffer[index] = aog_packet::crc({ txBuffer.data() + 2, index - 2 });
	return index + 1;
}

bool UdpConnections::send_to(const udp::endpoint &endpoint, std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data)
{
	bool result = true;
	std::array<std::uint8_t, 512> txBuffer;
	const std::size_t length = build_packet(txBuffer, src, pgn, data);
	boost::system::error_code errorCode;
	udpConnection.send_to(boost::asio::buffer(txBuffer, length), endpoint, 0, errorCode);
	if (errorCode)
	{
		result = false; // e.g. the receiver has gone; the caller sends again later
	}
	return result;
}

udp::endpoint UdpConnections::get_last_sender() const
{
	return lastSender;
}
