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
#include <span>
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
     * @brief Handle address detection
     */
	void handle_address_detection();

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
	 * @brief Send a packet to a program on this PC (e.g. PGN 234 to AOG's loopback port 15555, as RateController does)
	 * @details Uses its own socket bound to 0.0.0.0: Windows refuses to send to a 127.x address from the main
	 * socket, which is bound to the LAN address ("The requested address is not valid in its context").
	 * @param port The destination port on 127.255.255.255
	 * @param src The source of the packet
	 * @param pgn The PGN of the packet
	 * @param data The data of the packet
	 * @return True if the packet was sent successfully, false otherwise
	 */
	bool send_to_loopback(std::uint16_t port, std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data);

	/**
	 * @brief The sender of the packet being handled (valid inside the packet callback)
	 * @return The sender's address and port
	 */
	udp::endpoint get_last_sender() const;

	/**
	 * @brief Get the IPv4 address used by the AOG UDP connection
	 * @return The bound address, or "not available" if the socket is not open
	 */
	std::string get_bound_ip_address() const;

private:
	static const std::size_t MAX_PACKET_SIZE = 512; // Mostly arbitrary, but should be large enough to hold any packet
	static const std::uint16_t PACKET_START = 0x8081; // Start of packet

	/**
     * @brief Get the local endpoint
     * @return The local endpoint
     */
	udp::endpoint get_local_endpoint() const;

	/**
      * @brief Calculate CRC for data
      * @param data The data to calculate the CRC for
      * @return The calculated CRC
      */
	std::uint8_t calculate_crc(std::span<std::uint8_t> data);

	/// @brief Builds a framed packet into txBuffer, returns its length
	std::size_t build_packet(std::array<std::uint8_t, 512> &txBuffer, std::uint8_t src, std::uint8_t pgn, std::span<std::uint8_t> data);

	PacketCallback packetCallback = nullptr;
	udp::endpoint lastSender; ///< Sender of the packet being handled by handle_incoming_packets
	std::shared_ptr<Settings> settings;
	udp::socket udpConnection;
	udp::socket udpConnectionAddressDetection;
	udp::socket udpConnectionLoopback; ///< For send_to_loopback(), opened on first use
};
