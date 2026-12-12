/**
 * @file vt_command_cache.hpp
 * @brief Sends VT commands only when the value differs from what the stack last queued
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include "isobus/isobus/isobus_virtual_terminal_client.hpp"

/// Caches what the stack queued. The VT's reply never reaches us, so a value the VT rejects is not sent again until it
/// changes. A send the stack could not queue is tried again.
template<typename Cache, typename Key, typename Value, typename Send>
bool send_if_changed(Cache &cache, const Key &key, const Value &value, Send &&send)
{
	const auto cached = cache.find(key);
	if (cached != cache.end() && cached->second == value)
	{
		return true;
	}
	if (!send())
	{
		return false;
	}
	cache[key] = value;
	return true;
}

class VtCommandCache
{
public:
	VtCommandCache(std::shared_ptr<isobus::VirtualTerminalClient> client, std::uint16_t workingSet);

	/// Each sender returns true when the stack queued the command, now or before
	/// @param latin1 ISO 8859-1 bytes, cut to the capacity of the VT object
	bool string(std::uint16_t id, const std::string &latin1, std::size_t capacity);
	bool number(std::uint16_t id, std::uint32_t value);
	bool attribute(std::uint16_t id, std::uint8_t aid, std::uint32_t value);
	/// Working Set objects take only Change Background Colour, not Change Attribute
	bool background(std::uint16_t id, std::uint8_t colour);
	bool position(std::uint16_t id, std::uint16_t parent, std::int16_t x, std::int16_t y);
	bool size(std::uint16_t id, std::uint16_t w, std::uint16_t h);
	bool shown(std::uint16_t id, bool visible);
	bool active_mask(std::uint16_t mask);
	bool soft_key_mask(std::uint16_t dataMask, std::uint16_t softKeyMask);

	/// Records a value the VT already shows without sending it
	void remember_number(std::uint16_t id, std::uint32_t value);
	void remember_string(std::uint16_t id, const std::string &text);
	void reset();
	bool empty() const; ///< True until a number was sent or remembered since construction or reset()

private:
	std::shared_ptr<isobus::VirtualTerminalClient> client;
	std::uint16_t workingSet;
	std::map<std::uint16_t, std::string> strings;
	std::map<std::uint16_t, std::uint32_t> numbers;
	std::map<std::uint32_t, std::uint32_t> attributes; ///< Key: id << 8 | attribute id
	std::map<std::uint16_t, std::uint8_t> backgrounds;
	std::map<std::uint32_t, std::uint32_t> positions; ///< Key: id << 16 | parent, value: x << 16 | y
	std::map<std::uint16_t, std::uint32_t> sizes; ///< Value: width << 16 | height
	std::map<std::uint16_t, bool> visibility;
	std::map<std::uint16_t, std::uint16_t> softKeyMasks; ///< Key: data mask
	std::uint16_t activeMask = 0; ///< 0 = not sent yet
};
