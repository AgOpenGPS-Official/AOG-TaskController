#include "vt_command_cache.hpp"

#include "logging_utils.hpp"

#include <utility>

namespace
{
	/// Caches only what the VT accepted, so a refused send is tried again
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
} // namespace

VtCommandCache::VtCommandCache(std::shared_ptr<isobus::VirtualTerminalClient> client, std::uint16_t workingSet) :
  client(std::move(client)),
  workingSet(workingSet)
{
}

bool VtCommandCache::string(std::uint16_t id, const std::string &latin1, std::size_t capacity)
{
	const std::string text = latin1.substr(0, capacity);
	return send_if_changed(strings, id, text, [&] { return client->send_change_string_value(id, text); });
}

bool VtCommandCache::number(std::uint16_t id, std::uint32_t value)
{
	return send_if_changed(numbers, id, value, [&] { return client->send_change_numeric_value(id, value); });
}

bool VtCommandCache::attribute(std::uint16_t id, std::uint8_t aid, std::uint32_t value)
{
	return send_if_changed(attributes, (static_cast<std::uint32_t>(id) << 8) | aid, value, [&] { return client->send_change_attribute(id, aid, value); });
}

bool VtCommandCache::position(std::uint16_t id, std::uint16_t parent, std::int16_t x, std::int16_t y)
{
	const std::uint32_t packed = (static_cast<std::uint32_t>(static_cast<std::uint16_t>(x)) << 16) | static_cast<std::uint16_t>(y);
	return send_if_changed(positions, (static_cast<std::uint32_t>(id) << 16) | parent, packed, [&] {
		return client->send_change_child_position(id, parent, static_cast<std::uint16_t>(x), static_cast<std::uint16_t>(y), true);
	});
}

bool VtCommandCache::size(std::uint16_t id, std::uint16_t w, std::uint16_t h)
{
	return send_if_changed(sizes, id, (static_cast<std::uint32_t>(w) << 16) | h, [&] { return client->send_change_size_command(id, w, h, true); });
}

bool VtCommandCache::shown(std::uint16_t id, bool visible)
{
	return send_if_changed(visibility, id, visible, [&] {
		return client->send_hide_show_object(id, visible ? isobus::VirtualTerminalClient::HideShowObjectCommand::ShowObject : isobus::VirtualTerminalClient::HideShowObjectCommand::HideObject);
	});
}

bool VtCommandCache::active_mask(std::uint16_t mask)
{
	if (activeMask == mask)
	{
		return true;
	}
	if (!client->send_change_active_mask(workingSet, mask))
	{
		return false;
	}
	activeMask = mask;
	log("VT") << "Showing mask " << mask << std::endl;
	return true;
}

void VtCommandCache::remember_number(std::uint16_t id, std::uint32_t value)
{
	numbers[id] = value;
}

void VtCommandCache::remember_string(std::uint16_t id, const std::string &text)
{
	strings[id] = text;
}

void VtCommandCache::reset()
{
	strings.clear();
	numbers.clear();
	attributes.clear();
	positions.clear();
	sizes.clear();
	visibility.clear();
	activeMask = 0;
}

bool VtCommandCache::empty() const
{
	return numbers.empty();
}
