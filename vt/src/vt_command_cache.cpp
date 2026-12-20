#include "vt_command_cache.hpp"

#include "logging_utils.hpp"

#include <utility>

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

bool VtCommandCache::background(std::uint16_t id, std::uint8_t colour)
{
	return send_if_changed(backgrounds, id, colour, [&] { return client->send_change_background_colour(id, colour); });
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

bool VtCommandCache::soft_key_mask(std::uint16_t dataMask, std::uint16_t softKeyMask)
{
	return send_if_changed(softKeyMasks, dataMask, softKeyMask, [&] { return client->send_change_softkey_mask(isobus::VirtualTerminalClient::MaskType::DataMask, dataMask, softKeyMask); });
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
	backgrounds.clear();
	positions.clear();
	sizes.clear();
	visibility.clear();
	softKeyMasks.clear();
	activeMask = 0;
}

bool VtCommandCache::empty() const
{
	return numbers.empty();
}
