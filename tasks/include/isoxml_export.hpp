/**
 * @file isoxml_export.hpp
 * @brief Builds the ISOXML text of the devices and tasks kept in a TaskStore.
 */
#pragma once

#include "isobus/isobus/isobus_device_descriptor_object_pool.hpp"
#include "task_store.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

namespace isoxml
{
	/// @brief A device's DVC element, from its DDOP
	/// @param deviceNumber 1 for the first device: DVC-<n>, and its elements are DET-<n * 10000 + element number>
	/// @returns Empty when the pool has no device object
	std::string device_xml(isobus::DeviceDescriptorObjectPool &pool, std::uint64_t clientName, std::size_t deviceNumber);

	std::string task_data_xml(const TaskStore &store);

	/// @brief The structure label with its version 4 extension, which together identify a configuration: hex, last byte first
	/// @returns Empty when the pool has no device object
	std::string structure_label_hex(isobus::DeviceDescriptorObjectPool &pool);
}
