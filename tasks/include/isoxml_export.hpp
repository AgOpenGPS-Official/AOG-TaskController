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
	/// @details The DVC elements in the store come from DeviceDescriptorObjectPool::generate_device_iso_xml(). The totals refer to
	/// them as DET-<device number * 10000 + element number>, where the device number is its position in the store, plus one.
	std::string task_data_xml(const TaskStore &store);

	/// @brief The structure label with its version 4 extension, which together identify a configuration: hex, last byte first
	/// @returns Empty when the pool has no device object
	std::string structure_label_hex(isobus::DeviceDescriptorObjectPool &pool);
}
