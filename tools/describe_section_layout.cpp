/**
 * @brief Prints the condensed-DDI owners and the fixed-geometry section grouping for captured binary DDOPs,
 * in the TC's section order. Usage: describe_section_layout <ddop file>...
 *
 * The unit tests for section_layout are in tests/section_layout_tests.cpp.
 */

#include "section_layout.hpp"

#include "isobus/isobus/isobus_device_descriptor_object_pool_helpers.hpp"

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <vector>

using section_layout::SectionGeometry;

static constexpr std::uint16_t DDI_SETPOINT_CONDENSED_1_16 = 290;
static constexpr std::uint16_t DDI_SETPOINT_CONDENSED_241_256 = 305;

static int describe_ddop(const char *path)
{
	std::ifstream file(path, std::ios::binary);
	std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
	isobus::DeviceDescriptorObjectPool pool;
	pool.set_task_controller_compatibility_level(3); // As MyTCServer::activate_object_pool() does
	if (data.empty() || !pool.deserialize_binary_object_pool(data.data(), static_cast<std::uint32_t>(data.size()), isobus::NAME(0)))
	{
		std::fprintf(stderr, "%s: cannot read DDOP\n", path);
		return 1;
	}
	std::vector<std::uint16_t> sections;
	std::vector<SectionGeometry> geometry;
	const auto implement = isobus::DeviceDescriptorObjectPoolHelper::get_implement_geometry(pool);
	auto add = [&](const isobus::DeviceDescriptorObjectPoolHelper::Section &section) {
		sections.push_back(section.elementNumber);
		geometry.push_back({ section.yOffset_mm.exists() ? std::optional<std::int32_t>(section.yOffset_mm.get()) : std::nullopt,
		                     section.width_mm.exists() ? std::optional<std::int32_t>(section.width_mm.get()) : std::nullopt });
	};
	for (const auto &boom : implement.booms)
	{
		for (const auto &subBoom : boom.subBooms)
		{
			for (const auto &section : subBoom.sections)
			{
				add(section);
			}
		}
		for (const auto &section : boom.sections)
		{
			add(section);
		}
	}
	std::printf("%s: %zu section(s)\n", path, sections.size());
	for (std::size_t i = 0; i < sections.size(); i++)
	{
		std::printf("  section %zu: element %u\n", i + 1, sections[i]);
	}
	const auto owners = section_layout::resolve_condensed_owners(pool, element_hierarchy::build_parent_map(pool), sections, DDI_SETPOINT_CONDENSED_1_16, DDI_SETPOINT_CONDENSED_241_256);
	std::printf("  %zu condensed owner(s)%s\n", owners.size(), owners.size() > 1 ? ", one setpoint each" : "");
	for (const auto &owner : owners)
	{
		std::printf("    element %u: sections %d-%d\n", owner.elementNumber, owner.firstSection + 1, owner.firstSection + owner.count);
	}
	const auto map = section_layout::group_overlapping_sections(geometry);
	std::printf("  fixed geometry gives %d AOG section(s)%s\n", map.numberOfAogSections, map.grouped ? " (grouped)" : "");
	return 0;
}

int main(int argc, char **argv)
{
	if (argc < 2)
	{
		std::fprintf(stderr, "Usage: %s <ddop file>...\n", argv[0]);
		return 2;
	}
	int result = 0;
	for (int i = 1; i < argc; i++)
	{
		result |= describe_ddop(argv[i]);
	}
	return result;
}
