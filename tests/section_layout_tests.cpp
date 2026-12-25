/**
 * @brief Unit tests for section_layout: condensed-DDI owners per boom and grouping of overlapping sections.
 *
 * The pools model the two layouts an RDS Artemis seeder controller uploads for three dispensers on one
 * working width: three Functions with one Section each, or ("linked") one Function with three Sections.
 */

#include "section_layout.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

namespace
{
	using Element = isobus::task_controller_object::DeviceElementObject;
	using section_layout::group_overlapping_sections;

	constexpr std::uint16_t DDI_SETPOINT_CONDENSED_1_16 = 290;
	constexpr std::uint16_t DDI_SETPOINT_CONDENSED_241_256 = 305;

	std::shared_ptr<Element> element_by_id(isobus::DeviceDescriptorObjectPool &pool, std::uint16_t objectId)
	{
		return std::static_pointer_cast<Element>(pool.get_object_by_id(objectId));
	}

	// Device element 0 (object 1); Functions as elements 2.. (objects 3..); Sections as elements 6.. (objects 100..).
	// Each Function links DDI 290 / 161, so each is a condensed owner. sectionsPerFunction lists the Sections per Function.
	bool build_seeder_pool(isobus::DeviceDescriptorObjectPool &pool, const std::vector<int> &sectionsPerFunction)
	{
		bool ok = pool.add_device("Seeder", "1", "0", "SEED", {}, {}, 0);
		ok = ok && pool.add_device_element("Device", 0, 0, Element::Type::Device, 1);
		ok = ok && pool.add_device_process_data("Sections Set", DDI_SETPOINT_CONDENSED_1_16, 0xFFFF, 0x02, 0, 504);
		ok = ok && pool.add_device_process_data("Sections Actual", 161, 0xFFFF, 0x01, 0x09, 503);

		std::uint16_t sectionElement = 6;
		std::uint16_t sectionObject = 100;
		for (std::size_t f = 0; f < sectionsPerFunction.size(); f++)
		{
			const auto functionElement = static_cast<std::uint16_t>(2 + f);
			const auto functionObject = static_cast<std::uint16_t>(3 + f);
			ok = ok && pool.add_device_element("Seeder", functionElement, 1, Element::Type::Function, functionObject);
			if (!ok)
			{
				return false;
			}
			element_by_id(pool, functionObject)->add_reference_to_child_object(503);
			element_by_id(pool, functionObject)->add_reference_to_child_object(504);
			for (int s = 0; s < sectionsPerFunction[f]; s++)
			{
				ok = ok && pool.add_device_element("Section", sectionElement++, functionObject, Element::Type::Section, sectionObject++);
			}
		}
		return ok;
	}

	std::vector<std::uint16_t> section_elements(std::size_t count)
	{
		std::vector<std::uint16_t> elements;
		for (std::size_t i = 0; i < count; i++)
		{
			elements.push_back(static_cast<std::uint16_t>(6 + i));
		}
		return elements;
	}

	std::vector<section_layout::CondensedOwner> owners_of(isobus::DeviceDescriptorObjectPool &pool, std::size_t sections)
	{
		return section_layout::resolve_condensed_owners(pool, element_hierarchy::build_parent_map(pool), section_elements(sections), DDI_SETPOINT_CONDENSED_1_16, DDI_SETPOINT_CONDENSED_241_256);
	}
} // namespace

TEST(SectionLayoutOwners, OneOwnerPerFunction)
{
	isobus::DeviceDescriptorObjectPool pool;
	ASSERT_TRUE(build_seeder_pool(pool, { 1, 1, 1 }));
	const auto owners = owners_of(pool, 3);

	ASSERT_EQ(3u, owners.size()) << "three Functions with their own DDI 290 give three owners";
	for (std::size_t i = 0; i < owners.size(); i++)
	{
		EXPECT_EQ(2 + i, owners[i].elementNumber) << "owner " << i << " is the Function element";
		EXPECT_EQ(i, owners[i].firstSection) << "owner " << i << " starts at its own section";
		EXPECT_EQ(1, owners[i].count) << "owner " << i << " has one section";
	}
}

TEST(SectionLayoutOwners, LinkedLayoutHasOneOwner)
{
	isobus::DeviceDescriptorObjectPool pool;
	ASSERT_TRUE(build_seeder_pool(pool, { 3 }));
	const auto owners = owners_of(pool, 3);

	ASSERT_EQ(1u, owners.size()) << "one Function with three Sections gives one owner";
	EXPECT_EQ(2, owners[0].elementNumber);
	EXPECT_EQ(3, owners[0].count) << "the one owner has all three sections";
}

TEST(SectionLayoutOwners, MixedSectionCounts)
{
	isobus::DeviceDescriptorObjectPool pool;
	ASSERT_TRUE(build_seeder_pool(pool, { 1, 2 }));
	const auto owners = owners_of(pool, 3);

	ASSERT_EQ(2u, owners.size());
	EXPECT_EQ(1, owners[1].firstSection) << "second owner has sections 2-3";
	EXPECT_EQ(2, owners[1].count);
}

// A single-boom sprayer that puts DDI 290 on the device element: one owner, element 0
TEST(SectionLayoutOwners, OwnerOnDeviceElementOwnsEverySection)
{
	isobus::DeviceDescriptorObjectPool pool;
	bool ok = pool.add_device("Sprayer", "1", "0", "SPRAY", {}, {}, 0);
	ok = ok && pool.add_device_element("Device", 0, 0, Element::Type::Device, 1);
	ok = ok && pool.add_device_process_data("Sections Set", DDI_SETPOINT_CONDENSED_1_16, 0xFFFF, 0x02, 0, 504);
	ok = ok && pool.add_device_element("Boom", 1, 1, Element::Type::Function, 3);
	ok = ok && pool.add_device_element("Section", 6, 3, Element::Type::Section, 100);
	ok = ok && pool.add_device_element("Section", 7, 3, Element::Type::Section, 101);
	ASSERT_TRUE(ok);
	element_by_id(pool, 1)->add_reference_to_child_object(504);
	const auto owners = owners_of(pool, 2);

	ASSERT_EQ(1u, owners.size());
	EXPECT_EQ(0, owners[0].elementNumber);
	EXPECT_EQ(2, owners[0].count);
}

TEST(SectionLayoutOwners, NoElementWithDdi290GivesNoOwners)
{
	isobus::DeviceDescriptorObjectPool pool;
	bool ok = pool.add_device("Bare", "1", "0", "BARE", {}, {}, 0);
	ok = ok && pool.add_device_element("Device", 0, 0, Element::Type::Device, 1);
	ok = ok && pool.add_device_element("Section", 6, 1, Element::Type::Section, 100);
	ASSERT_TRUE(ok);

	EXPECT_TRUE(owners_of(pool, 1).empty());
}

// The seeder pool links DDI 161 read-only (properties 0x01): it reports, but cannot be commanded
TEST(SectionLayoutOwners, ReadOnlyActualIsNotACommandTarget)
{
	isobus::DeviceDescriptorObjectPool pool;
	ASSERT_TRUE(build_seeder_pool(pool, { 1, 1, 1 }));
	const auto parents = element_hierarchy::build_parent_map(pool);

	EXPECT_EQ(3u, section_layout::resolve_condensed_owners(pool, parents, section_elements(3), 161, 176).size())
	  << "any linked DDI 161 counts when settability is not asked for";
	EXPECT_TRUE(section_layout::resolve_condensed_owners(pool, parents, section_elements(3), 161, 176, true).empty())
	  << "a read-only DDI 161 is not a command target";
	EXPECT_EQ(3u, section_layout::resolve_condensed_owners(pool, parents, section_elements(3), DDI_SETPOINT_CONDENSED_1_16, DDI_SETPOINT_CONDENSED_241_256, true).size())
	  << "a settable DDI 290 still is";
}

TEST(SectionLayoutGrouping, DispensersOnOneWidthAreOneAogSection)
{
	const auto map = group_overlapping_sections({ { 0, 3000 }, { 0, 3000 }, { 5, 3004 } });

	EXPECT_TRUE(map.grouped);
	EXPECT_EQ(1, map.numberOfAogSections);
	EXPECT_EQ(std::vector<std::uint8_t>({ 0, 0, 0 }), map.aogSectionForSection);
}

TEST(SectionLayoutGrouping, SideBySideSectionsStaySeparate)
{
	const auto map = group_overlapping_sections({ { -1000, 1000 }, { 0, 1000 }, { 1000, 1000 } });

	EXPECT_FALSE(map.grouped);
	EXPECT_EQ(3, map.numberOfAogSections);
	EXPECT_EQ(std::vector<std::uint8_t>({ 0, 1, 2 }), map.aogSectionForSection);
}

TEST(SectionLayoutGrouping, TwoProductsOverTwoSectionsFollowTheirStrip)
{
	const auto map = group_overlapping_sections({ { -500, 1000 }, { 500, 1000 }, { -500, 1000 }, { 500, 1000 } });

	EXPECT_EQ(2, map.numberOfAogSections);
	EXPECT_EQ(std::vector<std::uint8_t>({ 0, 1, 0, 1 }), map.aogSectionForSection);
}

TEST(SectionLayoutGrouping, UnknownOffsetKeepsIdentityMapping)
{
	const auto map = group_overlapping_sections({ { 0, 3000 }, { std::nullopt, 3000 } });

	EXPECT_FALSE(map.grouped);
	EXPECT_EQ(2, map.numberOfAogSections);
}

TEST(SectionLayoutGrouping, ZeroWidthsKeepIdentityMapping)
{
	const auto map = group_overlapping_sections({ { 0, 0 }, { 0, 0 } });

	EXPECT_FALSE(map.grouped) << "zero widths (unfilled DDOP) keep the identity mapping";
	EXPECT_EQ(2, map.numberOfAogSections);
}

TEST(SectionLayoutGrouping, SameCentreDifferentWidthStaysSeparate)
{
	EXPECT_FALSE(group_overlapping_sections({ { 0, 3000 }, { 0, 1500 } }).grouped);
}

// Offsets at the ends of the int32 range differ by more than an int32 holds
TEST(SectionLayoutGrouping, Int32ExtremesDoNotWrapIntoOneSection)
{
	const auto map = group_overlapping_sections({ { INT32_MIN, 3000 }, { INT32_MAX, 3000 }, { 0, INT32_MAX }, { 0, 1 } });

	EXPECT_FALSE(map.grouped);
	EXPECT_EQ(4, map.numberOfAogSections);
}
