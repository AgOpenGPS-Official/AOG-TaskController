/**
 * @brief Unit tests for element_hierarchy, the parent lookup behind ClientState::is_element_or_parent_off().
 */

#include "element_hierarchy.hpp"

#include <gtest/gtest.h>

#include <set>

using Element = isobus::task_controller_object::DeviceElementObject;

namespace
{
	// Device -> root element 0 -> boom 1 -> sections 2 and 3. As in a real pool, the hierarchy is only
	// in the parent object IDs: no element lists another element as a child.
	class BoomPool : public testing::Test
	{
	protected:
		void SetUp() override
		{
			bool ok = pool.add_device("Sprayer", "1", "SN1", "SPRAY", {}, {}, 0x1234);
			ok = ok && pool.add_device_element("Root", 0, 0, Element::Type::Device, 1);
			ok = ok && pool.add_device_element("Section 2", 2, 10, Element::Type::Section, 20);
			ok = ok && pool.add_device_element("Section 3", 3, 10, Element::Type::Section, 21);
			ok = ok && pool.add_device_element("Boom", 1, 1, Element::Type::Function, 10);
			ok = ok && pool.add_device_process_data("Actual Work State", 141, 0xFFFF, 0, 0, 30);
			// Parent points at process data, not an element: such an element has no parent entry.
			ok = ok && pool.add_device_element("Orphan", 7, 30, Element::Type::Unit, 40);
			ASSERT_TRUE(ok) << "boom pool builds";
			parents = element_hierarchy::build_parent_map(pool);
		}

		static auto off(std::set<std::uint16_t> elements)
		{
			return [elements](std::uint16_t element) { return elements.count(element) > 0; };
		}

		isobus::DeviceDescriptorObjectPool pool;
		element_hierarchy::ParentMap parents;
	};
} // namespace

TEST_F(BoomPool, ParentsComeFromParentObjectIds)
{
	EXPECT_EQ(3u, parents.size()) << "only elements under another element get an entry";
	EXPECT_EQ(1, parents.at(2)) << "section 2 -> boom 1";
	EXPECT_EQ(1, parents.at(3)) << "section 3 -> boom 1";
	EXPECT_EQ(0, parents.at(1)) << "boom 1 -> root 0";
	EXPECT_EQ(0u, parents.count(0)) << "root element's parent is the Device object, not an element";
	EXPECT_EQ(0u, parents.count(7)) << "element whose parent is not an element has no entry";
}

TEST_F(BoomPool, ChainVisitsTheElementAndItsAncestors)
{
	std::set<std::uint16_t> visited;
	element_hierarchy::any_in_chain(parents, 2, [&](std::uint16_t element) {
		visited.insert(element);
		return false;
	});
	EXPECT_EQ((std::set<std::uint16_t>{ 2, 1, 0 }), visited);
}

TEST_F(BoomPool, RootOffTurnsTheSectionOff)
{
	EXPECT_TRUE(element_hierarchy::any_in_chain(parents, 2, off({ 0 })));
}

TEST_F(BoomPool, BoomOffTurnsTheSectionOff)
{
	EXPECT_TRUE(element_hierarchy::any_in_chain(parents, 2, off({ 1 })));
}

TEST_F(BoomPool, SiblingSectionOffLeavesTheSectionOn)
{
	EXPECT_FALSE(element_hierarchy::any_in_chain(parents, 2, off({ 3 })));
}

TEST_F(BoomPool, ChildSectionOffLeavesTheBoomOn)
{
	EXPECT_FALSE(element_hierarchy::any_in_chain(parents, 1, off({ 2 })));
}

TEST_F(BoomPool, UnknownElementStillChecksItself)
{
	EXPECT_TRUE(element_hierarchy::any_in_chain(parents, 99, off({ 99 })));
}

TEST(ElementHierarchy, ParentCycleTerminates)
{
	isobus::DeviceDescriptorObjectPool pool;
	bool ok = pool.add_device("Broken", "1", "SN1", "BRKN", {}, {}, 0x1234);
	ok = ok && pool.add_device_element("A", 5, 51, Element::Type::Function, 50);
	ok = ok && pool.add_device_element("B", 6, 50, Element::Type::Function, 51);
	ASSERT_TRUE(ok) << "cyclic pool builds";
	const auto parents = element_hierarchy::build_parent_map(pool);

	int calls = 0;
	const bool result = element_hierarchy::any_in_chain(parents, 5, [&](std::uint16_t) {
		++calls;
		return false;
	});
	EXPECT_FALSE(result) << "cycle with nothing off reports on";
	EXPECT_LE(calls, 3) << "cycle is cut off after parents.size() + 1 elements";
}
