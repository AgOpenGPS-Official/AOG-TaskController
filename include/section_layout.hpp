/**
 * @brief How an implement's sections map onto condensed-DDI owner elements and onto AOG's sections
 *
 * Pure functions, so they can be tested against sample DDOPs without a bus.
 */

#pragma once

#include "element_hierarchy.hpp"
#include "isobus/isobus/isobus_device_descriptor_object_pool.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace section_layout
{
	/// @brief An element that carries condensed section DDIs (e.g. DDI 290 / 161) for a run of sections.
	/// @details ISO 11783-10 numbers the sections of a condensed DDI within the element that carries it.
	/// An implement with several booms (e.g. one Function per product) has one owner per boom, each with
	/// its own section 1.
	struct CondensedOwner
	{
		std::uint16_t elementNumber = 0; ///< Element carrying the condensed DDIs
		std::uint8_t firstSection = 0; ///< Index of its first section in the TC's flat section list
		std::uint8_t count = 0; ///< Number of consecutive sections it owns
		bool hasSetpointWorkState = false; ///< Whether the element has a settable DDI 289 (Setpoint Work State) of its own
	};

	/// @brief Whether an element links a process data object with a DDI in [firstDdi, lastDdi]
	/// @param requireSettable Only count process data the TC may set (needed when the range is DDI 161+, whose
	/// read-only form only reports and cannot be commanded)
	inline bool element_links_ddi(isobus::DeviceDescriptorObjectPool &pool, const isobus::task_controller_object::DeviceElementObject &element, std::uint16_t firstDdi, std::uint16_t lastDdi, bool requireSettable = false)
	{
		using isobus::task_controller_object::DeviceProcessDataObject;
		using isobus::task_controller_object::ObjectTypes;
		for (std::uint16_t childId : element.get_child_object_ids())
		{
			auto child = pool.get_object_by_id(childId);
			if (child && (child->get_object_type() == ObjectTypes::DeviceProcessData))
			{
				const auto processData = std::static_pointer_cast<DeviceProcessDataObject>(child);
				const auto ddi = processData->get_ddi();
				if ((ddi >= firstDdi) && (ddi <= lastDdi) &&
				    (!requireSettable || processData->has_property(DeviceProcessDataObject::PropertiesBit::Settable)))
				{
					return true;
				}
			}
		}
		return false;
	}

	/// @brief Finds, for each section, the nearest element (the section itself or an ancestor) that links a
	/// DDI in [firstDdi, lastDdi], and groups consecutive sections with the same owner.
	/// @param requireSettable Only settable process data makes an owner (see element_links_ddi)
	/// @returns The owners in section order, or an empty vector when a section has no owner or one owner's
	/// sections are not consecutive (callers then keep the single-element behaviour).
	inline std::vector<CondensedOwner> resolve_condensed_owners(isobus::DeviceDescriptorObjectPool &pool,
	                                                            const element_hierarchy::ParentMap &parents,
	                                                            const std::vector<std::uint16_t> &sectionElements,
	                                                            std::uint16_t firstDdi,
	                                                            std::uint16_t lastDdi,
	                                                            bool requireSettable = false)
	{
		using isobus::task_controller_object::DeviceElementObject;
		using isobus::task_controller_object::ObjectTypes;

		std::map<std::uint16_t, std::shared_ptr<DeviceElementObject>> elements;
		for (std::uint16_t i = 0; i < pool.size(); i++)
		{
			auto object = pool.get_object_by_index(i);
			if (object && (object->get_object_type() == ObjectTypes::DeviceElement))
			{
				auto element = std::static_pointer_cast<DeviceElementObject>(object);
				elements[element->get_element_number()] = element;
			}
		}

		std::vector<CondensedOwner> owners;
		for (std::size_t i = 0; i < sectionElements.size(); i++)
		{
			std::optional<std::uint16_t> owner;
			std::uint16_t current = sectionElements[i];
			for (std::size_t depth = 0; depth < 32; depth++) // depth guard against a cyclic pool
			{
				auto found = elements.find(current);
				if ((found != elements.end()) && element_links_ddi(pool, *found->second, firstDdi, lastDdi, requireSettable))
				{
					owner = current;
					break;
				}
				auto parent = parents.find(current);
				if (parent == parents.end())
				{
					break; // Top of the element chain (the device element)
				}
				current = parent->second;
			}

			if (!owner)
			{
				return {};
			}
			if (!owners.empty() && (owners.back().elementNumber == *owner))
			{
				owners.back().count++;
				continue;
			}
			for (const auto &existing : owners)
			{
				if (existing.elementNumber == *owner)
				{
					return {}; // Sections of one owner are not consecutive
				}
			}
			owners.push_back({ *owner, static_cast<std::uint8_t>(i), 1 });
		}
		return owners;
	}

	/// @brief Lateral position of one section, as far as it is known
	struct SectionGeometry
	{
		std::optional<std::int32_t> yOffset_mm; ///< DDI 135, left-/right+
		std::optional<std::int32_t> width_mm; ///< DDI 67 (or 70 / 68 when that is all there is)
	};

	/// @brief Result of grouping sections that cover the same strip of ground
	struct AogSectionMap
	{
		std::vector<std::uint8_t> aogSectionForSection; ///< Implement section -> its first AOG section
		/// Implement section -> every AOG section it follows: on while any of them is demanded. One for an ordinary
		/// or grouped section, several for a section that covers narrower ones (#136).
		std::vector<std::vector<std::uint8_t>> aogSectionsForSection;
		/// Implement section -> whether its state feeds AOG's bits. Only the narrowest sections over a strip do, so a
		/// wide section that is on doesn't make a narrower one look as if it were working, and the reverse.
		std::vector<bool> reportsToAog;
		std::uint8_t numberOfAogSections = 0;
		bool grouped = false; ///< true when at least two sections share an AOG section, or one covers several
	};

	/// @brief Identity mapping: implement section i is AOG section i
	inline AogSectionMap identity_map(std::uint8_t numberOfSections)
	{
		AogSectionMap map;
		for (std::uint8_t i = 0; i < numberOfSections; i++)
		{
			map.aogSectionForSection.push_back(i);
			map.aogSectionsForSection.push_back({ i });
			map.reportsToAog.push_back(true);
		}
		map.numberOfAogSections = numberOfSections;
		return map;
	}

	/// @brief Puts sections with the same lateral offset and width (within toleranceMm) into one AOG section.
	/// @details AOG sections are numbered in the order their first section appears, so an implement without
	/// overlapping sections keeps the identity mapping. Fore/aft (X) offset is ignored: several dispensers
	/// one behind the other still cover the same strip. Returns the identity mapping unless every section
	/// has a known Y offset and a width above zero.
	inline AogSectionMap group_overlapping_sections(const std::vector<SectionGeometry> &sections, std::int32_t toleranceMm = 10)
	{
		const auto count = static_cast<std::uint8_t>(sections.size());
		for (const auto &section : sections)
		{
			if (!section.yOffset_mm || !section.width_mm || (*section.width_mm <= 0))
			{
				return identity_map(count);
			}
		}

		AogSectionMap map;
		std::vector<std::size_t> representative; // AOG section -> first implement section in it
		for (std::size_t i = 0; i < sections.size(); i++)
		{
			std::optional<std::uint8_t> aogSection;
			for (std::size_t g = 0; g < representative.size(); g++)
			{
				const auto &first = sections[representative[g]];
				// 64-bit differences: two int32 values can be further apart than an int32 holds
				if ((std::llabs(static_cast<long long>(*first.yOffset_mm) - *sections[i].yOffset_mm) <= toleranceMm) &&
				    (std::llabs(static_cast<long long>(*first.width_mm) - *sections[i].width_mm) <= toleranceMm))
				{
					aogSection = static_cast<std::uint8_t>(g);
					break;
				}
			}
			if (!aogSection)
			{
				aogSection = static_cast<std::uint8_t>(representative.size());
				representative.push_back(i);
			}
			map.aogSectionForSection.push_back(*aogSection);
			map.aogSectionsForSection.push_back({ *aogSection });
			map.reportsToAog.push_back(true);
		}
		map.numberOfAogSections = static_cast<std::uint8_t>(representative.size());
		map.grouped = (map.numberOfAogSections < count);
		return map;
	}

	/// @brief One implement's sections for fold_into_strips()
	struct StripInput
	{
		std::vector<SectionGeometry> sections;
		std::int32_t lateralShift_mm = 0; ///< Added to every section's Y offset: minus the connector's Y offset, so all implements share the hitch line
	};

	/// @brief The strips that the sections of all implements cut the working width into
	struct StripLayout
	{
		bool ok = false; ///< false: some section's position is unknown, or there are too many strips (see reason)
		std::string reason;
		std::vector<std::pair<std::int32_t, std::int32_t>> strips; ///< Left and right edge of each strip, mm right of the hitch line
		std::vector<AogSectionMap> maps; ///< One per input implement, AOG section = strip
	};

	/// @brief Cuts the working width into strips at every section edge of every implement (#136).
	/// @details Each strip becomes an AOG section. A section follows every strip it covers (on while any of them
	/// is demanded), so a 3 m section over four 0.75 m rows follows the OR of those rows, and sections on the same
	/// strip share it. Only the narrowest sections over a strip report it to AOG. Fore/aft (X) offset is ignored.
	/// Edges closer than toleranceMm are one edge, and strips no section covers (a gap between booms) are left out.
	inline StripLayout fold_into_strips(const std::vector<StripInput> &implements, std::int32_t toleranceMm = 10, std::size_t maxStrips = 64)
	{
		StripLayout layout;
		// Doubled millimetres keep the half widths whole; 64 bits because int32 offsets can be far apart
		struct Span
		{
			std::int64_t left;
			std::int64_t right;
		};
		std::vector<std::vector<Span>> spans(implements.size());
		std::vector<std::int64_t> edges;
		for (std::size_t k = 0; k < implements.size(); k++)
		{
			for (std::size_t i = 0; i < implements[k].sections.size(); i++)
			{
				const auto &section = implements[k].sections[i];
				if (!section.yOffset_mm || !section.width_mm || (*section.width_mm <= 0))
				{
					layout.reason = "implement " + std::to_string(k + 1) + " section " + std::to_string(i + 1) + " has no known offset and width";
					return layout;
				}
				const std::int64_t middle = 2 * (static_cast<std::int64_t>(*section.yOffset_mm) + implements[k].lateralShift_mm);
				spans[k].push_back({ middle - *section.width_mm, middle + *section.width_mm });
				edges.push_back(spans[k].back().left);
				edges.push_back(spans[k].back().right);
			}
		}
		const std::int64_t tolerance = 2 * static_cast<std::int64_t>(toleranceMm);
		std::sort(edges.begin(), edges.end());
		std::vector<std::int64_t> merged;
		for (const auto edge : edges)
		{
			if (merged.empty() || (edge > merged.back() + tolerance))
			{
				merged.push_back(edge);
			}
		}
		auto covers = [tolerance](const Span &span, std::int64_t left, std::int64_t right) {
			return (span.left - tolerance <= left) && (right <= span.right + tolerance);
		};
		std::vector<std::pair<std::int64_t, std::int64_t>> strips;
		for (std::size_t e = 1; e < merged.size(); e++)
		{
			bool covered = false;
			for (const auto &implement : spans)
			{
				for (const auto &span : implement)
				{
					covered = covered || covers(span, merged[e - 1], merged[e]);
				}
			}
			if (covered)
			{
				strips.emplace_back(merged[e - 1], merged[e]);
			}
		}
		if (strips.size() > maxStrips)
		{
			layout.reason = std::to_string(strips.size()) + " strips, more than " + std::to_string(maxStrips);
			return layout;
		}

		// Per strip, the fewest strips any section over it covers: those narrowest sections report it
		std::vector<std::vector<std::vector<std::uint8_t>>> sets(implements.size());
		std::vector<std::size_t> narrowest(strips.size(), strips.size());
		for (std::size_t k = 0; k < spans.size(); k++)
		{
			for (const auto &span : spans[k])
			{
				std::vector<std::uint8_t> set;
				for (std::size_t s = 0; s < strips.size(); s++)
				{
					if (covers(span, strips[s].first, strips[s].second))
					{
						set.push_back(static_cast<std::uint8_t>(s));
					}
				}
				if (set.empty())
				{
					layout.reason = "implement " + std::to_string(k + 1) + " has a section narrower than " + std::to_string(toleranceMm) + " mm";
					return layout;
				}
				for (const auto s : set)
				{
					narrowest[s] = (std::min)(narrowest[s], set.size());
				}
				sets[k].push_back(std::move(set));
			}
		}
		for (std::size_t k = 0; k < sets.size(); k++)
		{
			AogSectionMap map;
			for (const auto &set : sets[k])
			{
				bool reports = true;
				for (const auto s : set)
				{
					reports = reports && (set.size() == narrowest[s]);
				}
				map.aogSectionForSection.push_back(set.front());
				map.aogSectionsForSection.push_back(set);
				map.reportsToAog.push_back(reports);
				map.grouped = map.grouped || (set.size() > 1);
			}
			map.numberOfAogSections = static_cast<std::uint8_t>(strips.size());
			map.grouped = map.grouped || (strips.size() != sets[k].size());
			layout.maps.push_back(std::move(map));
		}
		for (const auto &strip : strips)
		{
			layout.strips.emplace_back(static_cast<std::int32_t>(strip.first / 2), static_cast<std::int32_t>(strip.second / 2));
		}
		layout.ok = true;
		return layout;
	}
} // namespace section_layout
