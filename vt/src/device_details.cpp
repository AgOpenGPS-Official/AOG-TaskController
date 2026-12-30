#include "device_details.hpp"

#include "ui_status.hpp"

#include <algorithm>
#include <cstdio>

std::vector<DetailLine> name_details(const DeviceName &name)
{
	char hex[17];
	std::snprintf(hex, sizeof(hex), "%016llX", static_cast<unsigned long long>(name.fullName));
	const std::string maker = manufacturer_name(name.manufacturer);
	return {
		{ "Address", std::to_string(name.address) + (name.canChangeAddress ? ", can change" : ", fixed") },
		{ "Maker", maker.empty() ? "number " + std::to_string(name.manufacturer) : maker + " (" + std::to_string(name.manufacturer) + ")" },
		{ "Function", std::to_string(name.functionCode) + ", instance " + std::to_string(name.functionInstance) },
		{ "Class", std::string(device_class_name(name.deviceClass)) + " (" + std::to_string(name.deviceClass) + "), instance " + std::to_string(name.deviceClassInstance) },
		{ "Group", std::to_string(name.industryGroup) + (2 == name.industryGroup ? ", agriculture" : "") },
		{ "Identity", std::to_string(name.identity) + ", ECU instance " + std::to_string(name.ecuInstance) },
		{ "NAME", hex },
	};
}

std::string details_title(const std::string &name)
{
	if ("Other task controller" == name)
	{
		return "Other TC";
	}
	return "Other virtual terminal" == name ? "Other VT" : name;
}

std::string track_level_text(int supported, std::optional<std::int32_t> written, bool confirmed)
{
	std::string levels;
	int count = 0;
	for (int level = 1; level <= 3; level++)
	{
		if (0 != (supported & (1 << (level - 1))))
		{
			levels += (levels.empty() ? "" : ", ") + std::to_string(level);
			count++;
		}
	}
	if (0 == count)
	{
		return "";
	}
	std::string text = (count > 1 ? "supports levels " : "supports level ") + levels;
	if (written)
	{
		const std::string use = confirmed ? "; uses level " : "; asked for level ";
		text += *written > 0 ? use + std::to_string(*written) : "; no common level";
	}
	return text;
}

std::vector<DetailLine> wrap_details(const std::vector<DetailLine> &details, std::size_t width)
{
	std::vector<DetailLine> lines;
	for (const DetailLine &detail : details)
	{
		std::string label = detail.label;
		std::string rest = detail.text;
		while (rest.size() > width)
		{
			const std::size_t space = rest.rfind(' ', width);
			const bool atSpace = std::string::npos != space && space > 0;
			const std::size_t end = atSpace ? space : width;
			lines.push_back({ label, rest.substr(0, end) });
			label.clear();
			rest.erase(0, atSpace ? end + 1 : end);
		}
		lines.push_back({ label, rest });
	}
	return lines;
}

std::size_t detail_page_count(std::size_t lines)
{
	return std::max<std::size_t>(1, (lines + DETAIL_LINES_PER_PAGE - 1) / DETAIL_LINES_PER_PAGE);
}
