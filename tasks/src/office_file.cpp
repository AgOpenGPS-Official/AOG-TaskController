#include "office_file.hpp"

#include <algorithm>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <cctype>
#include <charconv>
#include <cstdint>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <system_error>
#include <utility>

namespace
{
	using boost::property_tree::ptree;

	constexpr std::uintmax_t MAX_XML_BYTES = 10 * 1024 * 1024;
	constexpr std::size_t MAX_DEPTH = 32;
	constexpr std::string_view WHITESPACE = " \t\r\n";
	/// The logged PGN; above it are the default data request and manufacturers' own DDIs
	constexpr std::uint16_t FIRST_DDI_WITHOUT_TOTAL = 0xDFFE;

	char lower(char character)
	{
		return ((character >= 'A') && (character <= 'Z')) ? static_cast<char>(character - 'A' + 'a') : character;
	}

	bool is_utf8(std::string_view text)
	{
		for (std::size_t i = 0; i < text.size();)
		{
			const auto lead = static_cast<unsigned char>(text[i]);
			const std::size_t length = lead < 0x80 ? 1 : lead < 0xC2 ? 0
			  : lead < 0xE0                                          ? 2
			  : lead < 0xF0                                          ? 3
			  : lead < 0xF5                                          ? 4
			                                                         : 0;
			if ((0 == lead) || (0 == length) || (i + length > text.size()))
			{
				return false;
			}
			// The narrower ranges of the second byte rule out overlong forms, surrogates and code points past U+10FFFF
			unsigned low = (0xE0 == lead) ? 0xA0 : (0xF0 == lead) ? 0x90
			                                                      : 0x80;
			unsigned high = (0xED == lead) ? 0x9F : (0xF4 == lead) ? 0x8F
			                                                       : 0xBF;
			for (std::size_t next = i + 1; next < i + length; next++)
			{
				const auto byte = static_cast<unsigned char>(text[next]);
				if ((byte < low) || (byte > high))
				{
					return false;
				}
				low = 0x80;
				high = 0xBF;
			}
			i += length;
		}
		return true;
	}

	/// @param instruction a "<?...?>" without its "?>"
	bool declares_other_encoding(std::string_view instruction)
	{
		if ((instruction.size() < 6) || !isoxml::equals_ignoring_case(instruction.substr(2, 3), "xml") || (std::string_view::npos == WHITESPACE.find(instruction[5])))
		{
			return false;
		}
		const std::size_t name = instruction.find("encoding");
		if (std::string_view::npos == name)
		{
			return false;
		}
		const std::size_t open = instruction.find_first_of("\"'", name);
		const std::size_t close = std::string_view::npos == open ? open : instruction.find(instruction[open], open + 1);
		return (std::string_view::npos == close) || !isoxml::equals_ignoring_case(instruction.substr(open + 1, close - open - 1), "utf-8");
	}

	/// Boost's parser recurses once per level and takes any closing tag for any opening one, so both are checked before it runs
	void check_markup(std::string_view text, const std::string &file)
	{
		const auto broken = [&](std::size_t at) {
			return isoxml::OfficeFileRefused(file + ": broken XML at line " + std::to_string(1 + std::count(text.begin(), text.begin() + at, '\n')));
		};
		std::vector<std::string_view> open;
		for (std::size_t at = text.find('<'); std::string_view::npos != at; at = text.find('<', at))
		{
			const std::string_view rest = text.substr(at);
			const bool comment = rest.starts_with("<!--");
			const bool cdata = rest.starts_with("<![CDATA[");
			if (comment || cdata || rest.starts_with("<?"))
			{
				const std::string_view terminator = comment ? "-->" : cdata ? "]]>"
				                                                            : "?>";
				const std::size_t end = text.find(terminator, at + (comment ? 4 : cdata ? 9
				                                                                        : 2));
				if (std::string_view::npos == end)
				{
					throw broken(at);
				}
				if (!comment && !cdata && declares_other_encoding(text.substr(at, end - at)))
				{
					throw isoxml::OfficeFileRefused(file + " is not UTF-8");
				}
				at = end + terminator.size();
				continue;
			}
			if (rest.starts_with("<!"))
			{
				throw isoxml::OfficeFileRefused(file + " has a DOCTYPE");
			}

			const bool closing = rest.starts_with("</");
			const std::size_t nameStart = at + (closing ? 2 : 1);
			std::size_t end = std::min(text.find_first_of(" \t\r\n/>", nameStart), text.size());
			const std::string_view name = text.substr(nameStart, end - nameStart);
			// To the parser a quote opens a value only after '=', anywhere else it is part of a name
			while ((end < text.size()) && ('>' != text[end]))
			{
				if ('=' != text[end])
				{
					end++;
					continue;
				}
				end = std::min(text.find_first_not_of(WHITESPACE, end + 1), text.size());
				if ((end < text.size()) && (('"' == text[end]) || ('\'' == text[end])))
				{
					end = std::min(text.find(text[end], end + 1), text.size() - 1) + 1;
				}
			}
			if (end >= text.size())
			{
				throw broken(at);
			}
			if (closing)
			{
				if (open.empty() || (open.back() != name))
				{
					throw broken(at);
				}
				open.pop_back();
			}
			else if ('/' != text[end - 1])
			{
				if (MAX_DEPTH == open.size())
				{
					throw isoxml::OfficeFileRefused(file + " nests deeper than 32 levels");
				}
				open.push_back(name);
			}
			at = end + 1;
		}
		if (!open.empty())
		{
			throw broken(text.size());
		}
	}

	/// @returns the root element of one XML file, whose size is added to total
	ptree read_xml_file(const std::filesystem::path &path, const std::string &file, const std::string &root, std::uintmax_t &total)
	{
		const std::uintmax_t size = std::filesystem::file_size(path);
		total += size;
		if (total > MAX_XML_BYTES)
		{
			throw isoxml::OfficeFileRefused("The XML files are over 10 MB together");
		}
		std::ifstream in(path, std::ios::binary);
		std::string text(static_cast<std::size_t>(size), '\0');
		if (!in.read(text.data(), static_cast<std::streamsize>(text.size())))
		{
			throw std::runtime_error("can't read " + file);
		}
		if (!is_utf8(text))
		{
			throw isoxml::OfficeFileRefused(file + " is not UTF-8");
		}
		check_markup(text, file);

		std::istringstream stream(text);
		ptree tree;
		try
		{
			boost::property_tree::read_xml(stream, tree, boost::property_tree::xml_parser::trim_whitespace | boost::property_tree::xml_parser::no_comments);
		}
		catch (const boost::property_tree::xml_parser_error &error)
		{
			throw isoxml::OfficeFileRefused(file + ": broken XML at line " + std::to_string(error.line()));
		}
		if ((1 != tree.size()) || (tree.front().first != root))
		{
			throw isoxml::OfficeFileRefused(file + " is not a task file");
		}
		return std::move(tree.front().second);
	}

	std::string attribute(const ptree &element, const std::string &name)
	{
		return element.get("<xmlattr>." + name, "");
	}

	bool is_file_id(const std::string &id)
	{
		return (8 == id.size()) &&
		  std::all_of(id.begin(), id.begin() + 3, [](char c) { return (c >= 'A') && (c <= 'Z'); }) &&
		  std::all_of(id.begin() + 3, id.end(), [](char c) { return (c >= '0') && (c <= '9'); });
	}

	/// @returns nothing unless the whole text is a number that fits T
	template<typename T>
	std::optional<T> parse(std::string_view text, int base = 10)
	{
		T value{};
		const char *end = text.data() + text.size();
		const auto result = std::from_chars(text.data(), end, value, base);
		if ((std::errc() != result.ec) || (end != result.ptr))
		{
			return std::nullopt;
		}
		return value;
	}

	struct RecordedTotal
	{
		std::string element; ///< DET ID
		std::uint16_t ddi;
		std::int32_t value;
	};

	std::vector<RecordedTotal> last_recorded_totals(const ptree &task)
	{
		const ptree *last = nullptr;
		for (const auto &[type, time] : task)
		{
			// A TC may end a task with a TIM without values, which must not hide the totals. The file may list them in any
			// order; compared as text, so mixed time zones in one task could pick the wrong one
			if (("TIM" == type) && ("1" != attribute(time, "D")) && (0 != time.count("DLV")) && ((nullptr == last) || (attribute(time, "A") >= attribute(*last, "A"))))
			{
				last = &time;
			}
		}
		std::vector<RecordedTotal> totals;
		if (nullptr == last)
		{
			return totals;
		}
		for (const auto &[type, log] : *last)
		{
			const auto ddi = parse<std::uint16_t>(attribute(log, "A"), 16);
			const auto value = parse<std::int32_t>(attribute(log, "B"));
			if (("DLV" == type) && ddi && (*ddi < FIRST_DDI_WITHOUT_TOTAL) && value)
			{
				totals.push_back({ attribute(log, "C"), *ddi, *value });
			}
		}
		return totals;
	}

	struct Element
	{
		std::uint64_t client;
		std::string structureLabel;
		std::uint16_t number;
	};

	/// The elements of the root that are kept. A task's field holds its PFD's ID until all files are read
	struct Contents
	{
		isoxml::OfficeFile file;
		std::map<std::string, std::string> fieldNames; ///< By PFD ID
		std::set<std::string> taskIds;
		std::vector<std::vector<RecordedTotal>> recorded; ///< Per task
		std::map<std::string, Element> elements; ///< By DET ID

		void add(const std::string &type, const ptree &element)
		{
			if ("PFD" == type)
			{
				const std::string id = attribute(element, "A");
				if (!id.empty())
				{
					fieldNames[id] = attribute(element, "C");
				}
			}
			else if ("TSK" == type)
			{
				isoxml::OfficeTask task;
				task.id = attribute(element, "A");
				task.name = attribute(element, "B");
				task.field = attribute(element, "E");
				const std::string status = attribute(element, "G");
				task.status = ((1 == status.size()) && (status[0] >= '1') && (status[0] <= '4')) ? status[0] - '0' : 0;
				if (task.id.empty())
				{
					throw isoxml::OfficeFileRefused("A task has no ID");
				}
				if (!taskIds.insert(task.id).second)
				{
					throw isoxml::OfficeFileRefused("Two tasks have the same ID");
				}
				file.tasks.push_back(std::move(task));
				recorded.push_back(last_recorded_totals(element));
			}
			else if ("DVC" == type)
			{
				add_device(element);
			}
		}

		void add_device(const ptree &device)
		{
			const auto client = parse<std::uint64_t>(attribute(device, "D"), 16);
			if (!client)
			{
				return;
			}
			std::string label = attribute(device, "F");
			std::transform(label.begin(), label.end(), label.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
			for (const auto &[type, element] : device)
			{
				const std::string id = attribute(element, "A");
				const auto number = parse<std::uint16_t>(attribute(element, "E"));
				if (("DET" == type) && !id.empty() && number)
				{
					elements[id] = { *client, label, *number };
				}
			}
		}
	};
}

namespace isoxml
{
	OfficeFile read_office_file(const std::filesystem::path &folder)
	{
		const auto mainFile = find_ignoring_case(folder, "TASKDATA.XML");
		if (!mainFile)
		{
			throw OfficeFileRefused("No TASKDATA.XML in the folder");
		}
		std::uintmax_t total = 0;
		Contents contents;
		for (const auto &[type, element] : read_xml_file(*mainFile, "TASKDATA.XML", "ISO11783_TaskData", total))
		{
			if ("XFR" != type)
			{
				contents.add(type, element);
				continue;
			}
			const std::string id = attribute(element, "A");
			if (!is_file_id(id))
			{
				throw OfficeFileRefused("Bad file name in an XFR element");
			}
			const std::string name = id + ".XML";
			const auto path = find_ignoring_case(folder, name);
			if (!path)
			{
				throw OfficeFileRefused(name + " is missing");
			}
			for (const auto &[innerType, inner] : read_xml_file(*path, name, "XFC", total))
			{
				if ("XFR" == innerType)
				{
					throw OfficeFileRefused(name + " refers to other files");
				}
				contents.add(innerType, inner);
			}
		}

		for (std::size_t i = 0; i < contents.file.tasks.size(); i++)
		{
			OfficeTask &task = contents.file.tasks[i];
			const auto field = contents.fieldNames.find(task.field);
			task.field = contents.fieldNames.end() == field ? std::string() : field->second;
			for (const RecordedTotal &total : contents.recorded[i])
			{
				const auto element = contents.elements.find(total.element);
				if (contents.elements.end() != element)
				{
					task.totals.push_back({ element->second.client, element->second.structureLabel, element->second.number, total.ddi, total.value });
				}
			}
		}
		return std::move(contents.file);
	}

	std::optional<std::filesystem::path> find_ignoring_case(const std::filesystem::path &folder, std::string_view name)
	{
		std::optional<std::filesystem::path> found;
		// Throws when the folder can't be opened: the caller must not take that for a missing file
		if (!std::filesystem::is_directory(folder))
		{
			return found;
		}
		for (const auto &entry : std::filesystem::directory_iterator(folder))
		{
			const std::u8string entryName = entry.path().filename().u8string();
			if (equals_ignoring_case({ reinterpret_cast<const char *>(entryName.data()), entryName.size() }, name) && (!found || (entry.path() < *found)))
			{
				found = entry.path();
			}
		}
		return found;
	}

	bool equals_ignoring_case(std::string_view first, std::string_view second)
	{
		return std::equal(first.begin(), first.end(), second.begin(), second.end(), [](char a, char b) { return lower(a) == lower(b); });
	}
}
