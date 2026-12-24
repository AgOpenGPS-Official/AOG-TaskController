#include "office_import.hpp"

#include "logging_utils.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <iterator>
#include <set>
#include <stdexcept>
#include <system_error>
#include <utility>
#include <vector>

namespace
{
	/// @returns every file in the folder, as paths relative to it, sorted
	std::vector<std::filesystem::path> files_in(const std::filesystem::path &folder)
	{
		std::vector<std::filesystem::path> files;
		for (const auto &entry : std::filesystem::recursive_directory_iterator(folder))
		{
			if (entry.is_regular_file())
			{
				files.push_back(entry.path().lexically_relative(folder));
			}
		}
		std::sort(files.begin(), files.end());
		return files;
	}

	bool same_bytes(const std::filesystem::path &first, const std::filesystem::path &second)
	{
		std::ifstream firstFile(first, std::ios::binary);
		std::ifstream secondFile(second, std::ios::binary);
		if (!firstFile || !secondFile)
		{
			throw std::runtime_error("can't open a file to compare it");
		}
		return (std::filesystem::file_size(first) == std::filesystem::file_size(second)) &&
		  std::equal(std::istreambuf_iterator<char>(firstFile), std::istreambuf_iterator<char>(), std::istreambuf_iterator<char>(secondFile));
	}

	bool same_files(const std::filesystem::path &first, const std::filesystem::path &second)
	{
		const auto files = files_in(first);
		return (files == files_in(second)) &&
		  std::all_of(files.begin(), files.end(), [&](const std::filesystem::path &file) { return same_bytes(first / file, second / file); });
	}

	/// @returns the folders named <number>_..., lowest number first
	std::set<std::pair<std::uint64_t, std::filesystem::path>> numbered_folders(const std::filesystem::path &office)
	{
		std::set<std::pair<std::uint64_t, std::filesystem::path>> folders;
		for (const auto &entry : std::filesystem::directory_iterator(office))
		{
			const std::u8string name = entry.path().filename().u8string();
			const char *begin = reinterpret_cast<const char *>(name.data());
			const char *end = begin + name.size();
			std::uint64_t number = 0;
			const auto result = std::from_chars(begin, end, number);
			if (entry.is_directory() && (std::errc() == result.ec) && (result.ptr != end) && ('_' == *result.ptr))
			{
				folders.emplace(number, entry.path());
			}
		}
		return folders;
	}

	std::string utf8_name(const std::filesystem::path &path)
	{
		const std::u8string name = path.filename().u8string();
		return { name.begin(), name.end() };
	}

	std::string folder_name(std::uint64_t number)
	{
		const std::time_t now = std::time(nullptr);
		std::tm localTime{};
#if defined(_WIN32)
		localtime_s(&localTime, &now);
#else
		localtime_r(&now, &localTime);
#endif
		std::array<char, 48> name{};
		std::snprintf(name.data(), name.size(), "%04llu_%04d-%02d-%02d", static_cast<unsigned long long>(number), localTime.tm_year + 1900, localTime.tm_mon + 1, localTime.tm_mday);
		return name.data();
	}

	void log_once(std::set<std::string> &logged, const std::string &error)
	{
		if (logged.insert(error).second)
		{
			log("Tasks") << error << std::endl;
		}
	}
}

void OfficeImport::load(const std::filesystem::path &directory)
{
	officeDirectory = directory / "office";
	unread = true;
	try
	{
		std::filesystem::create_directories(officeDirectory / "import");
		read_kept();
	}
	catch (const std::exception &e)
	{
		log("Tasks") << "Can't look in the office folder: " << e.what() << std::endl;
	}
}

void OfficeImport::retry()
{
	if (!unread)
	{
		return;
	}
	try
	{
		read_kept();
	}
	catch (const std::exception &e)
	{
		log_once(loggedErrors, std::string("Can't look in the office folder: ") + e.what());
	}
}

bool OfficeImport::look()
{
	try
	{
		return waiting_folder().has_value();
	}
	catch (const std::exception &e)
	{
		log_once(loggedErrors, std::string("Can't look in the import folder: ") + e.what());
		return false;
	}
}

OfficeImport::Result OfficeImport::import_folder()
{
	try
	{
		const auto source = waiting_folder();
		if (!source)
		{
			return { Outcome::Failed, "No TASKDATA folder in office/import" };
		}
		isoxml::OfficeFile file = isoxml::read_office_file(*source);

		if (current && std::filesystem::is_directory(currentOriginal) && same_files(*source, currentOriginal))
		{
			return { Outcome::Same, "" };
		}

		const auto folders = numbered_folders(officeDirectory);
		const std::filesystem::path kept = officeDirectory / folder_name(folders.empty() ? 1 : folders.rbegin()->first + 1);
		std::filesystem::create_directory(kept);
		try
		{
			std::filesystem::rename(*source, kept / "original");
		}
		catch (...)
		{
			std::error_code ignored;
			std::filesystem::remove(kept, ignored);
			throw;
		}
		current = std::move(file);
		currentOriginal = kept / "original";
		currentFolder = utf8_name(kept);
		unread = false;
		return { Outcome::Imported, "" };
	}
	catch (const isoxml::OfficeFileRefused &refused)
	{
		return { Outcome::Refused, refused.what() };
	}
	catch (const std::exception &e)
	{
		log("Tasks") << "Can't take in the office file: " << e.what() << std::endl;
		return { Outcome::Failed, "Another program may have the files open" };
	}
}

const std::optional<isoxml::OfficeFile> &OfficeImport::get_current() const
{
	return current;
}

const std::string &OfficeImport::get_current_folder() const
{
	return currentFolder;
}

void OfficeImport::read_kept()
{
	currentFolder.clear();
	const auto folders = numbered_folders(officeDirectory);
	for (auto folder = folders.rbegin(); folder != folders.rend(); ++folder)
	{
		try
		{
			const std::filesystem::path original = folder->second / "original";
			current = isoxml::read_office_file(original);
			currentOriginal = original;
			currentFolder = utf8_name(folder->second);
			unread = false;
			log("Tasks") << "Office file " << folder->first << ", tasks: " << current->tasks.size() << std::endl;
			return;
		}
		catch (const isoxml::OfficeFileRefused &refused)
		{
			log_once(loggedErrors, "Can't use office file " + std::to_string(folder->first) + ": " + refused.what());
		}
		catch (const std::exception &e)
		{
			currentFolder = utf8_name(folder->second);
			log_once(loggedErrors, "Can't read office file " + std::to_string(folder->first) + " yet: " + e.what());
			return;
		}
	}
	unread = false;
}

std::optional<std::filesystem::path> OfficeImport::waiting_folder() const
{
	const std::filesystem::path importFolder = officeDirectory / "import";
	std::filesystem::create_directories(importFolder);

	const auto folder = isoxml::find_ignoring_case(importFolder, "TASKDATA");
	// An empty one was just made by the user, who is still to put the files in
	if (!folder || !std::filesystem::is_directory(*folder) || std::filesystem::is_empty(*folder))
	{
		return std::nullopt;
	}
	return folder;
}
