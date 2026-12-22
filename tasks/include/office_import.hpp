/**
 * @file office_import.hpp
 * @brief Takes in the office files the user puts in office/import/ and keeps them.
 */
#pragma once

#include "office_file.hpp"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

/// The office's TASKDATA folders: the user puts one in office/import/, and each is kept as it came in
/// office/<number>_<date>/original/. The highest number is the current one, so a crash can't leave two
class OfficeImport
{
public:
	enum class Outcome
	{
		Imported,
		Same,
		Refused
	};
	struct Result
	{
		Outcome outcome;
		std::string reason; ///< Why it was refused
	};

	static constexpr std::uint32_t LOOK_INTERVAL_MS = 10000;

	/// @brief Makes the import folder and reads the current office file
	/// @param directory Where settings.json is
	void load(const std::filesystem::path &directory);
	/// @brief Takes in the import folder's TASKDATA folder once it is the same as at the last look: a copy may still be running.
	/// A large file takes seconds, so don't call it while a field is open
	/// @returns what became of the file, nothing when none was taken
	std::optional<Result> look();
	/// @returns the current office file, nothing when there is none
	const std::optional<isoxml::OfficeFile> &get_current() const;

private:
	/// Each file's path, size and time
	using Listing = std::vector<std::tuple<std::filesystem::path, std::uintmax_t, std::filesystem::file_time_type>>;

	Result take(const std::filesystem::path &source);

	std::filesystem::path officeDirectory;
	std::optional<Listing> lastListing; ///< Nothing when there was nothing to take
	std::optional<isoxml::OfficeFile> current;
	std::filesystem::path currentOriginal;
	std::string lastError;
};
