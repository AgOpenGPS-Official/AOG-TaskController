/**
 * @file office_import.hpp
 * @brief Takes in the office file the user puts in office/import/ when asked to, and keeps it.
 */
#pragma once

#include "office_file.hpp"

#include <filesystem>
#include <optional>
#include <set>
#include <string>

/// The office's TASKDATA folders: the user puts one in office/import/, and each is kept as it came in
/// office/<number>_<date>/original/. The highest number is the current one, so a crash can't leave two
class OfficeImport
{
public:
	enum class Outcome
	{
		Imported,
		Same, ///< As the current one
		Refused,
		Failed ///< Not now, e.g. another program has a file open
	};
	struct Result
	{
		Outcome outcome;
		std::string reason; ///< Why it was refused or failed, short enough for the VT
	};

	/// @brief Makes the import folder and reads the current office file
	/// @param directory Where settings.json is
	void load(const std::filesystem::path &directory);
	/// @brief Tries the current office file again when another program had it open in load(). A large file takes seconds, so
	/// don't call it while a field is open
	void retry();
	/// @returns true when there is a TASKDATA folder with something in it to import. Reads no file
	bool look();
	/// @brief Takes in the import folder's TASKDATA folder. Unless it is imported, it stays where it is.
	/// A large file takes seconds, so don't call it while a field is open
	Result import_folder();
	/// @returns the current office file, nothing when there is none
	const std::optional<isoxml::OfficeFile> &get_current() const;
	/// @returns the folder name of the newest office file, also while it can't be read yet; empty when there is none
	const std::string &get_current_folder() const;

private:
	/// @brief Reads the newest kept file that isn't refused. One that can't be opened now is not skipped: an older one has the wrong tasks
	void read_kept();
	/// @returns the import folder's TASKDATA folder, nothing when there is none or it is empty
	std::optional<std::filesystem::path> waiting_folder() const;

	std::filesystem::path officeDirectory;
	std::optional<isoxml::OfficeFile> current;
	std::filesystem::path currentOriginal;
	std::string currentFolder;
	bool unread = false; ///< The newest kept file couldn't be opened yet
	std::set<std::string> loggedErrors; ///< So that trying again doesn't repeat them
};
