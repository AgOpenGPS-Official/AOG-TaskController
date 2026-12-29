/**
 * @file config_file.hpp
 * @brief Writing the program's own files so a crash can't leave half of one.
 */
#pragma once

#include <filesystem>
#include <string>

namespace config_file
{
	/// @brief Replaces the file in one step, so a crash or power cut leaves the old or the new content
	bool write(const std::filesystem::path &path, const std::string &text);
}
