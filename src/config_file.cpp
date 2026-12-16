#include "config_file.hpp"

#include <fstream>

#if defined(_WIN32)
#include <Windows.h>
#endif

bool config_file::write(const std::filesystem::path &path, const std::string &text)
{
	std::filesystem::path temporaryPath = path;
	temporaryPath += ".tmp";

	std::ofstream file(temporaryPath, std::ios::out | std::ios::trunc);
	if (!file.is_open())
	{
		return false;
	}

	file << text;
	file.flush();
	const bool writeSucceeded = file.good();
	file.close();
	if (!writeSucceeded || file.fail())
	{
		std::error_code cleanupError;
		std::filesystem::remove(temporaryPath, cleanupError);
		return false;
	}

#if defined(_WIN32)
	if (!MoveFileExW(
	      temporaryPath.c_str(),
	      path.c_str(),
	      MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
	{
		std::error_code cleanupError;
		std::filesystem::remove(temporaryPath, cleanupError);
		return false;
	}
#else
	std::error_code renameError;
	std::filesystem::rename(temporaryPath, path, renameError);
	if (renameError)
	{
		std::error_code cleanupError;
		std::filesystem::remove(temporaryPath, cleanupError);
		return false;
	}
#endif

	return true;
}
