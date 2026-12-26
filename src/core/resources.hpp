#pragma once

#include <filesystem>
#include <string>

namespace robot {

// Locate bundled inputs without changing the caller's working directory.
const std::filesystem::path& resource_root();
std::string bundled_path(const std::string& relative);
std::string resolve_input(const std::string& path);

} // namespace robot
