#include "core/resources.hpp"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#endif

namespace robot {
namespace fs = std::filesystem;

namespace {
fs::path executable_directory() {
#ifdef _WIN32
    std::wstring name(32768, L'\0');
    const auto n = GetModuleFileNameW(nullptr, name.data(), static_cast<DWORD>(name.size()));
    if (n && n < name.size()) return fs::path(name.substr(0, n)).parent_path();
#elif defined(__APPLE__)
    uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size);
    std::string name(size, '\0');
    if (_NSGetExecutablePath(name.data(), &size) == 0)
        return fs::canonical(name.c_str()).parent_path();
#else
    std::error_code ec;
    const auto name = fs::read_symlink("/proc/self/exe", ec);
    if (!ec) return name.parent_path();
#endif
    return fs::current_path();
}
} // namespace

const fs::path& resource_root() {
    static const fs::path root = [] {
        // dist/data, or an in-tree build such as build/release.
        auto dir = executable_directory();
        std::error_code ec;
        while (!dir.empty()) {
            if (fs::is_regular_file(dir / "data/small_n10/sample_demo.csv", ec)) return dir;
            if (dir == dir.parent_path()) break;
            dir = dir.parent_path();
        }
        return fs::current_path();
    }();
    return root;
}

std::string bundled_path(const std::string& relative) {
    const auto utf8 = (resource_root() / relative).generic_u8string();
    return {utf8.begin(), utf8.end()};
}

std::string resolve_input(const std::string& path) {
    // Explicit files in the working directory take precedence over presets.
    if (!path.starts_with("data/") && !path.starts_with("data\\")) return path;
    if (fs::exists(path)) return path;
    const auto candidate = bundled_path(path);
    return fs::exists(resource_root() / path) ? candidate : path;
}

} // namespace robot
