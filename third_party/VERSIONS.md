# Vendored C++ Dependencies

All project-local C++ dependencies are pinned here for reproducible offline builds across the team:

| Library | Version | Files | Upstream | License |
| --- | --- | --- | --- | --- |
| Dear ImGui | `v1.91.9b` | `imgui/` (core sources + headers; pinned `< 1.92.0` per ImGui-SFML v3.0 requirement) | https://github.com/ocornut/imgui | MIT |
| ImGui-SFML | `v3.0` | `imgui-sfml/` (official SFML >= 3.0.0 integration) | https://github.com/SFML/imgui-sfml | MIT |
| doctest | `v2.5.3` | `doctest/doctest.h` | https://github.com/doctest/doctest | MIT |

External toolchain baseline (expected on all team machines):
- MSYS2 `ucrt64`: `g++ 16.x`, `cmake`, `ninja`, `SFML 3.0.2`
