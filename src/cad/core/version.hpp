// version.hpp — the library's version, so tools and saved files can record which build made them.
//
// SPEC.md §8.2 requires projects to record the toolchain version; this is the value they record.
#pragma once

#include <string_view>

namespace cad::core {

// Returns the library version as "MAJOR.MINOR.PATCH". It always equals project(VERSION) in the root
// CMakeLists.txt. The returned view points to static storage and never dangles.
std::string_view version() noexcept;

}  // namespace cad::core
