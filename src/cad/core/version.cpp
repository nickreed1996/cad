// version.cpp — implements cad::core::version(). The build passes CAD_VERSION_STRING from
// project(VERSION) in the root CMakeLists.txt.
#include "cad/core/version.hpp"

#ifndef CAD_VERSION_STRING
#error "CAD_VERSION_STRING must be defined by the build"
#endif

namespace cad::core {

std::string_view version() noexcept { return CAD_VERSION_STRING; }

}  // namespace cad::core
