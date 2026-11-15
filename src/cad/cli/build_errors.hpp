// build_errors.hpp — the build-failure report of `cad build`: this header now only brings in
// cad/model/build_report.hpp, where the code moved (T-189) so the C API can share it, and keeps the
// cad::cli names as using-declarations so no other file changes. See that header for what the line and
// the message contain and the rules behind them.
#pragma once

#include "cad/model/build_report.hpp"

namespace cad::cli {

using cad::model::build_error_line;
using cad::model::build_message;

namespace detail {

using cad::model::detail::run_detail;
using cad::model::detail::stmt_arg_text;

}  // namespace detail

}  // namespace cad::cli
