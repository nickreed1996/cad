// fmt.cpp — implements format_source() and parse_fmt_args() from cad/cli/fmt.hpp.
#include "cad/cli/fmt.hpp"

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace cad::cli {

FmtResult format_source(std::string_view source, std::string_view name) {
  const std::vector<lang::Token> tokens = lang::tokenize(source);
  lang::SyntaxTree tree;
  std::vector<lang::Diagnostic> diagnostics;
  if (lang::parse_file(std::span<const lang::Token>(tokens), tree, diagnostics)) {
    FmtResult result;
    result.ok = true;
    result.text = lang::format_file(tree);
    return result;
  }
  // parse_file appends exactly one Diagnostic when it returns false.
  const lang::Diagnostic& d = diagnostics.front();
  FmtResult result;
  result.error = std::string(name) + ":" + std::to_string(d.line) + ":" + std::to_string(d.column) +
                 ": error: " + d.message + "\n";
  return result;
}

std::optional<FmtOptions> parse_fmt_args(std::span<const std::string_view> args, std::string& error) {
  FmtOptions options;
  bool files_only = false;
  for (const std::string_view a : args) {
    if (files_only) {
      options.files.emplace_back(a);
    } else if (a == "--") {
      files_only = true;
    } else if (a == "--check") {
      options.check = true;
    } else if (!a.empty() && a.front() == '-') {
      error = "unknown option '" + std::string(a) + "'";
      return std::nullopt;
    } else {
      options.files.emplace_back(a);
    }
  }
  return options;
}

}  // namespace cad::cli
