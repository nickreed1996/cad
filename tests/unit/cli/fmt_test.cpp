// fmt_test.cpp — acceptance tests for T-042: format_source and parse_fmt_args in cad/cli/fmt.hpp.
//
// - format_source: canonical output, comments kept, CRLF input, idempotence; the error line for
//   parser and lexer errors, with the name used verbatim;
// - parse_fmt_args: no arguments, --check anywhere, "--" ending options, unknown options, "-".
#include "cad/cli/fmt.hpp"
#include "cad_test.hpp"

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using cad::cli::FmtOptions;
using cad::cli::FmtResult;
using cad::cli::format_source;
using cad::cli::parse_fmt_args;

namespace {

std::optional<FmtOptions> args(std::vector<std::string_view> v, std::string& error) {
  return parse_fmt_args(std::span<const std::string_view>(v.data(), v.size()), error);
}

}  // namespace

CAD_TEST(formats_valid_source) {
  const FmtResult r = format_source("part  { a; b 1 }", "x.part");
  CAD_CHECK(r.ok);
  CAD_CHECK(r.text == "part {\n  a\n  b 1\n}\n");
  CAD_CHECK(r.error.empty());
  // Already canonical: unchanged.
  const FmtResult same = format_source(r.text, "x.part");
  CAD_CHECK(same.ok && same.text == r.text);
  // Comments are kept; CRLF becomes LF.
  const FmtResult c = format_source("# head\r\npart { # opens\r\n  a\r\n}\r\n", "c.part");
  CAD_CHECK(c.ok);
  CAD_CHECK(c.text == "# head\npart {  # opens\n  a\n}\n");
}

CAD_TEST(error_lines) {
  const FmtResult empty = format_source("", "x.part");
  CAD_CHECK(!empty.ok);
  CAD_CHECK(empty.text.empty());
  CAD_CHECK(empty.error == "x.part:1:1: error: expected a statement keyword\n");
  const FmtResult open = format_source("part {\n", "dir/a b.part");
  CAD_CHECK(open.error == "dir/a b.part:2:1: error: expected '}'\n");
  // Lexer errors come through the parser with the lexer's message.
  const FmtResult str = format_source("part \"open\n", "<stdin>");
  CAD_CHECK(str.error == "<stdin>:1:6: error: unterminated string\n");
  const FmtResult two = format_source("a\nb\n", "two.part");
  CAD_CHECK(two.error == "two.part:2:1: error: expected end of file\n");
  // Multi-digit line and column numbers.
  std::string long_src = "part {\n";
  for (int i = 0; i < 11; ++i) long_src += "  a\n";
  long_src += "            $\n}\n";
  const FmtResult far = format_source(long_src, "f");
  CAD_CHECK(far.error == "f:13:13: error: unexpected character\n");
}

CAD_TEST(argument_parsing) {
  std::string error = "untouched";
  const std::optional<FmtOptions> none = args({}, error);
  CAD_CHECK(none.has_value());
  if (none) {
    CAD_CHECK(!none->check);
    CAD_CHECK(none->files.empty());
  }
  CAD_CHECK(error == "untouched");
  const std::optional<FmtOptions> a = args({"a.part", "--check", "b.part", "--check"}, error);
  CAD_CHECK(a.has_value());
  if (a) {
    CAD_CHECK(a->check);
    CAD_CHECK((a->files == std::vector<std::string>{"a.part", "b.part"}));
  }
  // After "--" everything is a file.
  const std::optional<FmtOptions> d = args({"--", "--check", "-", "x"}, error);
  CAD_CHECK(d.has_value());
  if (d) {
    CAD_CHECK(!d->check);
    CAD_CHECK((d->files == std::vector<std::string>{"--check", "-", "x"}));
  }
  const std::optional<FmtOptions> dd = args({"--check", "--", "--"}, error);
  CAD_CHECK((dd.has_value() && dd->check && dd->files == std::vector<std::string>{"--"}));
  CAD_CHECK(error == "untouched");
  // Unknown options.
  CAD_CHECK(!args({"a.part", "--bogus"}, error).has_value());
  CAD_CHECK(error == "unknown option '--bogus'");
  CAD_CHECK(!args({"-"}, error).has_value());
  CAD_CHECK(error == "unknown option '-'");
  CAD_CHECK(!args({"-c"}, error).has_value());
  CAD_CHECK(error == "unknown option '-c'");
  CAD_CHECK(!args({"--check=yes"}, error).has_value());
  CAD_CHECK(error == "unknown option '--check=yes'");
}
