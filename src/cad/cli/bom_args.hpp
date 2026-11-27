// bom_args.hpp — the arguments of `cad bom`, the bill of materials (SPEC §10, D-040). The program
// (app/cad.cpp, a later task) parses its arguments here and then does the work, so every decision
// about what was asked for is in this header and unit-testable without a file system.
//
// Usage: cad bom [--mass] [--] FILE
//
// parse_bom_args parses the arguments after the command word. For each argument a, in order, with
// files_only false at the start:
// 1. when !files_only and a == "--": set files_only (it is not a file);
// 2. when !files_only and a == "--mass" (the whole argument, exactly): set mass. Giving it twice is
//    the same as once;
// 3. when !files_only and a starts with '-' (including "-" alone): the error "unknown option '" + a + "'";
// 4. otherwise a is the file; a second file is the error "more than one input file". An empty argument
//    does not start with '-', so it is a file.
// After the loop, no file: the error "no input file".
// An error returns std::nullopt with `error` set to the message alone, without a newline and without a
// "cad bom: " prefix; the first error in argument order wins. On success `error` is left untouched.
//
// Why --mass is an option and not the default: the plain bill opens no part file and its bytes are
// relied on; the bill with masses must read and build every used part (D-040).
// Why the option may come before or after the file, like `cad check --all`, and why `--` exists: after
// `--` everything is a file, so a file named `--mass` or `-x.asm` can still be given.
// Why an unknown option is an error and never ignored: a typo like `--masses` must not silently print
// the plain bill.
// Why these messages: they are the ones parse_names_args (cad/cli/names_cmd.hpp) gives, so `cad bom`
// reports usage errors exactly as before.
//
// Cost: O(arguments). Thread safety: reads args; writes only `error` and what it returns.
//
// Only <optional>, <span>, <string>, <string_view>.
#pragma once

#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace cad::cli {

// What `cad bom` was asked for.
struct BomOptions {
  bool mass = false;   // --mass was given: the bill with material and mass columns
  std::string file;    // the one input file
};

// Parses the arguments after the command word `bom`, by the rules the file header gives.
// In: args, the arguments after `bom`; error, left untouched on success.
// Out: the options, or std::nullopt with error set to the message alone, without a newline. An empty
// argument does not start with '-', so it is a file; whether a file was seen is tracked separately, so
// the file may legitimately be the empty string. Cost: O(arguments).
inline std::optional<BomOptions> parse_bom_args(std::span<const std::string_view> args,
                                                std::string& error) {
  bool files_only = false;
  bool mass = false;
  std::optional<std::string> file;
  for (const std::string_view a : args) {
    if (!files_only && a == "--") {
      files_only = true;
      continue;
    }
    if (!files_only && a == "--mass") {
      mass = true;
      continue;
    }
    if (!files_only && a.starts_with('-')) {
      error = "unknown option '" + std::string(a) + "'";
      return std::nullopt;
    }
    if (file) {
      error = "more than one input file";
      return std::nullopt;
    }
    file = std::string(a);
  }
  if (!file) {
    error = "no input file";
    return std::nullopt;
  }
  BomOptions options;
  options.mass = mass;
  options.file = *file;
  return options;
}

}  // namespace cad::cli
