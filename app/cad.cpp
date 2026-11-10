// cad.cpp — the `cad` command-line program (SPEC §10). It has one command so far, `fmt`:
// `cad fmt [--check] [--] [FILE...]` formats .part/.asm files in place, or standard input when no
// file is given; `cad --version` prints the version.
//
// Exit statuses are those of compilers and formatters, so CI can tell "not formatted" from "bad
// usage": 0 success; 1 a file could not be read, parsed or written, or --check found an unformatted
// input; 2 bad usage. Everything about usage and errors goes to stderr.
//
// A file is replaced by writing the new text to `F.fmt-tmp`, closing it and std::rename-ing it onto
// F, so a write that fails or is interrupted never leaves F half-written. The temporary file is
// removed when any of those steps fails.
//
// Every decision (what canonical formatting is, which arguments are valid, what an error says) lives
// in cad/cli/fmt.hpp; this file only reads files, calls it, writes files and prints.
#include <cstdio>
#include <fstream>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/fmt.hpp"
#include "cad/core/version.hpp"

namespace {

constexpr const char kUsage[] = "usage: cad fmt [--check] [--] [FILE...]\n";

// Writes text to the C stream out. Output failures are not reported; no exit status covers them.
void write_all(std::FILE* out, std::string_view text) {
  if (!text.empty()) {
    std::fwrite(text.data(), 1, text.size(), out);
  }
}

// Appends the rest of in to text, as bytes, reading it in chunks so a pipe or terminal works as well
// as a file. Returns false if a read failed part-way (badbit); reaching the end is not a failure.
bool read_all(std::istream& in, std::string& text) {
  char chunk[65536];
  for (;;) {
    in.read(chunk, static_cast<std::streamsize>(sizeof chunk));
    const std::size_t got = static_cast<std::size_t>(in.gcount());
    text.append(chunk, got);
    if (!in) {
      break;
    }
  }
  return !in.bad();
}

// Reads all of the file at path as bytes. Returns std::nullopt if it cannot be opened or read.
std::optional<std::string> read_file(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) {
    return std::nullopt;
  }
  std::string contents;
  if (!read_all(in, contents)) {
    return std::nullopt;
  }
  return contents;
}

// Reads all of standard input as bytes, giving what was read before any read failure. std::cin is
// byte-for-byte on POSIX; a Windows build must switch stdin to binary mode first (_setmode), or CRLF
// input would reach the formatter as LF and --check would miss it.
std::string read_stdin() {
  std::string contents;
  read_all(std::cin, contents);
  return contents;
}

// Replaces the file at path with text: the text goes to path + ".fmt-tmp", which is closed and then
// renamed onto path. Returns false if any step failed, having removed the temporary file.
bool write_replacing(const std::string& path, std::string_view text) {
  const std::string temporary = path + ".fmt-tmp";
  {
    std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
      std::remove(temporary.c_str());
      return false;
    }
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    out.close();
    if (!out) {
      std::remove(temporary.c_str());
      return false;
    }
  }
  if (std::rename(temporary.c_str(), path.c_str()) != 0) {
    std::remove(temporary.c_str());
    return false;
  }
  return true;
}

// Handles `cad fmt` with the arguments after the command word; returns the exit status.
int run_fmt(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::FmtOptions> options = cad::cli::parse_fmt_args(args, error);
  if (!options) {
    write_all(stderr, "cad fmt: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  if (options->files.empty()) {
    const std::string input = read_stdin();
    const cad::cli::FmtResult r = cad::cli::format_source(input, "<stdin>");
    if (!r.ok) {
      write_all(stderr, r.error);
      return 1;
    }
    if (options->check) {
      if (r.text != input) {
        write_all(stdout, "<stdin>\n");
        return 1;
      }
      return 0;
    }
    write_all(stdout, r.text);
    return 0;
  }

  int status = 0;
  for (const std::string& file : options->files) {
    const std::optional<std::string> contents = read_file(file);
    if (!contents) {
      write_all(stderr, "cad fmt: cannot read '" + file + "'\n");
      status = 1;
      continue;
    }
    const cad::cli::FmtResult r = cad::cli::format_source(*contents, file);
    if (!r.ok) {
      write_all(stderr, r.error);
      status = 1;
      continue;
    }
    if (r.text == *contents) {
      continue;
    }
    if (options->check) {
      write_all(stdout, file + "\n");
      status = 1;
      continue;
    }
    if (!write_replacing(file, r.text)) {
      write_all(stderr, "cad fmt: cannot write '" + file + "'\n");
      status = 1;
    }
  }
  return status;
}

}  // namespace

int main(int argc, char** argv) {
  int status = 0;
  if (argc < 2) {
    write_all(stderr, kUsage);
    status = 2;
  } else if (const std::string_view command(argv[1]); command == "--version") {
    write_all(stdout, std::string("cad ") + std::string(cad::core::version()) + "\n");
  } else if (command == "fmt") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_fmt(std::span<const std::string_view>(args));
  } else {
    write_all(stderr, "cad: unknown command '" + std::string(command) + "'\n");
    write_all(stderr, kUsage);
    status = 2;
  }
  std::fflush(stdout);
  std::fflush(stderr);
  return status;
}
