// cad.cpp — the `cad` command-line program (SPEC §10). It has eleven commands:
// `cad fmt [--check] [--] [FILE...]` formats .part/.asm files in place, or standard input when no
// file is given; `cad build [--names] [-o OUT.stl] [--] FILE` builds one part file, prints what the
// build returned and writes the STL file; `cad diff [--faces | --checks | --geometry] [--asm FILE]...
// [--] OLD NEW` prints the semantic diff of two part files: without an option it prints the source diff;
// with --faces the named faces that appeared, disappeared, moved or changed; with --checks the check
// results that changed; with --geometry the volume and, when both materials are known, the mass of the
// two builds; one level per run. Each --asm FILE adds, after the diff, one `breaks mate a↔b in FILE` line
// for every mate of that assembly that the change breaks. `cad diff --git PATH OLD-FILE OLD-HEX
// OLD-MODE NEW-FILE NEW-HEX NEW-MODE` prints the same diff the way git's external diff driver reads it;
// with CAD_ASM set to a `:`-separated list of assembly files, the mates the change breaks follow the diff,
// or one `cannot check mates:` line;
// `cad check [--all] [--rules FILE] [--] FILE` checks one part file against the project rules, printing
// the failed checks or, with --all, every check; a FILE whose name ends in ".asm" is an assembly and its
// mates are checked instead: the failed mates, or with --all every mate, and --rules does not apply to it;
// `cad export [-o OUT] [--] FILE` builds one part file and writes it in another CAD program's format,
// which the extension of OUT picks — ".step" or ".stp" for STEP AP242, ".stl" for binary STL, ".3mf"
// for 3MF, ".obj" for Wavefront OBJ — and without -o, OUT is FILE's name with its
// extension replaced by ".step"; a FILE whose name ends in ".asm" is an assembly, decided by the name as
// for `cad check`: it exports as one STEP file with one solid per instance, each where the assembly places
// it, and STEP only; `cad names [--] FILE` prints every generated face name of the part with
// the statement that created it and that statement's line, one name per line; `cad explain [--] FILE
// NAME` prints what created a face of the part, the surface it lies on and the checks that name it;
// `cad mv [--] FILE OLD NEW` renames the op of a part file named OLD to NEW and records the rename as a
// `was "OLD"` statement, writing the file in place with the same temporary-file-and-rename as fmt and
// never reformatting it; `cad merge [-o OUT] [-p PATH] [--] BASE OURS THEIRS` merges two edits of one part
// file by statement — the common ancestor BASE, our side OURS, their side THEIRS — and writes the merged
// text in canonical form to OURS, or to OUT when -o names one, and writes nothing when anything conflicts;
// PATH is the name the conflict messages use for the merged file, OURS when -p is not given, and the merged
// text still goes to OUT; `cad bom [--mass] [--] FILE` prints an assembly's bill of materials, one line
// per used part with its instances; --mass adds each part's material and the mass of its row, read from
// the used part files, and a total line; `cad render [--diff OLD] [-o OUT.png] [--view
// iso|top|front|right] [--size N] [--] FILE` builds one part file and draws it as a PNG, from the
// direction --view names (default iso) at an image --size pixels on a side (default 800); without -o,
// OUT is FILE's name with its extension replaced by ".png"; a FILE whose name ends in ".asm" is an
// assembly, decided by the name as for `cad check` and `cad export`: it draws the whole assembly, every
// instance where the assembly places it, as one image; with --diff OLD it draws FILE against OLD in one
// image instead, SPEC §7.1.1's material that left, arrived and stayed — unchanged keeps the new image's
// grey, removed is red, added is green (D-064) —, and OLD is a part file: --diff with a FILE or OLD whose
// name ends in ".asm" is refused; `cad --version` prints the version.
//
// Exit statuses are those of compilers and formatters, so CI can tell "not formatted" from "bad
// usage". For fmt: 0 success; 1 a file could not be read, parsed or written, or --check found an
// unformatted input; 2 bad usage. For build: 0 the part built; 1 the file could not be read, does not
// parse, does not build, cannot be meshed or the STL file cannot be written; 2 bad usage. For the
// plain diff form: 0 no change at that level, 1 changes or with --asm a mate of a named assembly breaks,
// 2 bad usage or a file that cannot be read, does not parse, or (with --faces or --checks) is not a part,
// does not build or has rules that do not apply; with --asm, 2 also for a named assembly that cannot be
// read or understood, or a part that does not build. The git form always exits 0 and reports its problems
// on standard output.
// For check: 0 every check passes, or for an assembly every mate; 1 a check or a mate fails; 2 bad usage
// or the file cannot be checked: a file that cannot be read or does not parse, a part that does not
// build, a rule error, or --rules given for an assembly.
// For export: 0 the file was written; 1 the part cannot be read, parsed, built or written in that
// format, or the output cannot be written, or a used part of an assembly cannot be read, parsed or built,
// or an assembly has no instance; 2 bad usage or an assembly with a format other than STEP.
// For names: 0 the names were printed; 1 the part cannot be read, parsed or built; 2 bad usage.
// For explain: 0 the explanation was printed; 1 the part cannot be read, parsed or built or has no face
// of that name; 2 bad usage.
// For mv: 0 the op was renamed; 1 the file cannot be read or written, or the rename is refused; 2 bad
// usage.
// For merge: 0 the file merged; 1 conflicts — statement conflicts, or semantic ones: the merged part does
// not build, or fails a check both parents passed; 2 bad usage or a file that cannot be read, parsed or
// written.
// For bom: 0 the bill of materials was printed; 1 the assembly cannot be read or parsed, is not an
// assembly, or has a bad `use` or `instance` statement, or — with --mass — a used part cannot be read,
// parsed or built; 2 bad usage.
// For render: 0 the image was written; 1 the part cannot be read, parsed, built, meshed or rendered, or
// the image cannot be written, or — for a FILE whose name ends in ".asm" — the assembly cannot be read,
// parsed or placed, or has no instance, or one of its used parts cannot be read, parsed or built, or —
// with --diff OLD — OLD cannot be read or does not build or render; 2 bad usage, --diff with a FILE or OLD
// whose name ends in ".asm".
// Apart from that git form, everything about usage and errors goes to stderr.
//
// A repository turns the diff command on as git's diff driver with these two settings:
//   git config diff.cad.command "cad diff --git"
//   *.part diff=cad            (in .gitattributes)
// and the merge command on as its merge driver with these two:
//   git config merge.cad.driver "cad merge -p %P %O %A %B"
//   echo '*.part merge=cad' >> .gitattributes
//
// A file is replaced by writing the new text to `F.fmt-tmp`, closing it and std::rename-ing it onto
// F, so a write that fails or is interrupted never leaves F half-written. The temporary file is
// removed when any of those steps fails. The STL file of `cad build` goes through the same temporary
// file and rename.
//
// Every decision (what canonical formatting is, which arguments are valid, what an error says, what a
// build prints and in what order) lives in cad/cli/fmt.hpp, cad/cli/build_cmd.hpp,
// cad/cli/build_run.hpp, cad/cli/diff_cmd.hpp, cad/cli/diff_impact.hpp, cad/cli/path_text.hpp,
// cad/cli/check_cmd.hpp, cad/cli/asm_check.hpp, cad/cli/asm_export.hpp, cad/cli/export_cmd.hpp,
// cad/cli/export_run.hpp, cad/cli/names_cmd.hpp, cad/cli/explain_cmd.hpp, cad/cli/mv_cmd.hpp,
// cad/cli/merge_cmd.hpp, cad/cli/merge_check.hpp, cad/cli/bom_args.hpp, cad/cli/bom_cmd.hpp,
// cad/cli/render_cmd.hpp, cad/cli/render_diff_cmd.hpp and cad/cli/asm_render.hpp; this file only reads
// files, calls them, writes files and prints.
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/cli/asm_check.hpp"
#include "cad/cli/asm_export.hpp"
#include "cad/cli/asm_render.hpp"
#include "cad/cli/bom_args.hpp"
#include "cad/cli/bom_cmd.hpp"
#include "cad/cli/build_cmd.hpp"
#include "cad/cli/build_run.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/cli/diff_cmd.hpp"
#include "cad/cli/diff_impact.hpp"
#include "cad/cli/explain_cmd.hpp"
#include "cad/cli/export_cmd.hpp"
#include "cad/cli/export_run.hpp"
#include "cad/cli/fmt.hpp"
#include "cad/cli/merge_check.hpp"
#include "cad/cli/merge_cmd.hpp"
#include "cad/cli/mv_cmd.hpp"
#include "cad/cli/names_cmd.hpp"
#include "cad/cli/path_text.hpp"
#include "cad/cli/render_cmd.hpp"
#include "cad/cli/render_diff_cmd.hpp"
#include "cad/core/version.hpp"

namespace {

constexpr const char kUsage[] = "usage: cad fmt [--check] [--] [FILE...]\n"
                                "       cad build [--names] [-o OUT.stl] [--] FILE\n"
                                "       cad diff [--faces | --checks | --geometry] [--asm FILE]"
                                "... [--] OLD NEW\n"
                                "       cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE "
                                "NEW-HEX NEW-MODE\n"
                                "       cad check [--all] [--rules FILE] [--] FILE\n"
                                "       cad export [-o OUT] [--face NAME] [--] FILE\n"
                                "       cad names [--] FILE\n"
                                "       cad explain [--] FILE NAME\n"
                                "       cad mv [--] FILE OLD NEW\n"
                                "       cad merge [-o OUT] [-p PATH] [--] BASE OURS THEIRS\n"
                                "       cad bom [--mass] [--] FILE\n"
                                "       cad render [--diff OLD] [-o OUT.png] [--view iso|top|front|right] [--size N] [--] FILE\n";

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

// Handles `cad build` with the arguments after the command word; returns the exit status. What the
// build decided (status, stdout text, stderr text, STL bytes) comes from cad::cli::run_build; this
// reads the one input file, prints that text and writes the STL file when -o named one.
int run_build_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::BuildOptions> options = cad::cli::parse_build_args(args, error);
  if (!options) {
    write_all(stderr, "cad build: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::optional<std::string> contents = read_file(options->file);
  if (!contents) {
    write_all(stderr, "cad build: cannot read '" + options->file + "'\n");
    return 1;
  }

  const cad::cli::BuildRun run = cad::cli::run_build(*contents, options->file, *options);
  write_all(stdout, run.out);
  write_all(stderr, run.err);
  if (run.status != 0) {
    return run.status;
  }

  if (!options->stl.empty()) {
    const std::string_view bytes(reinterpret_cast<const char*>(run.stl.data()), run.stl.size());
    if (!write_replacing(options->stl, bytes)) {
      write_all(stderr, "cad build: cannot write '" + options->stl + "'\n");
      return 1;
    }
  }
  return 0;
}

// Handles `cad diff` with the arguments after the command word; returns the exit status. What the diff
// decided (status, stdout text, stderr text) comes from cad::cli::run_diff; this reads the two files
// and prints that text. A file that cannot be read ends the call: the plain form reports it on stderr
// with status 2, the git form on stdout with status 0. The git form never exits non-zero because a
// non-zero exit makes git stop the whole `git diff`, which would hide every other file's diff.
// Each --asm FILE is read after the two part files, so a part that cannot be read is reported first, and
// cad::cli::diff_impact gives the `breaks mate a↔b in FILE` lines of the named assemblies: those lines
// go after the diff's own text whatever its level, because they are a consequence of the change. An
// assembly that cannot be read, or that cad::cli::diff_impact reports an error for, gives status 2 with
// that error on stderr and nothing on stdout: a diff that printed its text and silently skipped the
// impact would look complete. Status 1 means there is something to look at, so a broken mate on its own
// gives 1. The git form takes its assemblies from the CAD_ASM environment variable, a `:`-separated list
// of assembly files, because git fixes the arguments of its diff driver and cannot pass --asm (D-047).
// Everything it adds for the mates goes to stdout and its status stays what the diff gave: a non-zero exit
// makes git stop the whole `git diff`, so an assembly that cannot be read or understood is one
// `cannot check mates:` line. The part is matched by the path git names it by, because the two files git
// hands over are temporary copies. A new or deleted file has one side as /dev/null and no before and
// after, so no mates are judged for it. The plain form below ignores CAD_ASM: it has --asm.
int run_diff_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::DiffOptions> options = cad::cli::parse_diff_args(args, error);
  if (!options) {
    write_all(stderr, "cad diff: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::string* const files[2] = {&options->old_file, &options->new_file};
  cad::cli::DiffInput inputs[2];
  for (std::size_t side = 0; side < 2; ++side) {
    const std::string& file = *files[side];
    cad::cli::DiffInput& input = inputs[side];
    input.name = options->git ? options->path : file;
    if (options->git && file == "/dev/null") {
      input.present = false;
      continue;
    }
    const std::optional<std::string> contents = read_file(file);
    if (!contents) {
      if (options->git) {
        write_all(stdout, "cad diff " + options->path +
                              "\ncannot compare: cannot read '" + file + "'\n");
        return 0;
      }
      write_all(stderr, "cad diff: cannot read '" + file + "'\n");
      return 2;
    }
    input.text = *contents;
  }

  std::vector<cad::cli::AsmText> asms;
  asms.reserve(options->asms.size());
  for (const std::string& asm_file : options->asms) {
    std::optional<std::string> asm_contents = read_file(asm_file);
    if (!asm_contents) {
      write_all(stderr, "cad diff: cannot read '" + asm_file + "'\n");
      return 2;
    }
    asms.push_back(cad::cli::AsmText{asm_file, std::move(*asm_contents)});
  }

  const cad::cli::DiffRun run = cad::cli::run_diff(*options, inputs[0], inputs[1]);
  if (options->git) {
    write_all(stdout, run.out);
    write_all(stderr, run.err);
    const char* const env_value = std::getenv("CAD_ASM");
    if (env_value != nullptr && inputs[0].present && inputs[1].present) {
      std::vector<cad::cli::AsmText> git_asms;
      for (const std::string& git_asm : cad::cli::split_path_list(env_value)) {
        const std::optional<std::string> git_contents = read_file(git_asm);
        if (!git_contents) {
          write_all(stdout, "cannot check mates: cannot read '" + git_asm + "'\n");
          return run.status;
        }
        git_asms.push_back(cad::cli::AsmText{git_asm, *git_contents});
      }
      const cad::cli::MateImpact git_impact =
          cad::cli::diff_impact(inputs[0].text, inputs[0].name, inputs[1].text, inputs[1].name,
                                git_asms);
      if (git_impact.status != 0) {
        write_all(stdout, "cannot check mates: " + git_impact.err);
      } else {
        write_all(stdout, git_impact.out);
      }
    }
    return run.status;
  }
  if (run.status == 2 || asms.empty()) {
    write_all(stdout, run.out);
    write_all(stderr, run.err);
    return run.status;
  }

  const cad::cli::MateImpact impact = cad::cli::diff_impact(
      inputs[0].text, inputs[0].name, inputs[1].text, inputs[1].name, asms);
  if (impact.status != 0) {
    write_all(stderr, impact.err);
    return 2;
  }
  write_all(stdout, run.out);
  write_all(stdout, impact.out);
  write_all(stderr, run.err);
  return (run.status != 0 || !impact.out.empty()) ? 1 : 0;
}

// Handles `cad check` with the arguments after the command word; returns the exit status. What the
// checks decided (status, stdout text, stderr text) comes from cad::cli::run_check; this reads the part
// file and, when --rules named one, the project rule file. The part is read first, so a part that
// cannot be read is reported even when the rule file is missing too. A file whose name ends in ".asm" is
// an assembly instead: cad::cli::run_asm_check decides what its mates report, and this reads the assembly
// file and gives run_asm_check a callback that reads a part file by path — which part files those are and
// where they are comes from the assembly's own path, so the command works from any working directory.
// --rules is refused for an assembly before any file is read.
int run_check_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::CheckOptions> options = cad::cli::parse_check_args(args, error);
  if (!options) {
    write_all(stderr, "cad check: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  if (std::string_view(options->file).ends_with(".asm")) {
    if (!options->rules.empty()) {
      write_all(stderr, "cad check: --rules does not apply to an assembly\n");
      write_all(stderr, kUsage);
      return 2;
    }
    const std::optional<std::string> asm_contents = read_file(options->file);
    if (!asm_contents) {
      write_all(stderr, "cad check: cannot read '" + options->file + "'\n");
      return 2;
    }
    const cad::cli::ReadFile read = [](const std::string& path, std::string& text) {
      std::optional<std::string> part = read_file(path);
      if (!part) {
        return false;
      }
      text = std::move(*part);
      return true;
    };
    const cad::cli::AsmCheckRun run =
        cad::cli::run_asm_check(*asm_contents, options->file, read, options->all);
    write_all(stdout, run.out);
    write_all(stderr, run.err);
    return run.status;
  }

  const std::optional<std::string> contents = read_file(options->file);
  if (!contents) {
    write_all(stderr, "cad check: cannot read '" + options->file + "'\n");
    return 2;
  }

  std::optional<std::string> rules;
  if (!options->rules.empty()) {
    rules = read_file(options->rules);
    if (!rules) {
      write_all(stderr, "cad check: cannot read '" + options->rules + "'\n");
      return 2;
    }
  }

  const cad::cli::CheckRun run =
      cad::cli::run_check(*contents, *options, rules ? &*rules : nullptr);
  write_all(stdout, run.out);
  write_all(stderr, run.err);
  return run.status;
}

// Handles `cad export` with the arguments after the command word; returns the exit status. What the
// export decided (status, the bytes of the output file, the line to print) comes from
// cad::cli::run_export; this reads the part file, writes the bytes and prints. The "wrote" line goes to
// stdout only once the file is written, because a run that printed it and then failed to write would
// tell the reader about a file that is not there.
// A file whose name ends in ".asm" is an assembly, decided by the name as for `cad check` so the format
// can be refused before anything is read. It exports as STEP only: the mesh formats and DXF describe one
// part or one face, and an assembly in them is a later decision — writing something else under the
// asked-for name would be worse than refusing. cad::cli::asm_step_text returns the STEP text and the
// assembly's name and is handed the reader lambda `cad check` and `cad bom` use for a used part file.
// Nothing is written when the export fails: write_replacing is reached only with the whole text in hand.
// The line printed for an assembly is the part export's `<name>: wrote <file>`, with the assembly's name.
int run_export_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::ExportOptions> options = cad::cli::parse_export_args(args, error);
  if (!options) {
    write_all(stderr, "cad export: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const bool assembly = std::string_view(options->file).ends_with(".asm");
  if (assembly && options->format != cad::cli::ExportFormat::step) {
    write_all(stderr, "cad export: an assembly is exported as STEP only\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::optional<std::string> contents = read_file(options->file);
  if (!contents) {
    write_all(stderr, "cad export: cannot read '" + options->file + "'\n");
    return 1;
  }

  if (assembly) {
    const cad::cli::ReadFile read = [](const std::string& path, std::string& text) {
      std::optional<std::string> part = read_file(path);
      if (!part) {
        return false;
      }
      text = std::move(*part);
      return true;
    };
    const cad::cli::AsmExport exported = cad::cli::asm_step_text(*contents, options->file, read);
    if (exported.status != 0) {
      write_all(stderr, exported.err);
      return exported.status;
    }
    if (!write_replacing(options->out, exported.text)) {
      write_all(stderr, "cad export: cannot write '" + options->out + "'\n");
      return 1;
    }
    write_all(stdout, exported.asm_name + ": wrote " + options->out + "\n");
    return 0;
  }

  const cad::cli::ExportRun run = cad::cli::run_export(*contents, *options);
  if (run.status != 0) {
    write_all(stderr, run.err);
    return run.status;
  }

  const std::string_view bytes(reinterpret_cast<const char*>(run.bytes.data()), run.bytes.size());
  if (!write_replacing(options->out, bytes)) {
    write_all(stderr, "cad export: cannot write '" + options->out + "'\n");
    return 1;
  }
  write_all(stdout, run.out);
  return 0;
}

// Handles `cad render` with the arguments after the command word; returns the exit status. What the
// render decided (status, the bytes of the PNG, the line to print) comes from cad::cli::run_render,
// cad::cli::run_asm_render or, with --diff OLD, cad::cli::run_render_diff; this reads the files, writes
// the bytes and prints, the way `cad export` does for a part. The "wrote" line goes to stdout only once
// the file is written, because a run that printed it and then failed to write would tell the reader about
// a file that is not there. Nothing is written when a file cannot be read or the run fails.
// With --diff, FILE is read first and OLD second: FILE is the subject, its "cannot read" line is the
// first of the two, and run_render_diff reports FILE's errors before OLD's, so the two files are read and
// their errors reported in the same order.
// A file whose name ends in ".asm" is an assembly drawn whole, by cad::cli::run_asm_render. The name
// decides it, as for `cad check` and `cad export` (D-060 point 1), so which kind of file it is gets
// settled before anything is read. The used parts are opened with the same reader lambda `cad export`
// builds for an assembly: the run stays testable without a disk, and load_used_parts finds the parts from
// the assembly's folder.
int run_render_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::RenderOptions> options = cad::cli::parse_render_args(args, error);
  if (!options) {
    write_all(stderr, "cad render: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::optional<std::string> contents = read_file(options->file);
  if (!contents) {
    const std::string file = options->file;
    write_all(stderr, "cad render: cannot read '" + file + "'\n");
    return 1;
  }

  std::optional<std::string> old_contents;
  if (!options->diff.empty()) {
    old_contents = read_file(options->diff);
    if (!old_contents) {
      const std::string old_file = options->diff;
      write_all(stderr, "cad render: cannot read '" + old_file + "'\n");
      return 1;
    }
  }

  const cad::cli::RenderRun run = [&] {
    if (old_contents) {
      return cad::cli::run_render_diff(*old_contents, *contents, *options);
    }
    if (std::string_view(options->file).ends_with(".asm")) {
      const cad::cli::ReadFile read = [](const std::string& path, std::string& text) {
        std::optional<std::string> part = read_file(path);
        if (!part) {
          return false;
        }
        text = std::move(*part);
        return true;
      };
      return cad::cli::run_asm_render(*contents, *options, read);
    }
    return cad::cli::run_render(*contents, *options);
  }();
  if (run.status != 0) {
    write_all(stderr, run.err);
    return run.status;
  }

  const std::string_view bytes(reinterpret_cast<const char*>(run.bytes.data()), run.bytes.size());
  if (!write_replacing(options->out, bytes)) {
    write_all(stderr, "cad render: cannot write '" + options->out + "'\n");
    return 1;
  }
  write_all(stdout, run.out);
  return 0;
}

// Handles `cad names` with the arguments after the command word; returns the exit status. What the run
// decided (status, the name table, the one error line) comes from cad::cli::run_names; this reads the part
// file and prints that text.
int run_names_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<std::string> file = cad::cli::parse_names_args(args, error);
  if (!file) {
    write_all(stderr, "cad names: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::optional<std::string> contents = read_file(*file);
  if (!contents) {
    write_all(stderr, "cad names: cannot read '" + *file + "'\n");
    return 1;
  }

  const cad::cli::NamesRun run = cad::cli::run_names(*contents, *file);
  write_all(stdout, run.out);
  write_all(stderr, run.err);
  return run.status;
}

// Handles `cad bom` with the arguments after the command word; returns the exit status. What the run
// decided (status, the bill of materials, the one error line) comes from cad::cli::run_bom; this reads the
// assembly file and prints that text. --mass asks for each part's material and mass, so this also hands
// run_bom the reader lambda it uses to open a used part file — the same one `cad check` uses for an
// assembly, and run_bom resolves the part paths from the assembly's own path, so the command works from any
// working directory. Without --mass no reader is given and no part file is opened.
int run_bom_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::BomOptions> options = cad::cli::parse_bom_args(args, error);
  if (!options) {
    write_all(stderr, "cad bom: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::optional<std::string> contents = read_file(options->file);
  if (!contents) {
    write_all(stderr, "cad bom: cannot read '" + options->file + "'\n");
    return 1;
  }

  const cad::cli::ReadFile read = [](const std::string& path, std::string& text) {
    std::optional<std::string> part = read_file(path);
    if (!part) {
      return false;
    }
    text = std::move(*part);
    return true;
  };
  const cad::cli::BomRun run =
      cad::cli::run_bom(*contents, options->file, options->mass ? &read : nullptr);
  write_all(stdout, run.out);
  write_all(stderr, run.err);
  return run.status;
}

// Handles `cad explain` with the arguments after the command word; returns the exit status. What the run
// decided (status, the explanation, the one error line) comes from cad::cli::run_explain; this reads the
// part file and prints that text.
int run_explain_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::ExplainOptions> options =
      cad::cli::parse_explain_args(args, error);
  if (!options) {
    write_all(stderr, "cad explain: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::optional<std::string> contents = read_file(options->file);
  if (!contents) {
    write_all(stderr, "cad explain: cannot read '" + options->file + "'\n");
    return 1;
  }

  const cad::cli::ExplainRun run = cad::cli::run_explain(*contents, options->file, options->name);
  write_all(stdout, run.out);
  write_all(stderr, run.err);
  return run.status;
}

// Handles `cad mv` with the arguments after the command word; returns the exit status. What the rename
// decided (status, the new text, the line to print, why a rename was refused) comes from
// cad::cli::rename_op; this reads the part file, replaces it in place the way fmt does and prints. The file
// is written only once the rename succeeded, so a refused rename leaves it untouched, and the "renamed"
// line goes to stdout only once the file is written, because a run that printed it and then failed to
// write would tell the reader about a rename that did not happen.
int run_mv_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::MvOptions> options = cad::cli::parse_mv_args(args, error);
  if (!options) {
    write_all(stderr, "cad mv: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::optional<std::string> contents = read_file(options->file);
  if (!contents) {
    write_all(stderr, "cad mv: cannot read '" + options->file + "'\n");
    return 1;
  }

  const cad::cli::MvRun run =
      cad::cli::rename_op(*contents, options->file, options->old_name, options->new_name);
  if (run.status != 0) {
    write_all(stderr, run.err);
    return run.status;
  }

  if (!write_replacing(options->file, run.text)) {
    write_all(stderr, "cad mv: cannot write '" + options->file + "'\n");
    return 1;
  }
  write_all(stdout, run.out);
  return 0;
}

// Handles `cad merge` with the arguments after the command word; returns the exit status. What the merge
// of statements decided (status, the merged text, the conflict report) comes from cad::cli::merge_sources;
// whether the merged part builds and passes every check both parents passed comes from
// cad::cli::semantic_conflicts; this reads the three files, runs that check and writes OUT. The semantic
// check runs on the merged text before anything is written because a merged part that does not build, or
// that fails a check both parents passed, is a conflict like two values for one parameter is: OURS and OUT
// stay exactly as they were and a person resolves it. Nothing is printed on success because git calls this
// as a merge driver, whose output would land in the middle of git's own report.
int run_merge_command(std::span<const std::string_view> args) {
  std::string error;
  const std::optional<cad::cli::MergeOptions> options = cad::cli::parse_merge_args(args, error);
  if (!options) {
    write_all(stderr, "cad merge: " + error + "\n");
    write_all(stderr, kUsage);
    return 2;
  }

  const std::string* const files[3] = {&options->base, &options->ours, &options->theirs};
  std::string texts[3];
  for (std::size_t side = 0; side < 3; ++side) {
    const std::optional<std::string> contents = read_file(*files[side]);
    if (!contents) {
      write_all(stderr, "cad merge: cannot read '" + *files[side] + "'\n");
      return 2;
    }
    texts[side] = *contents;
  }

  const cad::cli::MergeRun run = cad::cli::merge_sources(texts[0], texts[1], texts[2], *options);
  if (run.status != 0) {
    write_all(stderr, run.err);
    return run.status;
  }

  const std::string semantic_name = options->path.empty() ? options->out : options->path;
  const std::string semantic =
      cad::cli::semantic_conflicts(texts[1], texts[2], run.text, semantic_name);
  if (!semantic.empty()) {
    const std::string conflict_name = options->path.empty() ? options->ours : options->path;
    write_all(stderr, semantic);
    write_all(stderr, "cad merge: semantic conflict in " + conflict_name + "\n");
    return 1;
  }

  if (!write_replacing(options->out, run.text)) {
    write_all(stderr, "cad merge: cannot write '" + options->out + "'\n");
    return 2;
  }
  return 0;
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
  } else if (command == "build") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_build_command(std::span<const std::string_view>(args));
  } else if (command == "diff") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_diff_command(std::span<const std::string_view>(args));
  } else if (command == "check") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_check_command(std::span<const std::string_view>(args));
  } else if (command == "export") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_export_command(std::span<const std::string_view>(args));
  } else if (command == "names") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_names_command(std::span<const std::string_view>(args));
  } else if (command == "explain") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_explain_command(std::span<const std::string_view>(args));
  } else if (command == "mv") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_mv_command(std::span<const std::string_view>(args));
  } else if (command == "merge") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_merge_command(std::span<const std::string_view>(args));
  } else if (command == "bom") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_bom_command(std::span<const std::string_view>(args));
  } else if (command == "render") {
    std::vector<std::string_view> args;
    args.reserve(static_cast<std::size_t>(argc) - 2);
    for (int i = 2; i < argc; ++i) {
      args.emplace_back(argv[i]);
    }
    status = run_render_command(std::span<const std::string_view>(args));
  } else {
    write_all(stderr, "cad: unknown command '" + std::string(command) + "'\n");
    write_all(stderr, kUsage);
    status = 2;
  }
  std::fflush(stdout);
  std::fflush(stderr);
  return status;
}
