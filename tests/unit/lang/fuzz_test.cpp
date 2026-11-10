// fuzz_test.cpp — deterministic fuzzing of the language front end: tokenize, parse_file and
// format_file (M4 exit criterion: "parser fuzzing finds no crashes").
//
// Every input must be handled without a crash, a sanitizer report or an exception. Every input that
// parses must also round-trip: its canonical text parses to the same statements and comments, and
// formatting that again gives the same text. Inputs come from four generators, each seeded so a
// failure is reproducible from the printed case number:
// - random bytes, weighted toward the characters the grammar uses;
// - mutations (insert, delete, replace, duplicate a slice) of real files;
// - random well-formed files with comments, then mutated;
// - deep nesting of blocks, parentheses, brackets and unary minus.
#include "cad/lang/ast.hpp"
#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

using namespace cad::lang;

namespace {

struct Lcg {
  std::uint64_t s;
  std::uint32_t next(std::uint32_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  }
};

void shape(const SyntaxTree& t, StmtId id, std::string& out) {
  const Statement& s = t.statements[id];
  out += "(" + s.keyword;
  for (const ExprId a : s.args) out += " " + to_sexpr(t.exprs, a);
  if (s.has_block) {
    out += " {";
    for (const StmtId c : s.body) shape(t, c, out);
    out += "}";
  }
  out += ")";
}

std::vector<std::string> comment_texts(const SyntaxTree& t) {
  std::vector<std::string> v;
  for (const CommentRecord& c : t.comments) {
    std::string s = c.text;
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r')) s.pop_back();
    v.push_back(s);
  }
  return v;
}

struct Stats {
  int inputs = 0;
  int parsed = 0;
  int bad = 0;
};

// Runs one input through the front end and checks the round trip when it parses.
void run(const std::string& src, Stats& st, const char* gen, int index) {
  ++st.inputs;
  const std::vector<Token> tokens = tokenize(src);
  SyntaxTree tree;
  std::vector<Diagnostic> diags;
  if (!parse_file(tokens, tree, diags)) {
    if (diags.size() != 1) {
      std::printf("  %s %d: failed parse appended %zu diagnostics\n", gen, index, diags.size());
      ++st.bad;
    }
    return;
  }
  ++st.parsed;
  const std::string once = format_file(tree);
  SyntaxTree again;
  std::vector<Diagnostic> d2;
  if (!parse_file(tokenize(once), again, d2)) {
    std::printf("  %s %d: canonical text does not parse: %s\n", gen, index,
                d2.empty() ? "" : d2[0].message.c_str());
    ++st.bad;
    return;
  }
  std::string a;
  std::string b;
  shape(tree, tree.root, a);
  shape(again, again.root, b);
  if (a != b) {
    std::printf("  %s %d: statements changed by formatting\n", gen, index);
    ++st.bad;
  }
  if (comment_texts(tree) != comment_texts(again)) {
    std::printf("  %s %d: comments changed by formatting\n", gen, index);
    ++st.bad;
  }
  if (format_file(again) != once) {
    std::printf("  %s %d: formatting is not idempotent\n", gen, index);
    ++st.bad;
  }
}

const char* const kSeeds[] = {
    "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n\n"
    "  setup top { access +Z }\n\n  op pocket \"cable_slot\" {\n    setup top\n"
    "    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3        # >= 6mm endmill radius\n"
    "  }\n}\n",
    "# header\n\npart {  # opens\n  a 1e-07; b -3mm\n  p f(1, # one\n   2) # two\n  x [1, 2, (3, 4)] {}\n}\n",
    "op hole \"mount\" { type \"M5x0.8\"; depth 10; pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2)) }\n",
    "a - (b - c) * -d / e.f.g(h: 1.5, i: [j, k])\n",
};

std::string random_bytes(Lcg& g) {
  static const char alphabet[] = "abcxyz_019.e+-*/()[]{},:;#\"\\ \t\n\r=%$\x01\xff";
  const std::uint32_t n = g.next(80);
  std::string s;
  for (std::uint32_t i = 0; i < n; ++i) {
    if (g.next(20) == 0) s += static_cast<char>(g.next(256));
    else s += alphabet[g.next(sizeof alphabet - 1)];
  }
  return s;
}

std::string mutate(Lcg& g, std::string s) {
  const std::uint32_t edits = 1 + g.next(4);
  static const char pieces[] = "{}()[],;:#\"\n -+.e0a";
  for (std::uint32_t e = 0; e < edits && !s.empty(); ++e) {
    const std::uint32_t at = g.next(static_cast<std::uint32_t>(s.size()));
    switch (g.next(4)) {
      case 0: s.insert(at, 1, pieces[g.next(sizeof pieces - 1)]); break;
      case 1: s.erase(at, 1 + g.next(3)); break;
      case 2: s[at] = pieces[g.next(sizeof pieces - 1)]; break;
      default: {
        const std::uint32_t len = 1 + g.next(12);
        s.insert(at, s.substr(at, len));
        break;
      }
    }
  }
  return s;
}

// A valid expression (grammar.md: one optional sign per unary, '.' and '[...]' only on a path).
std::string gen_expr(Lcg& g, int depth) {
  if (depth <= 0) {
    static const char* const leaves[] = {"8", "2.5mm", "x", "\"s\"", "1e+15", "top", "0.0001"};
    return leaves[g.next(7)];
  }
  switch (g.next(7)) {
    case 0: return gen_expr(g, depth - 1) + " + " + gen_expr(g, depth - 1);
    case 1: return "-(" + gen_expr(g, depth - 1) + ")";
    case 2: return "f(" + gen_expr(g, depth - 1) + ", k: " + gen_expr(g, depth - 1) + ")";
    case 3: return "mount[" + gen_expr(g, depth - 1) + "].bore";
    case 4: return "(" + gen_expr(g, depth - 1) + ", " + gen_expr(g, depth - 1) + ")";
    case 5: return gen_expr(g, depth - 1) + " * " + gen_expr(g, depth - 1) + " / 2";
    default: return "a - (" + gen_expr(g, depth - 1) + " - c)";
  }
}

// A separator after a statement: ';', a newline, or a comment that ends the line (a comment runs to
// the end of its line, so it can only come where a newline does).
std::string gen_sep(Lcg& g) {
  switch (g.next(5)) {
    case 0: return "; ";
    case 1: return "  # c" + std::to_string(g.next(100)) + "\n";
    case 2: return "\n# own line\n";
    default: return "\n";
  }
}

std::string gen_stmt(Lcg& g, int depth) {
  static const char* const kws[] = {"op", "setup", "depth", "x"};
  std::string s = kws[g.next(4)];
  const std::uint32_t n = g.next(3);
  for (std::uint32_t i = 0; i < n; ++i) s += " " + gen_expr(g, static_cast<int>(g.next(3)));
  if (depth > 0 && g.next(3) == 0) {
    s += g.next(4) == 0 ? " {  # open\n" : " {\n";
    const std::uint32_t k = g.next(4);
    for (std::uint32_t i = 0; i < k; ++i) s += gen_stmt(g, depth - 1) + gen_sep(g);
    s += "}";
  }
  return s;
}

}  // namespace

CAD_TEST(random_bytes) {
  Lcg g{481};
  Stats st;
  for (int i = 0; i < 20000; ++i) run(random_bytes(g), st, "bytes", i);
  CAD_CHECK(st.bad == 0);
  CAD_CHECK(st.inputs == 20000);
}

CAD_TEST(mutated_real_files) {
  Lcg g{482};
  Stats st;
  int i = 0;
  for (const char* seed : kSeeds) {
    for (int k = 0; k < 5000; ++k, ++i) run(mutate(g, seed), st, "mutated", i);
  }
  CAD_CHECK(st.bad == 0);
  CAD_CHECK(st.parsed > 1000);  // many mutations still parse, so the round trip is exercised
}

CAD_TEST(generated_files_and_their_mutations) {
  Lcg g{483};
  Stats st;
  for (int i = 0; i < 5000; ++i) {
    const std::string src = "part {\n" + gen_stmt(g, 3) + gen_sep(g) + gen_stmt(g, 3) + "\n}\n";
    run(src, st, "generated", i);
    run(mutate(g, src), st, "generated+mutated", i);
  }
  CAD_CHECK(st.bad == 0);
  CAD_CHECK(st.parsed > 5000);
}

CAD_TEST(deep_nesting) {
  Stats st;
  int i = 0;
  for (const int depth : {10, 100, 1000, 10000, 100000}) {
    const std::string d = std::to_string(depth);
    run(std::string("a ") + std::string(static_cast<std::size_t>(depth), '(') + "1" +
            std::string(static_cast<std::size_t>(depth), ')'),
        st, "parens", i++);
    run(std::string("a ") + std::string(static_cast<std::size_t>(depth), '[') + "1" +
            std::string(static_cast<std::size_t>(depth), ']'),
        st, "brackets", i++);
    run(std::string("a ") + std::string(static_cast<std::size_t>(depth), '-') + "1", st, "unary", i++);
    std::string blocks;
    for (int k = 0; k < depth; ++k) blocks += "a {";
    for (int k = 0; k < depth; ++k) blocks += "}";
    run(blocks, st, "blocks", i++);
    std::string open;
    for (int k = 0; k < depth; ++k) open += "a {";
    run(open, st, "unclosed-blocks", i++);
  }
  CAD_CHECK(st.bad == 0);
}
