// cad_bench.cpp — the benchmark program whose output is the project's timing baseline (M1,
// SPEC §13 "benchmark baselines recorded"). It runs a fixed list of benchmarks with
// cad::core::measure and prints one CSV row per benchmark with cad::core::format_bench_row.
//
// How to run it: build the release preset and run the binary there; the supervisor records that
// output as the first baseline and a later slowdown shows up as a diff against that file.
// `cad_bench --quick` takes 3 samples instead of 21 and exists for the bench_smoke format check,
// not for a baseline.
//
// Output: stdout is kBenchCsvHeader, a newline, then one row per benchmark in the fixed order below,
// each followed by a newline. Nothing else is written to stdout, so it can be redirected straight
// into the baseline file. The running total of every benchmark's result goes to stderr as
// "sink <value>", which keeps this program alive in the eyes of the reader: it proves the bodies
// really ran.
//
// Two rules keep the measured numbers about the work being measured:
//   * inputs are built once, before the benchmark that uses them, never inside a body — otherwise
//     every sample would pay allocation and random-number generation along with the kernel code,
//     and the row would report the allocator rather than the predicate;
//   * every body adds its result into one double sink owned by main — a body whose value is thrown
//     away can be optimised away entirely, which would time an empty loop.
//
// Random inputs come from the same generator the tests use, seeded with 2026 for each benchmark, so
// the inputs of a run are fixed and two runs measure the same data.
#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/core/bench.hpp"
#include "cad/core/chunking.hpp"
#include "cad/core/function_ref.hpp"
#include "cad/core/hash.hpp"
#include "cad/core/parallel.hpp"
#include "cad/core/thread_pool.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/dense.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/predicates.hpp"
#include "cad/math/predicates3d.hpp"

namespace {

// The tests' generator. uniform() returns a value in [-1, 1).
struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

// Sample counts: the default for a recorded baseline, and the small count --quick asks for.
constexpr std::size_t kDefaultSamples = 21;
constexpr std::size_t kQuickSamples = 3;

using Point2 = cad::math::Point2;
using Point3 = cad::math::Point3;

// The grammar's example (docs/lang/grammar.md), tokenized and parsed by the lang benchmarks.
constexpr std::string_view kExampleText =
    R"LANG(part "bracket" {
  units mm
  material "6061-T6"
  process mill_3axis { stock block(100, 60, 20) }

  setup top { access +Z }

  op pocket "cable_slot" {
    setup top
    profile rect(center: (50, 30), size: (40, 12))
    depth 8
    corner_radius 3        # >= 6mm endmill radius
  }
}
)LANG";

// Measures one benchmark and writes its row to stdout. body is the work; name and the two counts go
// straight to measure and format_bench_row.
void run_bench(std::string_view name, std::size_t samples, std::size_t calls_per_sample,
               cad::core::FunctionRef<void()> body) {
  std::cout << cad::core::format_bench_row(name, cad::core::measure(body, samples, calls_per_sample))
            << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  std::size_t samples = kDefaultSamples;
  if (argc == 1) {
  } else if (argc == 2 && std::string_view(argv[1]) == "--quick") {
    samples = kQuickSamples;
  } else {
    std::cerr << "usage: cad_bench [--quick]\n";
    return 2;
  }

  std::cout << cad::core::kBenchCsvHeader << '\n';
  double sink = 0.0;

  // core/fnv1a64_1mib: hashing a 1 MiB string, the throughput case for the hash.
  {
    std::string data(1048576, '\0');
    for (std::size_t i = 0; i < data.size(); ++i) {
      data[i] = static_cast<char>(i * 31 % 256);
    }
    run_bench("core/fnv1a64_1mib", samples, 4,
              [&] { sink += static_cast<double>(cad::core::fnv1a64(data) & 0xffffULL); });
  }

  // core/parallel_reduce_1m: summing 1,000,000 doubles over a 4-worker pool at a 65536-item grain,
  // the chunked-reduction path the kernel's parallel loops use.
  {
    cad::core::ThreadPool pool(4);
    std::vector<double> values(1000000);
    Lcg rng{2026};
    for (double& v : values) {
      v = rng.uniform();
    }
    run_bench(
        "core/parallel_reduce_1m", samples, 4, [&] {
          sink += cad::core::parallel_reduce(
              pool, values.size(), 65536, 0.0,
              [&](cad::core::Range r) {
                double sum = 0.0;
                for (std::size_t i = r.begin; i < r.end; ++i) {
                  sum += values[i];
                }
                return sum;
              },
              [](double a, const double& b) { return a + b; });
        });
  }

  // math/orient2d_random: the 2D orientation predicate on 1024 triples of random points.
  {
    std::vector<std::array<Point2, 3>> triples(1024);
    Lcg rng{2026};
    for (auto& t : triples) {
      for (auto& p : t) {
        p = Point2{rng.uniform(), rng.uniform()};
      }
    }
    run_bench("math/orient2d_random", samples, 100, [&] {
      double sum = 0.0;
      for (const auto& t : triples) {
        sum += static_cast<double>(cad::math::orient2d(t[0], t[1], t[2]));
      }
      sink += sum;
    });
  }

  // math/orient2d_degenerate: the same predicate on 1024 collinear triples, the case the filtered
  // test hands to the exact path.
  {
    std::vector<std::array<Point2, 3>> triples(1024);
    for (std::size_t i = 0; i < triples.size(); ++i) {
      const double t = 0.1 * static_cast<double>(i + 1);
      triples[i] = {Point2{t, t}, Point2{2.0 * t, 2.0 * t}, Point2{3.0 * t, 3.0 * t}};
    }
    run_bench("math/orient2d_degenerate", samples, 10, [&] {
      double sum = 0.0;
      for (const auto& t : triples) {
        sum += static_cast<double>(cad::math::orient2d(t[0], t[1], t[2]));
      }
      sink += sum;
    });
  }

  // math/orient3d_random: the exact 3D orientation predicate on random points.
  {
    std::vector<std::array<Point3, 4>> quads(1024);
    Lcg rng{2026};
    for (auto& q : quads) {
      for (auto& p : q) {
        p = Point3{rng.uniform(), rng.uniform(), rng.uniform()};
      }
    }
    run_bench("math/orient3d_random", samples, 100, [&] {
      double sum = 0.0;
      for (const auto& q : quads) {
        sum += static_cast<double>(cad::math::orient3d(q[0], q[1], q[2], q[3]));
      }
      sink += sum;
    });
  }

  // math/solve_linear_8: one 8x8 dense solve, the copy included so the body is what a caller does
  // (the solver overwrites its inputs).
  {
    std::array<double, 64> a{};
    std::array<double, 8> b{};
    Lcg rng{2026};
    for (double& v : a) {
      v = rng.uniform();
    }
    for (std::size_t i = 0; i < 8; ++i) {
      a[i * 8 + i] += 8.0;
    }
    for (double& v : b) {
      v = rng.uniform();
    }
    run_bench("math/solve_linear_8", samples, 1000, [&] {
      std::array<double, 64> work_a = a;
      std::array<double, 8> work_b = b;
      cad::math::solve_linear(work_a, work_b, 8, 1e-12);
      sink += work_b[0];
    });
  }

  // lang/tokenize_example: the lexer on the grammar's example file.
  {
    const std::string text(kExampleText);
    run_bench("lang/tokenize_example", samples, 1000, [&] {
      sink += static_cast<double>(cad::lang::tokenize(text).size());
    });
  }

  // lang/parse_example: the parser on that file's tokens. The tree and the diagnostics are built
  // inside the body because every parse starts from an empty tree.
  {
    const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(kExampleText);
    run_bench("lang/parse_example", samples, 1000, [&] {
      cad::lang::SyntaxTree tree;
      std::vector<cad::lang::Diagnostic> diagnostics;
      cad::lang::parse_file(tokens, tree, diagnostics);
      sink += static_cast<double>(tree.statements.size());
    });
  }

  std::cerr << "sink " << sink << '\n';
  return 0;
}
