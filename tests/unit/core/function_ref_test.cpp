// function_ref_test.cpp — acceptance tests for T-009: cad::core::FunctionRef, a non-owning,
// allocation-free reference to a callable.
#include "cad/core/function_ref.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <type_traits>
#include <utility>

using cad::core::FunctionRef;

namespace {

static_assert(std::is_trivially_copyable_v<FunctionRef<void()>>);
static_assert(sizeof(FunctionRef<int(int)>) == 2 * sizeof(void*));
static_assert(!std::is_default_constructible_v<FunctionRef<void()>>);
// Only callables with a compatible signature convert.
static_assert(std::is_constructible_v<FunctionRef<int(int)>, int (*)(int)>);
static_assert(!std::is_constructible_v<FunctionRef<int(int)>, void (*)(const char*)>);

int twice(int x) { return 2 * x; }

int call_with(FunctionRef<int(int)> f, int x) { return f(x); }

struct Counter {
  int calls = 0;
  void operator()() { ++calls; }
};

struct ConstOnly {
  int operator()(int x) const { return x + 100; }
};

}  // namespace

CAD_TEST(calls_a_function_pointer) {
  CAD_CHECK(call_with(twice, 21) == 42);
  CAD_CHECK(call_with(&twice, 5) == 10);
}

CAD_TEST(calls_a_capturing_lambda) {
  int offset = 7;
  const auto add = [&offset](int x) { return x + offset; };
  CAD_CHECK(call_with(add, 1) == 8);
  offset = 10;  // refers to the lambda, which refers to offset
  CAD_CHECK(call_with(add, 1) == 11);
}

CAD_TEST(mutable_callable_state_is_shared_not_copied) {
  Counter counter;
  const FunctionRef<void()> f(counter);
  f();
  f();
  const FunctionRef<void()> copy = f;  // copies the reference, not the callable
  copy();
  CAD_CHECK(counter.calls == 3);
}

CAD_TEST(const_callable_works) {
  const ConstOnly c;
  CAD_CHECK(call_with(c, 1) == 101);
}

CAD_TEST(arguments_are_forwarded_by_reference) {
  const auto bump = [](int& v) { v += 5; };
  const FunctionRef<void(int&)> f(bump);
  int value = 1;
  f(value);
  f(value);
  CAD_CHECK(value == 11);
}

CAD_TEST(return_value_converts_to_signature_type) {
  const auto small = [](std::size_t i) { return static_cast<int>(i) * 3; };
  const FunctionRef<long long(std::size_t)> f(small);
  CAD_CHECK(f(4) == 12);
}

CAD_TEST(can_be_reassigned_to_another_callable) {
  int a = 0;
  int b = 0;
  const auto inc_a = [&a]() { ++a; };
  const auto inc_b = [&b]() { ++b; };
  FunctionRef<void()> f(inc_a);
  f();
  f = FunctionRef<void()>(inc_b);
  f();
  f();
  CAD_CHECK(a == 1);
  CAD_CHECK(b == 2);
}
