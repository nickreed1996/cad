// function_ref.hpp — cad::core::FunctionRef, a non-owning reference to any callable, so the job
// system (docs/decisions/D-004) can take work as a parameter without allocating.
//
// Why this exists instead of std::function: std::function owns its callable and allocates whenever
// the callable does not fit its small-object buffer, so handing a task to a worker thread would
// allocate on the way in and free on the way out. FunctionRef is exactly two pointers — the address
// of the callable and a pointer to a static trampoline — so it never allocates, is trivially
// copyable, and costs no more to pass by value than a pair of pointers. The pool (T-010) takes work
// as FunctionRef<void(std::size_t)> for that reason.
//
// Key rules:
//   * Lifetime: the FunctionRef does not own the callable, so the callable must outlive every call
//     made through the FunctionRef. A FunctionRef built from a temporary (a lambda literal, the
//     result of &some_function) is valid only until the end of the full expression that creates it:
//     never store a FunctionRef to a temporary, only pass one along.
//   * Thread safety: constructing, copying and assigning a FunctionRef is as thread-safe as doing
//     those to two pointers. Calling one is exactly as thread-safe as the callable it refers to: if
//     copies may be called at the same time from several threads, the callable must be safe for
//     concurrent calls and must still be alive. Nothing here adds synchronization, and nothing here
//     shares mutable state the callable does not already share.
//   * There is no default constructor and no empty state: a FunctionRef always refers to something,
//     so calling is never a null check.
//
// Reproducibility (D-004): no floating point is done here; the trampoline adds no arithmetic, so a
// call through a FunctionRef gives bit-identical results to the same direct call.
#pragma once

#include <memory> // std::addressof
#include <type_traits>
#include <utility> // std::forward

namespace cad::core {

// Non-owning reference to a callable with signature R(Args...).
//
// Only the partial specialization below is defined. Naming the primary template (FunctionRef<int>,
// FunctionRef<int(int, int)>) is a compile error rather than a confusing type, which is the point:
// the template parameter must be a function signature.
template <class Signature>
class FunctionRef;

template <class R, class... Args>
class FunctionRef<R(Args...)> {
public:
  // Refers to f, which must outlive every call through this FunctionRef (see the lifetime rule at
  // the top of this file).
  //
  // In: f, any lvalue or rvalue callable invocable as std::declval<F&>()(args...) with arguments
  // Args... and a result convertible to R; anything with such a signature works: a function name or
  // reference, a function pointer, a lambda, a functor, a reference-capturing lambda.
  // Out: stores the address of f and a static trampoline; allocates nothing and throws nothing.
  // Not explicit on purpose, so a lambda or function can be passed where a FunctionRef is expected.
  // Excluded (by the constraint, so overload resolution falls through to the copy constructor or
  // simply finds nothing): another FunctionRef, and anything whose call does not convert to R.
  // An rvalue argument is materialized as a temporary that dies at the end of the full expression,
  // which is why such a FunctionRef must not be stored.
  template <class F>
    requires(!std::is_same_v<std::remove_cv_t<std::remove_reference_t<F>>, FunctionRef> &&
             std::is_invocable_r_v<R, F&, Args...>)
  FunctionRef(F&& f) noexcept {
    using callable = std::remove_reference_t<F>;
    if constexpr (std::is_function_v<callable>) {
      // A function reference names code, not an object: there is no address to take of the function
      // itself, and a function-to-pointer conversion plus reinterpret_cast is the only way to get
      // one into a void*. The trampoline casts it back, so the call is an ordinary direct call.
      object_ = reinterpret_cast<void*>(&f);
      invoke_ = &call_function<callable>;
    } else {
      // Every other callable is an object: store where it lives, not a copy of it, so the caller
      // sees state changes and the FunctionRef stays two pointers. The const is put back by the
      // trampoline, which knows the cv-qualification of the callable.
      object_ = const_cast<void*>(static_cast<const void*>(std::addressof(f)));
      invoke_ = &call_object<callable>;
    }
  }

  // Calls the referenced callable.
  //
  // In: args, the arguments of the signature, forwarded to the callable with their value category
  // (an Args of `T&` reaches the callable as a modifiable lvalue, so a callable that mutates its
  // arguments really does mutate the caller's object).
  // Out: the callable's result converted to R. When R is void the result is discarded, whatever it
  // is. If the callable is not alive, or was a temporary, the behavior is undefined: this is the
  // lifetime rule above, unchecked because nothing here can detect it.
  // Thread-safe exactly when the callable is safe to call from this thread concurrently with the
  // other calls made through it.
  R operator()(Args... args) const { return invoke_(object_, std::forward<Args>(args)...); }

private:
  // Trampoline for callables that are objects: casts object_ back to the callable's type (with its
  // cv-qualification, so a const callable's const operator() is the one called) and calls it.
  template <class F>
  static R call_object(void* object, Args... args) {
    F& callable = *static_cast<F*>(object);
    if constexpr (std::is_void_v<R>) {
      static_cast<void>(callable(std::forward<Args>(args)...));
    } else {
      return static_cast<R>(callable(std::forward<Args>(args)...));
    }
  }

  // Trampoline for callables named by a function reference: F is the function type, object_ holds
  // the function pointer that the constructor cast from &f.
  template <class F>
  static R call_function(void* object, Args... args) {
    auto callable = reinterpret_cast<F*>(object);
    if constexpr (std::is_void_v<R>) {
      static_cast<void>((*callable)(std::forward<Args>(args)...));
    } else {
      return static_cast<R>((*callable)(std::forward<Args>(args)...));
    }
  }

  void* object_;                // address of the callable, or the function pointer itself
  R (*invoke_)(void*, Args...); // one of the trampolines above, set by the constructor
};

} // namespace cad::core
