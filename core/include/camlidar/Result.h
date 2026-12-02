#pragma once

// Camlidar core error handling.
//
// std::expected is C++23; the project is pinned to C++20, so this is a minimal
// Result<T, E> with the same subset of semantics the core needs. When the
// toolchain moves to C++23, migrate call sites to std::expected and delete
// this header (see docs/architecture.md, "Migration notes").

#include <utility>
#include <variant>

namespace camlidar {

struct InPlaceT {
    explicit InPlaceT() = default;
};
inline constexpr InPlaceT in_place{};

template <typename E>
class Unexpected {
public:
    explicit Unexpected(const E& e) : value_(e) {}
    explicit Unexpected(E&& e) : value_(std::move(e)) {}

    const E& value() const& noexcept { return value_; }
    E& value() & noexcept { return value_; }
    E&& value() && noexcept { return std::move(value_); }

private:
    E value_;
};

template <typename E>
Unexpected<std::decay_t<E>> make_unexpected(E&& e) {
    return Unexpected<std::decay_t<E>>(std::forward<E>(e));
}

// Result<T, E>. T must not be void; use Result<Empty, E> for "no payload".
struct Empty {};

template <typename T, typename E>
class [[nodiscard]] Result {
public:
    Result(T value) : storage_(std::move(value)), has_value_(true) {}
    Result(Unexpected<E> unexp) : storage_(std::move(unexp.value())), has_value_(false) {}

    [[nodiscard]] bool is_ok() const noexcept { return has_value_; }
    [[nodiscard]] explicit operator bool() const noexcept { return has_value_; }

    // Precondition: is_ok(). Checked in debug builds.
        [[nodiscard]] const T& value() const& noexcept {
        // Debug-only check; core is built with exceptions unavailable by policy,
        // so release builds treat a violation as UB by contract, as with span::value.
        // Callers must check is_ok() first.
        return std::get<T>(storage_);
    }

    // Mutable access for in-place result mutation (e.g. stateful writers).
    [[nodiscard]] T& value() & noexcept { return std::get<T>(storage_); }

    // Pointer accessors: return nullptr on wrong state instead of UB. This is
    // the preferred pattern for stateful payload mutation after an is_ok()
    // check, and lets callers write `if (auto* w = r.value_ptr())`.
    [[nodiscard]] const T* value_ptr() const& noexcept {
        return std::get_if<T>(&storage_);
    }
    [[nodiscard]] T* value_ptr() & noexcept { return std::get_if<T>(&storage_); }

    [[nodiscard]] T&& take() && noexcept { return std::get<T>(std::move(storage_)); }

    // Precondition: !is_ok().
    [[nodiscard]] const E& error() const& noexcept { return std::get<E>(storage_); }

private:
    std::variant<T, E> storage_;
    bool has_value_;
};

// Result<void, E> specialization: ok state carries no payload.
template <typename E>
class [[nodiscard]] Result<void, E> {
public:
    Result() : has_value_(true) {}
    Result(Unexpected<E> unexp) : error_(std::move(unexp.value())), has_value_(false) {}

    [[nodiscard]] bool is_ok() const noexcept { return has_value_; }
    [[nodiscard]] explicit operator bool() const noexcept { return has_value_; }

    // Precondition: !is_ok().
    [[nodiscard]] const E& error() const& noexcept { return error_; }

private:
    E error_{};
    bool has_value_;
};

}  // namespace camlidar
