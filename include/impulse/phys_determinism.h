#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_determinism.h — Determinism mode and state hashing (§11.3)            ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_types.h>

namespace impulse {

/// xxHash-compatible state hashing for determinism verification.
/// Uses a simple FNV-1a when xxHash is not available.
class StateHasher {
public:
    StateHasher();

    void reset();
    void feed(const void* data, usize size);

    template <typename T>
    void feed(const T& value) {
        feed(&value, sizeof(T));
    }

    [[nodiscard]] u64 finalize() const;

private:
    u64 state_;
};

/// Hash all body positions in the world for regression testing.
[[nodiscard]] u64 hashWorldState(const struct BodyState& bodies);

}  // namespace impulse
