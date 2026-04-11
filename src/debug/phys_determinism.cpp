// phys_determinism.cpp — State hashing for determinism verification (§11.3)
#include <impulse/phys_determinism.h>
#include <impulse/phys_dynamics.h>

namespace impulse {

StateHasher::StateHasher() { reset(); }

void StateHasher::reset() {
    state_ = 14695981039346656037ULL;  // FNV-1a offset basis
}

void StateHasher::feed(const void* data, usize size) {
    const auto* bytes = static_cast<const u8*>(data);
    for (usize i = 0; i < size; ++i) {
        state_ ^= bytes[i];
        state_ *= 1099511628211ULL;  // FNV-1a prime
    }
}

u64 StateHasher::finalize() const { return state_; }

u64 hashWorldState(const BodyState& bodies) {
    StateHasher hasher;
    for (u32 i = 0; i < bodies.count; ++i) {
        if (!bodies.active[i]) continue;
        hasher.feed(bodies.position[i]);
        hasher.feed(bodies.orientation[i]);
        hasher.feed(bodies.linearVelocity[i]);
    }
    return hasher.finalize();
}

}  // namespace impulse
