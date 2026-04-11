// phys_sleep.cpp — Sleep system (§5.3)
#include <impulse/phys_dynamics.h>

namespace impulse {

void updateSleepState(BodyState& state) {
    PHYS_PROFILE_SCOPE("SleepUpdate");
    for (u32 i = 0; i < state.count; ++i) {
        if (!state.active[i] || state.bodyType[i] != BodyType::Dynamic) continue;
        if (!state.allowSleep[i]) { state.isSleeping[i] = false; continue; }

        f32 ke = state.linearVelocity[i].lengthSq() * (1.0f / state.invMass[i]) * 0.5f +
                 state.angularVelocity[i].lengthSq() * 0.5f;
        state.sleepEnergy[i] = ke;

        if (ke < PHYS_SLEEP_ENERGY_THRESHOLD) {
            state.sleepFrames[i]++;
            if (state.sleepFrames[i] >= PHYS_SLEEP_FRAMES_REQUIRED) {
                state.isSleeping[i] = true;
                state.linearVelocity[i] = Vec3::zero();
                state.angularVelocity[i] = Vec3::zero();
            }
        } else {
            state.sleepFrames[i] = 0;
            state.isSleeping[i] = false;
        }
    }
}

void wakeIsland(BodyState& state, const u32* bodyIndices, u32 count) {
    for (u32 i = 0; i < count; ++i) {
        u32 idx = bodyIndices[i];
        state.isSleeping[idx] = false;
        state.sleepFrames[idx] = 0;
    }
}

}  // namespace impulse
