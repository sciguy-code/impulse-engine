// phys_pair_cache.cpp — Persistent pair cache
#include <impulse/phys_broadphase.h>

namespace impulse {

PairCache::PairCache(IPhysAllocator& alloc) : pairSet_(64, alloc), prevPairs_(alloc) {}

void PairCache::update(const PhysArray<BroadphasePair>& currentPairs, PairList& out) {
    out.added.clear();
    out.removed.clear();
    out.current.clear();

    PhysHashMap<u64, u8> currentSet(static_cast<u32>(currentPairs.size()) * 2 + 1);

    for (u32 i = 0; i < currentPairs.size(); ++i) {
        u64 key = pairKey(currentPairs[i].proxyA, currentPairs[i].proxyB);
        currentSet.insert(key, 1);
        out.current.pushBack(currentPairs[i]);

        if (!pairSet_.find(key)) {
            out.added.pushBack(currentPairs[i]);
        }
    }

    prevPairs_.forEach([&](u64 key, u8 /*val*/) {
        PHYS_UNUSED(key);
    });

    pairSet_.forEach([&](u64 key, u8 /*val*/) {
        if (!currentSet.find(key)) {
            BroadphasePair pair;
            pair.proxyA.value = static_cast<u32>(key >> 32);
            pair.proxyB.value = static_cast<u32>(key & 0xFFFFFFFF);
            out.removed.pushBack(pair);
        }
    });

    pairSet_.clear();
    for (u32 i = 0; i < currentPairs.size(); ++i) {
        u64 key = pairKey(currentPairs[i].proxyA, currentPairs[i].proxyB);
        pairSet_.insert(key, 1);
    }
}

void PairCache::clear() {
    pairSet_.clear();
    prevPairs_.clear();
}

}  // namespace impulse
