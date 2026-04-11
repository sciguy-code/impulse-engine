#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_islands.h — Island builder using union-find + CSR graph (§7.3)        ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_allocator.h>
#include <impulse/phys_narrowphase.h>

namespace impulse {

struct Island {
    u32* bodyIndices;
    u32 bodyCount;
    u32* contactIndices;
    u32 contactCount;
    u32* jointIndices;
    u32 jointCount;
    bool sleeping;
};

class IslandBuilder {
public:
    explicit IslandBuilder(IPhysAllocator& alloc = PhysMallocAllocator::instance());

    /// Build islands from contacts and joints.
    void build(u32 bodyCount, const PhysArray<ContactManifold>& contacts,
               const PhysArray<u32>& jointBodies,  // Pairs of body indices
               const PhysArray<BodyType>& bodyTypes);

    [[nodiscard]] const PhysArray<Island>& islands() const { return islands_; }
    [[nodiscard]] u32 islandCount() const { return islands_.size(); }

private:
    // Union-Find with path compression and rank
    PhysArray<u32> parent_;
    PhysArray<u32> rank_;

    u32 find(u32 x);
    void unite(u32 a, u32 b);

    PhysArray<Island> islands_;
    PhysArray<u32> bodyBuf_;     // Flat buffer for island body indices
    PhysArray<u32> contactBuf_;  // Flat buffer for island contact indices
    PhysArray<u32> jointBuf_;    // Flat buffer for island joint indices
    IPhysAllocator* alloc_;
};

}  // namespace impulse
