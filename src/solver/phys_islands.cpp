// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_islands.cpp — Island builder with union-find (§7.3)                   ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_islands.h>

namespace impulse {

IslandBuilder::IslandBuilder(IPhysAllocator& alloc)
    : parent_(alloc), rank_(alloc), islands_(alloc), bodyBuf_(alloc), contactBuf_(alloc),
      jointBuf_(alloc), alloc_(&alloc) {}

u32 IslandBuilder::find(u32 x) {
    // Path compression
    while (parent_[x] != x) {
        parent_[x] = parent_[parent_[x]];
        x = parent_[x];
    }
    return x;
}

void IslandBuilder::unite(u32 a, u32 b) {
    u32 rootA = find(a);
    u32 rootB = find(b);
    if (rootA == rootB) return;

    // Union by rank
    if (rank_[rootA] < rank_[rootB]) {
        parent_[rootA] = rootB;
    } else if (rank_[rootA] > rank_[rootB]) {
        parent_[rootB] = rootA;
    } else {
        parent_[rootB] = rootA;
        rank_[rootA]++;
    }
}

void IslandBuilder::build(u32 bodyCount, const PhysArray<ContactManifold>& contacts,
                           const PhysArray<u32>& jointBodies,
                           const PhysArray<BodyType>& bodyTypes) {
    PHYS_PROFILE_SCOPE("IslandBuilder");

    // Initialize union-find
    parent_.resize(bodyCount);
    rank_.resize(bodyCount, 0);
    for (u32 i = 0; i < bodyCount; ++i) {
        parent_[i] = i;
        rank_[i] = 0;
    }

    // Unite bodies connected by contacts
    for (u32 i = 0; i < contacts.size(); ++i) {
        u32 a = contacts[i].bodyA.index();
        u32 b = contacts[i].bodyB.index();
        if (a < bodyCount && b < bodyCount) {
            // Don't unite with static bodies (they can be in multiple islands)
            if (bodyTypes[a] != BodyType::Static && bodyTypes[b] != BodyType::Static) {
                unite(a, b);
            }
        }
    }

    // Unite bodies connected by joints
    for (u32 i = 0; i + 1 < jointBodies.size(); i += 2) {
        u32 a = jointBodies[i];
        u32 b = jointBodies[i + 1];
        if (a < bodyCount && b < bodyCount) {
            if (bodyTypes[a] != BodyType::Static && bodyTypes[b] != BodyType::Static) {
                unite(a, b);
            }
        }
    }

    // Build islands from union-find
    islands_.clear();
    bodyBuf_.clear();
    contactBuf_.clear();
    jointBuf_.clear();

    // Count bodies per island root
    PhysHashMap<u32, u32> islandMap(bodyCount, *alloc_);

    for (u32 i = 0; i < bodyCount; ++i) {
        if (bodyTypes[i] == BodyType::Static) continue;
        u32 root = find(i);
        u32* idx = islandMap.find(root);
        if (!idx) {
            u32 islandIdx = islands_.size();
            Island island;
            island.bodyCount = 0;
            island.contactCount = 0;
            island.jointCount = 0;
            island.sleeping = false;
            island.bodyIndices = nullptr;
            island.contactIndices = nullptr;
            island.jointIndices = nullptr;
            islands_.pushBack(island);
            islandMap.insert(root, islandIdx);
        }
    }

    // Assign bodies to islands
    // First pass: count bodies per island
    PhysArray<u32> bodyCounts(*alloc_);
    bodyCounts.resize(islands_.size(), 0);

    for (u32 i = 0; i < bodyCount; ++i) {
        if (bodyTypes[i] == BodyType::Static) continue;
        u32 root = find(i);
        u32* idxPtr = islandMap.find(root);
        if (idxPtr) {
            bodyCounts[*idxPtr]++;
        }
    }

    // Compute offsets
    PhysArray<u32> bodyOffsets(*alloc_);
    bodyOffsets.resize(islands_.size());
    u32 totalBodies = 0;
    for (u32 i = 0; i < islands_.size(); ++i) {
        bodyOffsets[i] = totalBodies;
        islands_[i].bodyCount = bodyCounts[i];
        totalBodies += bodyCounts[i];
    }

    bodyBuf_.resize(totalBodies);
    PhysArray<u32> bodyWriteIdx(*alloc_);
    bodyWriteIdx.resize(islands_.size(), 0);

    for (u32 i = 0; i < bodyCount; ++i) {
        if (bodyTypes[i] == BodyType::Static) continue;
        u32 root = find(i);
        u32* idxPtr = islandMap.find(root);
        if (idxPtr) {
            u32 islandIdx = *idxPtr;
            u32 writePos = bodyOffsets[islandIdx] + bodyWriteIdx[islandIdx]++;
            bodyBuf_[writePos] = i;
        }
    }

    // Set pointers
    for (u32 i = 0; i < islands_.size(); ++i) {
        islands_[i].bodyIndices = bodyBuf_.data() + bodyOffsets[i];
    }
}

}  // namespace impulse
