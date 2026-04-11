#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_broadphase.h — Broadphase collision detection (§2)                    ║
// ║  IBroadphase interface, Dynamic BVH (DBVH), Sweep-and-Prune (SAP),         ║
// ║  and Persistent Pair Cache.                                                 ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_allocator.h>
#include <impulse/phys_geometry.h>

#include <functional>

namespace impulse {

// ── Broadphase Callback Types ────────────────────────────────────────────────

using BroadphaseQueryCallback = std::function<bool(ProxyId)>;

// ── Pair List ────────────────────────────────────────────────────────────────

struct PairList {
    PhysArray<BroadphasePair> added;
    PhysArray<BroadphasePair> removed;
    PhysArray<BroadphasePair> current;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  IBroadphase — Abstract interface (§2.3)                                    ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class IBroadphase {
public:
    virtual ~IBroadphase() = default;

    [[nodiscard]] virtual ProxyId addProxy(const AABB3& aabb, u32 userData) = 0;
    virtual void removeProxy(ProxyId id) = 0;
    virtual void updateProxy(ProxyId id, const AABB3& aabb) = 0;

    /// Query all overlapping pairs. Returns added/removed pairs since last call.
    virtual void queryOverlappingPairs(PairList& out) = 0;

    /// Query AABB overlap.
    virtual void queryAABB(const AABB3& aabb, BroadphaseQueryCallback callback) = 0;

    /// Query sphere overlap.
    virtual void querySphere(const Sphere& sphere, BroadphaseQueryCallback callback) = 0;

    /// Raycast against broadphase. Callback returns true to continue, false to stop.
    /// Results sorted front-to-back.
    virtual void queryRay(const Ray& ray, f32 maxT, BroadphaseQueryCallback callback) = 0;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  DynamicBVH — SAH-guided incremental AABB tree (§2.1)                       ║
// ║  O(log n) insertion, O(1) amortised removal, tree rotations.                ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class DynamicBVH : public IBroadphase {
public:
    struct Node {
        AABB3 aabb;
        i32 parent = -1;
        i32 left = -1;
        i32 right = -1;
        i32 height = 0;

        // Leaf data
        u32 userData = 0;
        ProxyId proxyId = ProxyId::invalid();
        u16 generation = 0;
        u16 flags = 0;

        [[nodiscard]] bool isLeaf() const { return left == -1; }
    };

    explicit DynamicBVH(IPhysAllocator& alloc = PhysMallocAllocator::instance());
    ~DynamicBVH() override;

    [[nodiscard]] ProxyId addProxy(const AABB3& aabb, u32 userData) override;
    void removeProxy(ProxyId id) override;
    void updateProxy(ProxyId id, const AABB3& aabb) override;

    void queryOverlappingPairs(PairList& out) override;
    void queryAABB(const AABB3& aabb, BroadphaseQueryCallback callback) override;
    void querySphere(const Sphere& sphere, BroadphaseQueryCallback callback) override;
    void queryRay(const Ray& ray, f32 maxT, BroadphaseQueryCallback callback) override;

    /// Refit tree bottom-up (call after batch updates).
    void refit();

    /// Get the node array for debug visualisation.
    [[nodiscard]] const Node* nodes() const { return nodes_.data(); }
    [[nodiscard]] i32 nodeCount() const { return static_cast<i32>(nodes_.size()); }
    [[nodiscard]] i32 root() const { return root_; }

private:
    i32 allocateNode();
    void freeNode(i32 nodeId);

    void insertLeaf(i32 leafId);
    void removeLeaf(i32 leafId);

    /// SAH-guided best sibling selection.
    [[nodiscard]] i32 findBestSibling(const AABB3& leafAABB) const;

    /// Tree rotation for quality maintenance (Box2D v3 strategy).
    void rotateNode(i32 nodeId);

    /// Balance the tree at a node.
    [[nodiscard]] i32 balance(i32 index);

    /// AABB fattening margin for movement prediction.
    static constexpr f32 FATTEN_MARGIN = 0.1f;

    IPhysAllocator* alloc_;
    PhysArray<Node> nodes_;
    i32 root_ = -1;
    i32 freeList_ = -1;
    u32 proxyCount_ = 0;
    u16 nextGeneration_ = 0;

    // Previous frame pair set for add/remove tracking
    PhysArray<BroadphasePair> prevPairs_;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  SweepAndPrune — Secondary broadphase for static-heavy scenes (§2.2)        ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class SweepAndPrune : public IBroadphase {
public:
    explicit SweepAndPrune(IPhysAllocator& alloc = PhysMallocAllocator::instance());
    ~SweepAndPrune() override;

    [[nodiscard]] ProxyId addProxy(const AABB3& aabb, u32 userData) override;
    void removeProxy(ProxyId id) override;
    void updateProxy(ProxyId id, const AABB3& aabb) override;

    void queryOverlappingPairs(PairList& out) override;
    void queryAABB(const AABB3& aabb, BroadphaseQueryCallback callback) override;
    void querySphere(const Sphere& sphere, BroadphaseQueryCallback callback) override;
    void queryRay(const Ray& ray, f32 maxT, BroadphaseQueryCallback callback) override;

private:
    struct Endpoint {
        f32 value;
        u32 proxyIndex;
        bool isMin;
    };

    struct ProxyData {
        AABB3 aabb;
        u32 userData;
        ProxyId id;
        bool active;
    };

    IPhysAllocator* alloc_;
    PhysArray<ProxyData> proxies_;
    PhysArray<Endpoint> endpoints_[3];  // x, y, z
    PhysArray<BroadphasePair> prevPairs_;
    u32 nextId_ = 0;
};

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  PairCache — Persistent pair tracking across frames (§2.3)                  ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

class PairCache {
public:
    explicit PairCache(IPhysAllocator& alloc = PhysMallocAllocator::instance());

    /// Update the pair cache with current broadphase pairs.
    /// Outputs added and removed pairs since last update.
    void update(const PhysArray<BroadphasePair>& currentPairs, PairList& out);

    void clear();

private:
    PhysHashMap<u64, u8> pairSet_;
    PhysArray<BroadphasePair> prevPairs_;

    [[nodiscard]] static u64 pairKey(ProxyId a, ProxyId b) {
        u32 lo = phys_min(a.value, b.value);
        u32 hi = phys_max(a.value, b.value);
        return (static_cast<u64>(lo) << 32) | hi;
    }
};

}  // namespace impulse
