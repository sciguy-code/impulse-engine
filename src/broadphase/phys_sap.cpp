// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_sap.cpp — Sweep and Prune broadphase (§2.2)                           ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_broadphase.h>

namespace impulse {

SweepAndPrune::SweepAndPrune(IPhysAllocator& alloc)
    : alloc_(&alloc), proxies_(alloc), prevPairs_(alloc) {
    for (auto& ep : endpoints_) {
        ep = PhysArray<Endpoint>(alloc);
    }
}

SweepAndPrune::~SweepAndPrune() = default;

ProxyId SweepAndPrune::addProxy(const AABB3& aabb, u32 userData) {
    u32 idx = proxies_.size();
    ProxyData pd;
    pd.aabb = aabb;
    pd.userData = userData;
    pd.id = ProxyId::make(idx, 0);
    pd.active = true;
    proxies_.pushBack(pd);

    // Add endpoints for each axis
    for (i32 axis = 0; axis < 3; ++axis) {
        Endpoint minEp{aabb.min[axis], idx, true};
        Endpoint maxEp{aabb.max[axis], idx, false};
        endpoints_[axis].pushBack(minEp);
        endpoints_[axis].pushBack(maxEp);
    }

    return pd.id;
}

void SweepAndPrune::removeProxy(ProxyId id) {
    u32 idx = id.index();
    PHYS_ASSERT(idx < proxies_.size());
    proxies_[idx].active = false;
}

void SweepAndPrune::updateProxy(ProxyId id, const AABB3& aabb) {
    u32 idx = id.index();
    PHYS_ASSERT(idx < proxies_.size());
    proxies_[idx].aabb = aabb;
}

void SweepAndPrune::queryOverlappingPairs(PairList& out) {
    PHYS_PROFILE_SCOPE("SAP::queryPairs");
    out.current.clear();
    out.added.clear();
    out.removed.clear();

    // Rebuild endpoints (simple approach for correctness)
    for (i32 axis = 0; axis < 3; ++axis) {
        endpoints_[axis].clear();
        for (u32 i = 0; i < proxies_.size(); ++i) {
            if (!proxies_[i].active) continue;
            endpoints_[axis].pushBack(Endpoint{proxies_[i].aabb.min[axis], i, true});
            endpoints_[axis].pushBack(Endpoint{proxies_[i].aabb.max[axis], i, false});
        }

        // Insertion sort (nearly sorted → O(n) amortised)
        for (u32 j = 1; j < endpoints_[axis].size(); ++j) {
            Endpoint key = endpoints_[axis][j];
            i32 k = static_cast<i32>(j) - 1;
            while (k >= 0 && endpoints_[axis][static_cast<u32>(k)].value > key.value) {
                endpoints_[axis][static_cast<u32>(k + 1)] = endpoints_[axis][static_cast<u32>(k)];
                --k;
            }
            endpoints_[axis][static_cast<u32>(k + 1)] = key;
        }
    }

    // Find overlapping pairs: brute force active set on X axis, verify Y and Z
    // TRADEOFF: For large static scenes this insertion-sort approach is fast.
    // For highly dynamic scenes, DBVH is preferred.
    PhysArray<bool> activeSet(*alloc_);
    activeSet.resize(proxies_.size(), false);

    for (u32 i = 0; i < endpoints_[0].size(); ++i) {
        const Endpoint& ep = endpoints_[0][i];
        if (!proxies_[ep.proxyIndex].active) continue;

        if (ep.isMin) {
            // Check against all currently active proxies
            for (u32 j = 0; j < proxies_.size(); ++j) {
                if (!activeSet[j] || j == ep.proxyIndex) continue;
                if (!proxies_[j].active) continue;

                // Verify overlap on Y and Z
                const AABB3& a = proxies_[ep.proxyIndex].aabb;
                const AABB3& b = proxies_[j].aabb;

                if (a.max.y() >= b.min.y() && a.min.y() <= b.max.y() &&
                    a.max.z() >= b.min.z() && a.min.z() <= b.max.z()) {
                    BroadphasePair pair;
                    u32 lo = phys_min(ep.proxyIndex, j);
                    u32 hi = phys_max(ep.proxyIndex, j);
                    pair.proxyA = proxies_[lo].id;
                    pair.proxyB = proxies_[hi].id;
                    out.current.pushBack(pair);
                }
            }
            activeSet[ep.proxyIndex] = true;
        } else {
            activeSet[ep.proxyIndex] = false;
        }
    }

    prevPairs_ = out.current;
}

void SweepAndPrune::queryAABB(const AABB3& aabb, BroadphaseQueryCallback callback) {
    for (u32 i = 0; i < proxies_.size(); ++i) {
        if (!proxies_[i].active) continue;
        if (proxies_[i].aabb.intersects(aabb)) {
            if (!callback(proxies_[i].id)) return;
        }
    }
}

void SweepAndPrune::querySphere(const Sphere& sphere, BroadphaseQueryCallback callback) {
    queryAABB(sphere.toAABB(), callback);
}

void SweepAndPrune::queryRay(const Ray& ray, f32 maxT, BroadphaseQueryCallback callback) {
    for (u32 i = 0; i < proxies_.size(); ++i) {
        if (!proxies_[i].active) continue;
        f32 t = rayVsAABB(ray, proxies_[i].aabb, maxT);
        if (t >= 0.0f) {
            if (!callback(proxies_[i].id)) return;
        }
    }
}

}  // namespace impulse
