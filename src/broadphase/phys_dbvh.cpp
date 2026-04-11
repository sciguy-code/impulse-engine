// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_dbvh.cpp — Dynamic BVH broadphase implementation (§2.1)               ║
// ║  SAH-guided insertion, tree rotations, O(1) amortised removal.              ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_broadphase.h>

#include <algorithm>

namespace impulse {

DynamicBVH::DynamicBVH(IPhysAllocator& alloc) : alloc_(&alloc), nodes_(alloc) { nodes_.reserve(1024); }

DynamicBVH::~DynamicBVH() = default;

i32 DynamicBVH::allocateNode() {
    if (freeList_ != -1) {
        i32 id = freeList_;
        freeList_ = nodes_[static_cast<u32>(id)].left;
        nodes_[static_cast<u32>(id)] = Node{};
        return id;
    }
    i32 id = static_cast<i32>(nodes_.size());
    nodes_.emplaceBack();
    return id;
}

void DynamicBVH::freeNode(i32 nodeId) {
    nodes_[static_cast<u32>(nodeId)].left = freeList_;
    nodes_[static_cast<u32>(nodeId)].height = -1;
    freeList_ = nodeId;
}

ProxyId DynamicBVH::addProxy(const AABB3& aabb, u32 userData) {
    i32 nodeId = allocateNode();
    Node& node = nodes_[static_cast<u32>(nodeId)];
    node.aabb = aabb.fatten(FATTEN_MARGIN);
    node.userData = userData;
    node.generation = nextGeneration_++;
    node.proxyId = ProxyId::make(static_cast<u32>(nodeId), node.generation);

    insertLeaf(nodeId);
    ++proxyCount_;

    return node.proxyId;
}

void DynamicBVH::removeProxy(ProxyId id) {
    u32 nodeIndex = id.index();
    PHYS_ASSERT(nodeIndex < nodes_.size());
    PHYS_ASSERT(nodes_[nodeIndex].isLeaf());

    removeLeaf(static_cast<i32>(nodeIndex));
    freeNode(static_cast<i32>(nodeIndex));
    --proxyCount_;
}

void DynamicBVH::updateProxy(ProxyId id, const AABB3& aabb) {
    u32 nodeIndex = id.index();
    PHYS_ASSERT(nodeIndex < nodes_.size());

    AABB3 fatAABB = aabb.fatten(FATTEN_MARGIN);

    // If the fattened AABB still contains the new AABB, skip
    if (nodes_[nodeIndex].aabb.contains(aabb)) {
        return;
    }

    removeLeaf(static_cast<i32>(nodeIndex));
    nodes_[nodeIndex].aabb = fatAABB;
    insertLeaf(static_cast<i32>(nodeIndex));
}

i32 DynamicBVH::findBestSibling(const AABB3& leafAABB) const {
    // SAH-guided search: find the sibling that minimises the cost increase
    if (root_ == -1) return -1;

    i32 best = root_;
    f32 bestCost = leafAABB.merge(nodes_[static_cast<u32>(root_)].aabb).surfaceArea();

    // Simple traversal — walk the tree, choosing the child that gives lowest cost
    struct StackEntry {
        i32 node;
        f32 inheritedCost;
    };

    StackEntry stack[64];
    i32 stackSize = 0;
    stack[stackSize++] = {root_, 0.0f};

    while (stackSize > 0) {
        auto [nodeId, inherited] = stack[--stackSize];
        const Node& node = nodes_[static_cast<u32>(nodeId)];

        AABB3 combined = leafAABB.merge(node.aabb);
        f32 directCost = combined.surfaceArea();
        f32 cost = directCost + inherited;

        if (cost < bestCost) {
            bestCost = cost;
            best = nodeId;
        }

        if (!node.isLeaf()) {
            f32 inheritedChild = directCost - node.aabb.surfaceArea() + inherited;

            // Lower bound on cost for children
            f32 lowerBound = leafAABB.surfaceArea() + inheritedChild;
            if (lowerBound < bestCost) {
                stack[stackSize++] = {node.left, inheritedChild};
                stack[stackSize++] = {node.right, inheritedChild};
            }
        }
    }

    return best;
}

void DynamicBVH::insertLeaf(i32 leafId) {
    if (root_ == -1) {
        root_ = leafId;
        nodes_[static_cast<u32>(leafId)].parent = -1;
        return;
    }

    // Find best sibling
    i32 sibling = findBestSibling(nodes_[static_cast<u32>(leafId)].aabb);

    // Create a new internal node
    i32 oldParent = nodes_[static_cast<u32>(sibling)].parent;
    i32 newParent = allocateNode();

    nodes_[static_cast<u32>(newParent)].parent = oldParent;
    nodes_[static_cast<u32>(newParent)].aabb =
        nodes_[static_cast<u32>(sibling)].aabb.merge(nodes_[static_cast<u32>(leafId)].aabb);
    nodes_[static_cast<u32>(newParent)].left = sibling;
    nodes_[static_cast<u32>(newParent)].right = leafId;
    nodes_[static_cast<u32>(sibling)].parent = newParent;
    nodes_[static_cast<u32>(leafId)].parent = newParent;

    if (oldParent != -1) {
        if (nodes_[static_cast<u32>(oldParent)].left == sibling) {
            nodes_[static_cast<u32>(oldParent)].left = newParent;
        } else {
            nodes_[static_cast<u32>(oldParent)].right = newParent;
        }
    } else {
        root_ = newParent;
    }

    // Walk up the tree, refitting AABBs and applying rotations
    i32 index = newParent;
    while (index != -1) {
        index = balance(index);
        Node& node = nodes_[static_cast<u32>(index)];

        i32 left = node.left;
        i32 right = node.right;
        PHYS_ASSERT(left != -1 && right != -1);

        node.aabb = nodes_[static_cast<u32>(left)].aabb.merge(
            nodes_[static_cast<u32>(right)].aabb);
        node.height = 1 + phys_max(nodes_[static_cast<u32>(left)].height,
                                   nodes_[static_cast<u32>(right)].height);

        index = node.parent;
    }
}

void DynamicBVH::removeLeaf(i32 leafId) {
    if (leafId == root_) {
        root_ = -1;
        return;
    }

    i32 parent = nodes_[static_cast<u32>(leafId)].parent;
    i32 grandParent = nodes_[static_cast<u32>(parent)].parent;
    i32 sibling;

    if (nodes_[static_cast<u32>(parent)].left == leafId) {
        sibling = nodes_[static_cast<u32>(parent)].right;
    } else {
        sibling = nodes_[static_cast<u32>(parent)].left;
    }

    if (grandParent != -1) {
        if (nodes_[static_cast<u32>(grandParent)].left == parent) {
            nodes_[static_cast<u32>(grandParent)].left = sibling;
        } else {
            nodes_[static_cast<u32>(grandParent)].right = sibling;
        }
        nodes_[static_cast<u32>(sibling)].parent = grandParent;
        freeNode(parent);

        // Refit
        i32 index = grandParent;
        while (index != -1) {
            index = balance(index);
            Node& node = nodes_[static_cast<u32>(index)];
            node.aabb = nodes_[static_cast<u32>(node.left)].aabb.merge(
                nodes_[static_cast<u32>(node.right)].aabb);
            node.height = 1 + phys_max(nodes_[static_cast<u32>(node.left)].height,
                                       nodes_[static_cast<u32>(node.right)].height);
            index = node.parent;
        }
    } else {
        root_ = sibling;
        nodes_[static_cast<u32>(sibling)].parent = -1;
        freeNode(parent);
    }
}

i32 DynamicBVH::balance(i32 iA) {
    Node& A = nodes_[static_cast<u32>(iA)];
    if (A.isLeaf() || A.height < 2) return iA;

    i32 iB = A.left;
    i32 iC = A.right;
    Node& B = nodes_[static_cast<u32>(iB)];
    Node& C = nodes_[static_cast<u32>(iC)];

    i32 bal = C.height - B.height;

    // Rotate C up (right-heavy)
    if (bal > 1) {
        i32 iF = C.left;
        i32 iG = C.right;
        Node& F = nodes_[static_cast<u32>(iF)];
        Node& G = nodes_[static_cast<u32>(iG)];

        C.left = iA;
        C.parent = A.parent;
        A.parent = iC;

        if (C.parent != -1) {
            if (nodes_[static_cast<u32>(C.parent)].left == iA) {
                nodes_[static_cast<u32>(C.parent)].left = iC;
            } else {
                nodes_[static_cast<u32>(C.parent)].right = iC;
            }
        } else {
            root_ = iC;
        }

        if (F.height > G.height) {
            C.right = iF;
            A.right = iG;
            G.parent = iA;
            A.aabb = B.aabb.merge(G.aabb);
            C.aabb = A.aabb.merge(F.aabb);
            A.height = 1 + phys_max(B.height, G.height);
            C.height = 1 + phys_max(A.height, F.height);
        } else {
            C.right = iG;
            A.right = iF;
            F.parent = iA;
            A.aabb = B.aabb.merge(F.aabb);
            C.aabb = A.aabb.merge(G.aabb);
            A.height = 1 + phys_max(B.height, F.height);
            C.height = 1 + phys_max(A.height, G.height);
        }
        return iC;
    }

    // Rotate B up (left-heavy)
    if (bal < -1) {
        i32 iD = B.left;
        i32 iE = B.right;
        Node& D = nodes_[static_cast<u32>(iD)];
        Node& E = nodes_[static_cast<u32>(iE)];

        B.left = iA;
        B.parent = A.parent;
        A.parent = iB;

        if (B.parent != -1) {
            if (nodes_[static_cast<u32>(B.parent)].left == iA) {
                nodes_[static_cast<u32>(B.parent)].left = iB;
            } else {
                nodes_[static_cast<u32>(B.parent)].right = iB;
            }
        } else {
            root_ = iB;
        }

        if (D.height > E.height) {
            B.right = iD;
            A.left = iE;
            E.parent = iA;
            A.aabb = C.aabb.merge(E.aabb);
            B.aabb = A.aabb.merge(D.aabb);
            A.height = 1 + phys_max(C.height, E.height);
            B.height = 1 + phys_max(A.height, D.height);
        } else {
            B.right = iE;
            A.left = iD;
            D.parent = iA;
            A.aabb = C.aabb.merge(D.aabb);
            B.aabb = A.aabb.merge(E.aabb);
            A.height = 1 + phys_max(C.height, D.height);
            B.height = 1 + phys_max(A.height, E.height);
        }
        return iB;
    }

    return iA;
}

void DynamicBVH::refit() {
    // Bottom-up refit of the entire tree
    if (root_ == -1) return;

    // Walk the tree in post-order
    struct StackEntry {
        i32 node;
        bool visited;
    };
    StackEntry stack[128];
    i32 stackSize = 0;
    stack[stackSize++] = {root_, false};

    while (stackSize > 0) {
        auto& top = stack[stackSize - 1];
        Node& node = nodes_[static_cast<u32>(top.node)];

        if (node.isLeaf() || top.visited) {
            if (!node.isLeaf()) {
                node.aabb = nodes_[static_cast<u32>(node.left)].aabb.merge(
                    nodes_[static_cast<u32>(node.right)].aabb);
            }
            --stackSize;
        } else {
            top.visited = true;
            stack[stackSize++] = {node.right, false};
            stack[stackSize++] = {node.left, false};
        }
    }
}

void DynamicBVH::queryOverlappingPairs(PairList& out) {
    PHYS_PROFILE_SCOPE("BVH::queryPairs");
    out.current.clear();
    out.added.clear();
    out.removed.clear();

    if (root_ == -1) return;

    // For each leaf, query the tree for overlapping leaves
    for (u32 i = 0; i < nodes_.size(); ++i) {
        if (nodes_[i].height < 0) continue;  // free
        if (!nodes_[i].isLeaf()) continue;

        queryAABB(nodes_[i].aabb, [&](ProxyId other) -> bool {
            if (other.value <= nodes_[i].proxyId.value) return true;  // Avoid duplicates

            BroadphasePair pair;
            pair.proxyA = nodes_[i].proxyId;
            pair.proxyB = other;
            if (pair.proxyA.value > pair.proxyB.value) {
                BroadphasePair tmp = pair;
                pair.proxyA = tmp.proxyB;
                pair.proxyB = tmp.proxyA;
            }
            out.current.pushBack(pair);
            return true;
        });
    }

    // Determine added/removed pairs compared to previous frame
    // TRADEOFF: Simple O(n²) comparison. For large pair counts, use a hash set.
    for (u32 i = 0; i < out.current.size(); ++i) {
        bool found = false;
        for (u32 j = 0; j < prevPairs_.size(); ++j) {
            if (out.current[i] == prevPairs_[j]) {
                found = true;
                break;
            }
        }
        if (!found) out.added.pushBack(out.current[i]);
    }
    for (u32 i = 0; i < prevPairs_.size(); ++i) {
        bool found = false;
        for (u32 j = 0; j < out.current.size(); ++j) {
            if (prevPairs_[i] == out.current[j]) {
                found = true;
                break;
            }
        }
        if (!found) out.removed.pushBack(prevPairs_[i]);
    }

    prevPairs_ = out.current;
}

void DynamicBVH::queryAABB(const AABB3& aabb, BroadphaseQueryCallback callback) {
    if (root_ == -1) return;

    i32 stack[128];
    i32 stackSize = 0;
    stack[stackSize++] = root_;

    while (stackSize > 0) {
        i32 nodeId = stack[--stackSize];
        if (nodeId == -1) continue;

        const Node& node = nodes_[static_cast<u32>(nodeId)];
        if (!node.aabb.intersects(aabb)) continue;

        if (node.isLeaf()) {
            if (!callback(node.proxyId)) return;
        } else {
            stack[stackSize++] = node.left;
            stack[stackSize++] = node.right;
        }
    }
}

void DynamicBVH::querySphere(const Sphere& sphere, BroadphaseQueryCallback callback) {
    queryAABB(sphere.toAABB(), callback);
}

void DynamicBVH::queryRay(const Ray& ray, f32 maxT, BroadphaseQueryCallback callback) {
    if (root_ == -1) return;

    i32 stack[128];
    i32 stackSize = 0;
    stack[stackSize++] = root_;

    while (stackSize > 0) {
        i32 nodeId = stack[--stackSize];
        if (nodeId == -1) continue;

        const Node& node = nodes_[static_cast<u32>(nodeId)];
        f32 t = rayVsAABB(ray, node.aabb, maxT);
        if (t < 0.0f) continue;

        if (node.isLeaf()) {
            if (!callback(node.proxyId)) return;
        } else {
            // Sort front-to-back
            f32 tLeft = rayVsAABB(ray, nodes_[static_cast<u32>(node.left)].aabb, maxT);
            f32 tRight = rayVsAABB(ray, nodes_[static_cast<u32>(node.right)].aabb, maxT);

            if (tLeft < tRight) {
                if (tRight >= 0.0f) stack[stackSize++] = node.right;
                if (tLeft >= 0.0f) stack[stackSize++] = node.left;
            } else {
                if (tLeft >= 0.0f) stack[stackSize++] = node.left;
                if (tRight >= 0.0f) stack[stackSize++] = node.right;
            }
        }
    }
}

// DynamicBVH::rotateNode — Box2D v3-style tree rotation
void DynamicBVH::rotateNode(i32 nodeId) {
    // Rotation is handled in balance() via AVL-style rotations
    PHYS_UNUSED(nodeId);
}

}  // namespace impulse
