#pragma once

#include <colli2de/Ray.hpp>
#include <colli2de/internal/geometry/AABB.hpp>
#include <colli2de/internal/utils/Debug.hpp>
#include <colli2de/internal/utils/Methods.hpp>
#include <colli2de/internal/utils/Serialization.hpp>
#include <colli2de/internal/utils/TraversalStack.hpp>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <memory_resource>
#include <ranges>
#include <set>
#include <utility>
#include <vector>

namespace
{
constexpr float displacementFactor = 2.2f; // Factor to adjust the displacement for fattening AABBs
// Height difference between two siblings above which the tree is rebalanced by height instead of by area
constexpr int32_t maxHeightImbalance = 1;
} // namespace

namespace c2d
{

using BitMaskType = uint64_t;
using NodeIndex = int32_t;
static constexpr NodeIndex INVALID_NODE_INDEX = -99;

template <typename IdType>
struct BVHNode
{
    AABB mBoundingBox;
    BitMaskType mCategoryBits = 1; // for collision filtering

    NodeIndex mParentIndex = INVALID_NODE_INDEX;
    NodeIndex mChild1Index = INVALID_NODE_INDEX;
    NodeIndex mChild2Index = INVALID_NODE_INDEX;

    int32_t mHeight = -1;

    IdType mId{}; // stored payload (instead of void*)

    // The serialized format keeps the slot of the former per-node mask, which no query ever used
    static constexpr BitMaskType serializedHittingBits = ~0ull;

    bool isLeaf() const
    {
        return mChild1Index == -1;
    }

    bool matchesMask(BitMaskType mask) const
    {
        return (mCategoryBits & mask) != 0;
    }

    void serialize(std::ostream& out) const;
    static BVHNode deserialize(std::istream& in);

#ifdef C2D_USE_CEREAL
    template <IsCerealArchive Archive>
    void serialize(Archive& archive);
#endif

    bool operator==(const BVHNode& other) const;

    bool operator!=(const BVHNode& other) const
    {
        return !(*this == other);
    }
};

template <typename IdType>
class DynamicBVH
{
  public:
    class LeafConstIterator;
    static constexpr uint32_t initialCapacity = 64;
    using RaycastInfo = RaycastHit<IdType>;
    using const_iterator = LeafConstIterator;
    using value_type = BVHNode<IdType>;

    DynamicBVH(float fatAABBMargin = 0.0f);

    NodeIndex createNode();
    void destroyNode(NodeIndex nodeId);

    // Inserts a new object {boundingBox, id} into the BVH and returns the index of the created node.
    // Filtering is done by the queries' mask against the proxy's category: the proxy's own mask is not stored.
    NodeIndex addProxy(IdType id,
                       AABB boundingBox,
                       BitMaskType categoryBits = 1,
                       [[maybe_unused]] BitMaskType isHittingBits = ~0ull);
    void removeProxy(NodeIndex leafIndex);
    // Moves the proxy to a new AABB, returns true if the tree structure has changed
    bool moveProxy(NodeIndex nodeIndex, AABB boundingBox);

    void clear();

    float getFatAABBMargin() const
    {
        return mFatAABBMargin;
    }

    size_t size() const
    {
        return mNodeCount;
    }

    size_t capacity() const
    {
        return mNodes.size();
    }

    size_t proxies() const
    {
        return mProxyCount;
    }

    NodeIndex getRootIndex() const
    {
        return mRootIndex;
    }

    const BVHNode<IdType>& getNode(NodeIndex index) const
    {
        return mNodes[index];
    }

    std::vector<std::pair<IdType, AABB>> data() const;
    auto leavesView() const;

    // AABB queries
    template <typename Allocator>
    void query(AABB queryAABB, std::vector<IdType, Allocator>& intersections, BitMaskType maskBits = ~0ull) const;
    // Calls onLeaf(const BVHNode<IdType>&) for every leaf overlapping the AABB and matching the mask
    template <typename OnLeaf>
    void queryLeaves(AABB queryAABB, BitMaskType maskBits, OnLeaf&& onLeaf) const;
    // Callback signature: void(size_t queryIndex, std::pmr::vector<IdType>& hits). Runs on the calling thread, since
    // the memory resource is not thread safe
    template <typename Callback>
    void batchQuery(std::pmr::monotonic_buffer_resource& poolResource,
                    const std::pmr::vector<std::pair<AABB, BitMaskType>>& queries,
                    Callback&& callback) const;
    // Callback signature: void(size_t queryIndex, std::vector<IdType>& hits)
    template <typename Callback>
    void batchQuery(const std::vector<std::pair<AABB, BitMaskType>>& queries, Callback&& callback) const;
    // Callback signature: void(IdType, IdType)
    template <typename Callback>
    void findAllCollisions(Callback&& callback) const;
    template <typename Callback>
    void findAllCollisions(const DynamicBVH<IdType>& other, Callback&& callback) const;

    // Finite raycast queries. The first hit ignores boxes entered at maxTime or later
    std::optional<RaycastInfo> firstHitRaycast(Ray ray,
                                               BitMaskType maskBits = ~0ull,
                                               float maxTime = std::numeric_limits<float>::max()) const;
    void piercingRaycast(Ray ray, std::set<RaycastInfo>& hits, BitMaskType maskBits = ~0ull) const;

    // Infinite raycast queries
    std::optional<RaycastInfo> firstHitRaycast(InfiniteRay ray,
                                               BitMaskType maskBits = ~0ull,
                                               float maxTime = std::numeric_limits<float>::max()) const;
    void piercingRaycast(InfiniteRay ray, std::set<RaycastInfo>& hits, BitMaskType maskBits = ~0ull) const;

    // Reports every proxy whose box is hit by the ray before maxTime, as callback(id, boxEntryTime). The callback
    // returns the new max time of the ray, so a closest hit search can clip the ray and skip everything behind
    // its best hit. Returns the final max time.
    template <IsRay RayType, typename Callback>
    float raycast(RayType ray,
                  Callback&& callback,
                  BitMaskType maskBits = ~0ull,
                  float maxTime = std::numeric_limits<float>::max()) const;

    void serialize(std::ostream& out) const;
    static DynamicBVH deserialize(std::istream& in);

#ifdef C2D_USE_CEREAL
    template <IsCerealArchive Archive>
    void serialize(Archive& archive);
#endif

    bool operator==(const DynamicBVH& other) const;

    bool operator!=(const DynamicBVH& other) const
    {
        return !(*this == other);
    }

  private:
    std::vector<BVHNode<IdType>> mNodes;
    float mFatAABBMargin = 0.0f;
    uint32_t mNodeCount = 0;
    uint32_t mProxyCount = 0;

    NodeIndex mRootIndex = INVALID_NODE_INDEX;
    NodeIndex mNextAvailableIndex = INVALID_NODE_INDEX;

    void doubleCapacity();
    void allocateNodes(int32_t capacity);

    void insertLeaf(NodeIndex leaf);
    void removeLeaf(NodeIndex leafIndex);
    template <typename Callback>
    void findPairsBetween(const DynamicBVH<IdType>& other,
                          NodeIndex nodeAIdx,
                          NodeIndex nodeBIdx,
                          Callback& callback) const;
    template <typename Callback>
    void findAllCollisionsRecursive(NodeIndex nodeIdx, Callback& callback) const;

    template <typename Hit>
    struct TraversalEntry
    {
        NodeIndex index;
        Hit hit;
    };

    // Depth-first traversal (second child first) of the nodes matching the mask and accepted by
    // testNode(const BVHNode&, Hit&). visitNode(const BVHNode&, const Hit&) is called in the order of a plain
    // depth-first traversal and returns whether the node's subtree has to be explored.
    template <typename Hit, typename TestNode, typename VisitNode>
    void traverse(BitMaskType maskBits, TestNode&& testNode, VisitNode&& visitNode) const;
    template <typename Hit>
    void pushAndPrefetch(TraversalStack<TraversalEntry<Hit>>& stack, TraversalEntry<Hit> entry) const;

    // Starts loading the children of a node that is about to be stacked, so they are cached once it is popped
    void prefetchChildren(const BVHNode<IdType>& node) const
    {
        if (node.isLeaf())
            return;
        __builtin_prefetch(&mNodes[node.mChild1Index]);
        __builtin_prefetch(&mNodes[node.mChild2Index]);
    }

    struct RayCandidate
    {
        NodeIndex index;
        float entryTime;
        float exitTime;
    };

    template <typename RayType>
    std::optional<RaycastInfo> firstHitRaycastImpl(RayType ray, BitMaskType maskBits, float maxTime) const;
    void pushNearestChildLast(TraversalStack<NodeIndex>& stack, const BVHNode<IdType>& node, Vec2 origin) const;
    bool isBetterHit(const RayCandidate& candidate, const RayCandidate& best) const;
    bool precedesInTraversal(NodeIndex firstLeaf, NodeIndex secondLeaf) const;
    int32_t depthOf(NodeIndex index) const;

    template <typename RayType>
    void piercingRaycastImpl(RayType ray, std::set<RaycastInfo>& hits, BitMaskType maskBits) const;

    NodeIndex findBestSiblingIndex(AABB leaf) const;
    NodeIndex balance(NodeIndex index);
    bool refit(NodeIndex index);
    bool rotateToReduceArea(NodeIndex index);
    void swapWithNephew(NodeIndex index, NodeIndex childIndex, NodeIndex nephewIndex);

  public:
    class LeafConstIterator
    {
      public:
        using iterator_category = std::forward_iterator_tag;
        using value_type = std::pair<IdType, AABB>;
        using difference_type = std::ptrdiff_t;
        using pointer = const std::pair<IdType, AABB>*;
        using reference = const std::pair<IdType, AABB>&;

        LeafConstIterator(const std::vector<BVHNode<IdType>>& nodes, uint32_t nodeIndex)
            : mNodes(nodes),
              mNodeIndex(nodeIndex)
        {
            if (mNodeIndex < nodes.size() && !nodes[mNodeIndex].isLeaf())
                next();
        }

        value_type operator*() const
        {
            mCache = std::make_pair(mNodes[mNodeIndex].mId, mNodes[mNodeIndex].mBoundingBox);
            return mCache;
        }

        pointer operator->() const
        {
            mCache = std::make_pair(mNodes[mNodeIndex].mId, mNodes[mNodeIndex].mBoundingBox);
            return &mCache;
        }

        LeafConstIterator& operator++()
        {
            next();
            return *this;
        }

        LeafConstIterator operator++(int)
        {
            LeafConstIterator tmp = *this;
            ++(*this);
            return tmp;
        }

        bool operator==(const LeafConstIterator& other) const
        {
            return mNodeIndex == other.mNodeIndex;
        }

        bool operator!=(const LeafConstIterator& other) const
        {
            return !(*this == other);
        }

      private:
        const std::vector<BVHNode<IdType>>& mNodes;
        NodeIndex mNodeIndex;
        mutable value_type mCache;

        void next()
        {
            ++mNodeIndex;
            while (mNodeIndex < mNodes.size() && !mNodes[mNodeIndex].isLeaf())
                ++mNodeIndex;
        }
    };

    LeafConstIterator begin() const
    {
        return LeafConstIterator(mNodes, 0);
    }

    LeafConstIterator end() const
    {
        return LeafConstIterator(mNodes, mNodes.size());
    }

    LeafConstIterator cbegin() const
    {
        return LeafConstIterator(mNodes, 0);
    }

    LeafConstIterator cend() const
    {
        return LeafConstIterator(mNodes, mNodes.size());
    }
};

static_assert(std::is_trivially_copyable_v<BVHNode<uint32_t>>, "BVHNode must be trivially copyable");

template <typename IdType>
DynamicBVH<IdType>::DynamicBVH(float fatAABBMargin) : mFatAABBMargin(fatAABBMargin)
{
    allocateNodes(initialCapacity);
}

template <typename IdType>
void DynamicBVH<IdType>::allocateNodes(int32_t capacity)
{
    mNodes.resize(capacity);

    // Create a singly-linked free list
    // [0] -> [1] -> [2] -> ... -> [capacity - 1] -> null
    for (NodeIndex i = 0; i < capacity - 1; ++i)
        mNodes[i].mParentIndex = i + 1;
    mNodes[capacity - 1].mParentIndex = INVALID_NODE_INDEX;

    mNextAvailableIndex = 0;
    mNodeCount = 0;
}

template <typename IdType>
void DynamicBVH<IdType>::doubleCapacity()
{
    C2D_DEBUG_ASSERT(mNextAvailableIndex == INVALID_NODE_INDEX);

    const size_t currentCapacity = capacity();
    C2D_DEBUG_ASSERT(mNodeCount == static_cast<uint32_t>(currentCapacity));

    const size_t newCapacity = currentCapacity << 1;
    mNodes.resize(newCapacity);

    // Chain the new nodes only: all the current ones are in use
    for (NodeIndex i = static_cast<NodeIndex>(currentCapacity); i < static_cast<NodeIndex>(newCapacity) - 1; ++i)
        mNodes[i].mParentIndex = i + 1;
    mNodes[newCapacity - 1].mParentIndex = INVALID_NODE_INDEX;

    mNextAvailableIndex = currentCapacity;
}

template <typename IdType>
NodeIndex DynamicBVH<IdType>::createNode()
{
    if (mNextAvailableIndex == INVALID_NODE_INDEX)
        doubleCapacity();

    const NodeIndex nodeId = mNextAvailableIndex;
    BVHNode<IdType>& node = mNodes[nodeId];

    mNextAvailableIndex = node.mParentIndex;
    node.mParentIndex = INVALID_NODE_INDEX;
    node.mChild1Index = -1;
    node.mChild2Index = -1;
    node.mHeight = 0;
    node.mId = IdType{};

    ++mNodeCount;
    return nodeId;
}

template <typename IdType>
void DynamicBVH<IdType>::destroyNode(NodeIndex nodeId)
{
    C2D_DEBUG_ASSERT(0 <= nodeId && nodeId < static_cast<NodeIndex>(mNodes.size()));
    BVHNode<IdType>& node = mNodes[nodeId];

    node.mParentIndex = mNextAvailableIndex;
    node.mHeight = -1;
    node.mChild1Index = INVALID_NODE_INDEX;
    node.mChild2Index = INVALID_NODE_INDEX;
    node.mId = IdType{};

    mNextAvailableIndex = nodeId;
    --mNodeCount;
}

template <typename IdType>
NodeIndex DynamicBVH<IdType>::addProxy(IdType id,
                                       AABB boundingBox,
                                       BitMaskType categoryBits,
                                       [[maybe_unused]] BitMaskType isHittingBits)
{
    const NodeIndex nodeId = createNode();
    BVHNode<IdType>& node = mNodes[nodeId];

    node.mBoundingBox = boundingBox.fattened(mFatAABBMargin);
    node.mId = id;
    node.mCategoryBits = categoryBits;

    ++mProxyCount;
    insertLeaf(nodeId);
    return nodeId;
}

template <typename IdType>
void DynamicBVH<IdType>::removeProxy(NodeIndex leafIndex)
{
    --mProxyCount;
    removeLeaf(leafIndex);
    destroyNode(leafIndex);
}

template <typename IdType>
void DynamicBVH<IdType>::clear()
{
    mNodes.clear();
    mNodeCount = 0;
    mRootIndex = INVALID_NODE_INDEX;
    mNextAvailableIndex = INVALID_NODE_INDEX;
    allocateNodes(initialCapacity);
}

template <typename IdType>
bool DynamicBVH<IdType>::moveProxy(NodeIndex nodeIndex, AABB newAABB)
{
    auto& node = mNodes[nodeIndex];

    // If the current fattened AABB contains the new AABB, no need to update the
    // tree
    if (node.mBoundingBox.contains(newAABB))
        return false;

    // Update the leaf AABB in place and propagate the change up the tree.
    // This avoids expensive remove/insert operations for large displacements.
    const Vec2 displacement = Vec2((newAABB.min.x - node.mBoundingBox.min.x) * displacementFactor,
                                   (newAABB.min.y - node.mBoundingBox.min.y) * displacementFactor);
    const AABB fatAabb = newAABB.fattened(mFatAABBMargin, displacement);
    node.mBoundingBox = fatAabb;

    NodeIndex currentIndex = node.mParentIndex;
    while (currentIndex != INVALID_NODE_INDEX)
    {
        auto& parent = mNodes[currentIndex];
        const NodeIndex child1 = parent.mChild1Index;
        const NodeIndex child2 = parent.mChild2Index;

        const AABB newParentAABB = AABB::combine(mNodes[child1].mBoundingBox, mNodes[child2].mBoundingBox);
        if (newParentAABB.isIdentical(parent.mBoundingBox))
            break;

        parent.mBoundingBox = newParentAABB;
        currentIndex = parent.mParentIndex;
    }
    return true;
}

template <typename IdType>
void DynamicBVH<IdType>::insertLeaf(NodeIndex leafIndex)
{
    if (mRootIndex == INVALID_NODE_INDEX)
    {
        mRootIndex = leafIndex;
        mNodes[mRootIndex].mParentIndex = INVALID_NODE_INDEX;
        return;
    }

    const NodeIndex siblingIndex = findBestSiblingIndex(mNodes[leafIndex].mBoundingBox);
    const NodeIndex oldParentIndex = mNodes[siblingIndex].mParentIndex;
    const NodeIndex newParentIndex = createNode();

    auto& leaf = mNodes[leafIndex];
    auto& sibling = mNodes[siblingIndex];
    auto& newParent = mNodes[newParentIndex];

    newParent.mParentIndex = oldParentIndex;
    newParent.mBoundingBox = AABB::combine(leaf.mBoundingBox, sibling.mBoundingBox);
    newParent.mHeight = sibling.mHeight + 1;
    newParent.mCategoryBits = sibling.mCategoryBits | leaf.mCategoryBits;

    if (oldParentIndex != INVALID_NODE_INDEX)
    {
        auto& oldParent = mNodes[oldParentIndex];
        if (oldParent.mChild1Index == siblingIndex)
            oldParent.mChild1Index = newParentIndex;
        else
            oldParent.mChild2Index = newParentIndex;

        newParent.mChild1Index = siblingIndex;
        newParent.mChild2Index = leafIndex;
        sibling.mParentIndex = newParentIndex;
        leaf.mParentIndex = newParentIndex;
    }
    else
    {
        newParent.mChild1Index = siblingIndex;
        newParent.mChild2Index = leafIndex;
        sibling.mParentIndex = newParentIndex;
        leaf.mParentIndex = newParentIndex;
        mRootIndex = newParentIndex;
    }

    // Walk up the tree fixing heights and AABBs, rotating the nodes to keep the tree both shallow and tight
    // The rotations of a node only depend on its children and grandchildren: once an ancestor is left untouched,
    // nothing changes above it. The new parent is already up to date, but its own parent is not.
    NodeIndex currentNodeIndex = newParentIndex;
    while (currentNodeIndex != INVALID_NODE_INDEX)
    {
        const NodeIndex balancedIndex = balance(currentNodeIndex);
        const bool isRefitted = refit(balancedIndex);
        const bool isRotated = rotateToReduceArea(balancedIndex);
        const bool isUntouched = balancedIndex == currentNodeIndex && !isRefitted && !isRotated;
        if (isUntouched && currentNodeIndex != newParentIndex)
            break;
        currentNodeIndex = mNodes[balancedIndex].mParentIndex;
    }
}

// Recomputes the box, height and category of a node from its children, returns whether any of them changed
template <typename IdType>
bool DynamicBVH<IdType>::refit(NodeIndex index)
{
    auto& node = mNodes[index];
    const auto& child1 = mNodes[node.mChild1Index];
    const auto& child2 = mNodes[node.mChild2Index];

    const AABB boundingBox = AABB::combine(child1.mBoundingBox, child2.mBoundingBox);
    const int32_t height = 1 + std::max(child1.mHeight, child2.mHeight);
    const BitMaskType categoryBits = child1.mCategoryBits | child2.mCategoryBits;
    const bool isChanged =
        !boundingBox.isIdentical(node.mBoundingBox) || height != node.mHeight || categoryBits != node.mCategoryBits;

    node.mBoundingBox = boundingBox;
    node.mHeight = height;
    node.mCategoryBits = categoryBits;
    return isChanged;
}

// Tree rotations of Box2D v3: a child of the node swaps place with a child of its sibling (a nephew) when that
// shrinks the sibling's box. The node's own box does not change, so the ancestors are not affected.
template <typename IdType>
bool DynamicBVH<IdType>::rotateToReduceArea(NodeIndex index)
{
    const auto& node = mNodes[index];
    if (node.mHeight < 2)
        return false;

    NodeIndex bestChild = INVALID_NODE_INDEX;
    NodeIndex bestNephew = INVALID_NODE_INDEX;
    float bestAreaChange = 0.0f;
    const auto tryRotations = [&](NodeIndex childIndex, NodeIndex siblingIndex)
    {
        const auto& sibling = mNodes[siblingIndex];
        if (sibling.isLeaf())
            return;

        const float siblingArea = sibling.mBoundingBox.perimeter();
        const auto& child = mNodes[childIndex];
        const auto tryNephew = [&](NodeIndex nephewIndex, NodeIndex remainingIndex)
        {
            // The swap must keep both the sibling and the node balanced by height
            const auto& remaining = mNodes[remainingIndex];
            const int32_t newSiblingHeight = 1 + std::max(child.mHeight, remaining.mHeight);
            if (std::abs(child.mHeight - remaining.mHeight) > maxHeightImbalance ||
                std::abs(mNodes[nephewIndex].mHeight - newSiblingHeight) > maxHeightImbalance)
                return;

            const float area = AABB::combine(child.mBoundingBox, remaining.mBoundingBox).perimeter();
            if (area - siblingArea < bestAreaChange)
            {
                bestAreaChange = area - siblingArea;
                bestChild = childIndex;
                bestNephew = nephewIndex;
            }
        };
        tryNephew(sibling.mChild1Index, sibling.mChild2Index);
        tryNephew(sibling.mChild2Index, sibling.mChild1Index);
    };
    tryRotations(node.mChild1Index, node.mChild2Index);
    tryRotations(node.mChild2Index, node.mChild1Index);

    if (bestChild == INVALID_NODE_INDEX)
        return false;
    swapWithNephew(index, bestChild, bestNephew);
    return true;
}

template <typename IdType>
void DynamicBVH<IdType>::swapWithNephew(NodeIndex index, NodeIndex childIndex, NodeIndex nephewIndex)
{
    auto& node = mNodes[index];
    const NodeIndex siblingIndex = node.mChild1Index == childIndex ? node.mChild2Index : node.mChild1Index;
    auto& sibling = mNodes[siblingIndex];

    if (node.mChild1Index == childIndex)
        node.mChild1Index = nephewIndex;
    else
        node.mChild2Index = nephewIndex;
    if (sibling.mChild1Index == nephewIndex)
        sibling.mChild1Index = childIndex;
    else
        sibling.mChild2Index = childIndex;

    mNodes[childIndex].mParentIndex = siblingIndex;
    mNodes[nephewIndex].mParentIndex = index;
    refit(siblingIndex);
    refit(index);
}

template <typename IdType>
void DynamicBVH<IdType>::removeLeaf(NodeIndex leafIndex)
{
    if (leafIndex == mRootIndex)
    {
        // destroyNode(rootIndex);
        mRootIndex = INVALID_NODE_INDEX;
        return;
    }

    const NodeIndex parentIndex = mNodes[leafIndex].mParentIndex;
    const NodeIndex grandParentIndex = mNodes[parentIndex].mParentIndex;
    const NodeIndex siblingIndex = (mNodes[parentIndex].mChild1Index == leafIndex) ? mNodes[parentIndex].mChild2Index
                                                                                   : mNodes[parentIndex].mChild1Index;

    // Connect sibling to grandparent
    if (grandParentIndex != INVALID_NODE_INDEX)
    {
        if (mNodes[grandParentIndex].mChild1Index == parentIndex)
            mNodes[grandParentIndex].mChild1Index = siblingIndex;
        else
            mNodes[grandParentIndex].mChild2Index = siblingIndex;
        mNodes[siblingIndex].mParentIndex = grandParentIndex;
    }
    else
    {
        mRootIndex = siblingIndex;
        mNodes[siblingIndex].mParentIndex = INVALID_NODE_INDEX;
    }

    // Recycle parent node
    destroyNode(parentIndex);

    // Walk up and fix heights and AABBs (including rebalancing). The rebalancing of a node only depends on its
    // children: once a node is left untouched, nothing changes above it.
    NodeIndex currentNodeIndex = grandParentIndex;
    while (currentNodeIndex != INVALID_NODE_INDEX)
    {
        const NodeIndex balancedIndex = balance(currentNodeIndex);
        const bool isRefitted = refit(balancedIndex);
        if (balancedIndex == currentNodeIndex && !isRefitted)
            break;
        currentNodeIndex = mNodes[balancedIndex].mParentIndex;
    }
}

// Branch-and-bound search of the sibling minimizing the surface area heuristic (SAH) cost, as in Box2D v3
// (https://box2d.org/posts/2024/08/insert-test/). The cost of a candidate is the perimeter of the new parent plus
// the perimeter increase of every ancestor ("inherited" cost).
template <typename IdType>
NodeIndex DynamicBVH<IdType>::findBestSiblingIndex(AABB leaf) const
{
    const Vec2 leafCenter = leaf.center();
    const float leafArea = leaf.perimeter();

    NodeIndex index = mRootIndex;
    float areaBase = mNodes[index].mBoundingBox.perimeter();
    float directCost = AABB::combine(mNodes[index].mBoundingBox, leaf).perimeter();
    float inheritedCost = 0.0f;

    NodeIndex bestSibling = index;
    float bestCost = directCost;

    while (!mNodes[index].isLeaf())
    {
        const NodeIndex child1Index = mNodes[index].mChild1Index;
        const NodeIndex child2Index = mNodes[index].mChild2Index;

        const float cost = directCost + inheritedCost;
        if (cost < bestCost)
        {
            bestSibling = index;
            bestCost = cost;
        }

        // Inheritance cost seen by the children
        inheritedCost += directCost - areaBase;

        const auto& child1 = mNodes[child1Index];
        const auto& child2 = mNodes[child2Index];
        const bool isLeaf1 = child1.isLeaf();
        const bool isLeaf2 = child2.isLeaf();
        // The descent goes on with one of the children: start loading both of their children
        prefetchChildren(child1);
        prefetchChildren(child2);

        // Lower bound of the cost of inserting the leaf below each child
        float lowerCost1 = std::numeric_limits<float>::max();
        float lowerCost2 = std::numeric_limits<float>::max();
        float area1 = 0.0f;
        float area2 = 0.0f;
        const float directCost1 = AABB::combine(child1.mBoundingBox, leaf).perimeter();
        const float directCost2 = AABB::combine(child2.mBoundingBox, leaf).perimeter();

        if (isLeaf1)
        {
            const float cost1 = directCost1 + inheritedCost;
            if (cost1 < bestCost)
            {
                bestSibling = child1Index;
                bestCost = cost1;
            }
        }
        else
        {
            area1 = child1.mBoundingBox.perimeter();
            lowerCost1 = inheritedCost + directCost1 + std::min(leafArea - area1, 0.0f);
        }

        if (isLeaf2)
        {
            const float cost2 = directCost2 + inheritedCost;
            if (cost2 < bestCost)
            {
                bestSibling = child2Index;
                bestCost = cost2;
            }
        }
        else
        {
            area2 = child2.mBoundingBox.perimeter();
            lowerCost2 = inheritedCost + directCost2 + std::min(leafArea - area2, 0.0f);
        }

        if (isLeaf1 && isLeaf2)
            break;
        // The cost cannot decrease anymore
        if (bestCost <= lowerCost1 && bestCost <= lowerCost2)
            break;

        if (lowerCost1 == lowerCost2 && !isLeaf1)
        {
            // Both children fully contain the leaf: fall back to the centroid distance
            lowerCost1 = (child1.mBoundingBox.center() - leafCenter).lengthSqr();
            lowerCost2 = (child2.mBoundingBox.center() - leafCenter).lengthSqr();
        }

        if (lowerCost1 < lowerCost2 && !isLeaf1)
        {
            index = child1Index;
            areaBase = area1;
            directCost = directCost1;
        }
        else
        {
            index = child2Index;
            areaBase = area2;
            directCost = directCost2;
        }
    }

    return bestSibling;
}

template <typename IdType>
NodeIndex DynamicBVH<IdType>::balance(NodeIndex index)
{
    BVHNode<IdType>& node = mNodes[index];

    const NodeIndex child1Index = node.mChild1Index;
    const NodeIndex child2Index = node.mChild2Index;
    const BVHNode<IdType>& child1 = mNodes[child1Index];
    const BVHNode<IdType>& child2 = mNodes[child2Index];

    const int32_t unbalanceBetweenChildren = child2.mHeight - child1.mHeight;

    NodeIndex movingUpChildIndex;
    NodeIndex grandChild1Index;
    NodeIndex grandChild2Index;
    bool isRightRotation;
    if (unbalanceBetweenChildren > maxHeightImbalance)
    {
        // Rotate Child2 up
        grandChild1Index = child2.mChild1Index;
        grandChild2Index = child2.mChild2Index;
        movingUpChildIndex = child2Index;
        isRightRotation = true;
    }
    else if (unbalanceBetweenChildren < -maxHeightImbalance)
    {
        // Rotate Child1 up
        grandChild1Index = child1.mChild1Index;
        grandChild2Index = child1.mChild2Index;
        movingUpChildIndex = child1Index;
        isRightRotation = false;
    }
    else
    {
        // No rotation needed
        return index;
    }

    BVHNode<IdType>& movingUpChild = mNodes[movingUpChildIndex];

    // Swap node and movingUpChild
    movingUpChild.mChild1Index = index;
    movingUpChild.mParentIndex = node.mParentIndex;
    node.mParentIndex = movingUpChildIndex;

    if (movingUpChild.mParentIndex != INVALID_NODE_INDEX)
    {
        BVHNode<IdType>& parent = mNodes[movingUpChild.mParentIndex];
        if (parent.mChild1Index == index)
            parent.mChild1Index = movingUpChildIndex;
        else
            parent.mChild2Index = movingUpChildIndex;
    }
    else
    {
        mRootIndex = movingUpChildIndex;
    }

    // Pick the taller child for attachment
    NodeIndex attachIndex, remainIndex;
    if ((mNodes[grandChild1Index].mHeight > mNodes[grandChild2Index].mHeight))
    {
        attachIndex = grandChild1Index;
        remainIndex = grandChild2Index;
    }
    else
    {
        attachIndex = grandChild2Index;
        remainIndex = grandChild1Index;
    }

    if (isRightRotation)
    {
        movingUpChild.mChild2Index = attachIndex;
        node.mChild2Index = remainIndex;
    }
    else
    {
        movingUpChild.mChild2Index = attachIndex;
        node.mChild1Index = remainIndex;
    }

    mNodes[attachIndex].mParentIndex = movingUpChildIndex;
    mNodes[remainIndex].mParentIndex = index;

    // Recompute AABBs and heights
    if (isRightRotation)
    {
        node.mBoundingBox = AABB::combine(child1.mBoundingBox, mNodes[remainIndex].mBoundingBox);
        movingUpChild.mBoundingBox = AABB::combine(node.mBoundingBox, mNodes[attachIndex].mBoundingBox);

        node.mHeight = 1 + std::max(child1.mHeight, mNodes[remainIndex].mHeight);
        movingUpChild.mHeight = 1 + std::max(node.mHeight, mNodes[attachIndex].mHeight);

        node.mCategoryBits = child1.mCategoryBits | mNodes[remainIndex].mCategoryBits;
        movingUpChild.mCategoryBits = node.mCategoryBits | mNodes[attachIndex].mCategoryBits;
    }
    else
    {
        node.mBoundingBox = AABB::combine(child2.mBoundingBox, mNodes[remainIndex].mBoundingBox);
        movingUpChild.mBoundingBox = AABB::combine(node.mBoundingBox, mNodes[attachIndex].mBoundingBox);

        node.mHeight = 1 + std::max(child2.mHeight, mNodes[remainIndex].mHeight);
        movingUpChild.mHeight = 1 + std::max(node.mHeight, mNodes[attachIndex].mHeight);

        node.mCategoryBits = child2.mCategoryBits | mNodes[remainIndex].mCategoryBits;
        movingUpChild.mCategoryBits = node.mCategoryBits | mNodes[attachIndex].mCategoryBits;
    }

    return movingUpChildIndex;
}

template <typename IdType>
std::vector<std::pair<IdType, AABB>> DynamicBVH<IdType>::data() const
{
    if (mRootIndex == INVALID_NODE_INDEX)
        return {};

    // Live nodes can sit anywhere in the pool once nodes are freed and reused
    std::vector<std::pair<IdType, AABB>> result;
    result.reserve(mProxyCount);
    for (const auto& node : mNodes)
    {
        if (node.isLeaf())
            result.emplace_back(node.mId, node.mBoundingBox);
    }

    return result;
}

template <typename IdType>
auto DynamicBVH<IdType>::leavesView() const
{
    return mNodes | std::views::filter([](const auto& node) { return node.isLeaf(); }) |
           std::views::transform([](const auto& node) { return std::pair<IdType, AABB>{node.mId, node.mBoundingBox}; });
}

// The children of a node are tested before being stacked, so the loads of both overlap. A plain traversal pops the
// second child first, then the first one once the second subtree is done: the leaves hit are visited right away when
// nothing has to come before them, and the rest is stacked.
template <typename IdType>
template <typename Hit, typename TestNode, typename VisitNode>
void DynamicBVH<IdType>::traverse(BitMaskType maskBits, TestNode&& testNode, VisitNode&& visitNode) const
{
    if (mRootIndex == INVALID_NODE_INDEX)
        return;

    // Collision detected only if the node's categoryBits match the maskBits
    const auto isHit = [&](TraversalEntry<Hit>& entry)
    {
        const auto& node = mNodes[entry.index];
        return node.matchesMask(maskBits) && testNode(node, entry.hit);
    };

    TraversalStack<TraversalEntry<Hit>> stack;
    if (TraversalEntry<Hit> root{mRootIndex, {}}; isHit(root))
        stack.push(root);

    while (!stack.empty())
    {
        const TraversalEntry<Hit> entry = stack.pop();
        const auto& node = mNodes[entry.index];
        if (!visitNode(node, entry.hit) || node.isLeaf())
            continue;

        TraversalEntry<Hit> child1{node.mChild1Index, {}};
        TraversalEntry<Hit> child2{node.mChild2Index, {}};
        const bool isHit1 = isHit(child1);
        const bool isHit2 = isHit(child2);
        const bool isExpanding2 = isHit2 && !mNodes[child2.index].isLeaf();
        const bool isVisitingLeaf1Now = isHit1 && mNodes[child1.index].isLeaf() && !isExpanding2;
        if (isHit1 && !isVisitingLeaf1Now)
            pushAndPrefetch(stack, child1);
        if (isExpanding2)
            pushAndPrefetch(stack, child2);
        else if (isHit2)
            visitNode(mNodes[child2.index], child2.hit);
        if (isVisitingLeaf1Now)
            visitNode(mNodes[child1.index], child1.hit);
    }
}

template <typename IdType>
template <typename Hit>
void DynamicBVH<IdType>::pushAndPrefetch(TraversalStack<TraversalEntry<Hit>>& stack, TraversalEntry<Hit> entry) const
{
    stack.push(entry);
    prefetchChildren(mNodes[entry.index]);
}

template <typename IdType>
template <typename OnLeaf>
void DynamicBVH<IdType>::queryLeaves(AABB queryAABB, BitMaskType maskBits, OnLeaf&& onLeaf) const
{
    struct NoHitData
    {
    };
    traverse<NoHitData>(
        maskBits,
        // Skip the whole subtree (since it is contained in the node's AABB)
        [&](const BVHNode<IdType>& node, NoHitData&) { return node.mBoundingBox.intersects(queryAABB); },
        [&](const BVHNode<IdType>& node, NoHitData)
        {
            if (node.isLeaf())
                onLeaf(node);
            return true;
        });
}

template <typename IdType>
template <typename Allocator>
void DynamicBVH<IdType>::query(AABB queryAABB,
                               std::vector<IdType, Allocator>& intersections,
                               BitMaskType maskBits) const
{
    queryLeaves(queryAABB, maskBits, [&](const BVHNode<IdType>& leaf) { intersections.push_back(leaf.mId); });
}

template <typename IdType>
template <typename Callback>
void DynamicBVH<IdType>::batchQuery(std::pmr::monotonic_buffer_resource& poolResource,
                                    const std::pmr::vector<std::pair<AABB, BitMaskType>>& queries,
                                    Callback&& callback) const
{
    // The resource is not thread safe: the queries run on the calling thread and reuse one hits vector
    std::pmr::vector<IdType> hits{&poolResource};
    for (size_t i = 0; i < queries.size(); ++i)
    {
        hits.clear();
        query(queries[i].first, hits, queries[i].second);
        if (!hits.empty())
            callback(i, hits);
    }
}

template <typename IdType>
template <typename Callback>
void DynamicBVH<IdType>::batchQuery(const std::vector<std::pair<AABB, BitMaskType>>& queries,
                                    Callback&& callback) const
{
    C2D_PARALLEL_FOR(0,
                     queries.size(),
                     [&](size_t i)
                     {
                         std::vector<IdType> hits;
                         query(queries[i].first, hits, queries[i].second);
                         if (!hits.empty())
                             callback(i, hits);
                     });
}

// The hits are collected in a set, so the traversal order does not matter: leaves are reported as soon as their
// parent is reached and only internal nodes are stacked
template <typename IdType>
template <typename RayType>
void DynamicBVH<IdType>::piercingRaycastImpl(RayType ray, std::set<RaycastInfo>& hits, BitMaskType maskBits) const
{
    if (mRootIndex == INVALID_NODE_INDEX)
        return;

    const PrecomputedRay precomputedRay(ray);
    TraversalStack<NodeIndex> stack;
    const auto visit = [&](NodeIndex index)
    {
        const auto& node = mNodes[index];
        float entryTime;
        float exitTime;
        if (!node.matchesMask(maskBits) || !precomputedRay.intersects(node.mBoundingBox, entryTime, exitTime))
            return;
        if (node.isLeaf())
            hits.insert(RaycastInfo::fromRay(node.mId, ray, entryTime, exitTime));
        else
        {
            stack.push(index);
            prefetchChildren(node);
        }
    };

    visit(mRootIndex);
    while (!stack.empty())
    {
        const auto& node = mNodes[stack.pop()];
        visit(node.mChild1Index);
        visit(node.mChild2Index);
    }
}

// The first hit is the leaf entered first; among leaves entered at the same time, the one a depth-first traversal
// visiting the second child first reaches first. This does not depend on the traversal order, so the child closest
// to the ray start is explored first (as in Box2D) and the search narrows fast.
template <typename IdType>
template <typename RayType>
std::optional<typename DynamicBVH<IdType>::RaycastInfo> DynamicBVH<IdType>::firstHitRaycastImpl(
    RayType ray, BitMaskType maskBits, float maxTime) const
{
    if (mRootIndex == INVALID_NODE_INDEX)
        return std::nullopt;

    const PrecomputedRay precomputedRay(ray);
    RayCandidate best{INVALID_NODE_INDEX, maxTime, maxTime};
    TraversalStack<NodeIndex> stack;
    stack.push(mRootIndex);
    while (!stack.empty())
    {
        RayCandidate candidate{stack.pop(), 0.0f, 0.0f};
        const auto& node = mNodes[candidate.index];
        // Children are contained in their node, so they cannot be entered earlier than it
        if (!node.matchesMask(maskBits) ||
            !precomputedRay.intersects(node.mBoundingBox, candidate.entryTime, candidate.exitTime) ||
            candidate.entryTime > best.entryTime)
            continue;

        if (!node.isLeaf())
            pushNearestChildLast(stack, node, ray.start);
        else if (isBetterHit(candidate, best))
            best = candidate;
    }

    if (best.index == INVALID_NODE_INDEX)
        return std::nullopt;
    return RaycastInfo::fromRay(mNodes[best.index].mId, ray, best.entryTime, best.exitTime);
}

// Stacks the children of a node so the one whose center is closest to the origin is popped first
template <typename IdType>
void DynamicBVH<IdType>::pushNearestChildLast(TraversalStack<NodeIndex>& stack,
                                              const BVHNode<IdType>& node,
                                              Vec2 origin) const
{
    const auto& child1 = mNodes[node.mChild1Index];
    const auto& child2 = mNodes[node.mChild2Index];
    prefetchChildren(child1);
    prefetchChildren(child2);

    const float distanceSqr1 = (child1.mBoundingBox.center() - origin).lengthSqr();
    const float distanceSqr2 = (child2.mBoundingBox.center() - origin).lengthSqr();
    if (distanceSqr1 < distanceSqr2)
    {
        stack.push(node.mChild2Index);
        stack.push(node.mChild1Index);
    }
    else
    {
        stack.push(node.mChild1Index);
        stack.push(node.mChild2Index);
    }
}

template <typename IdType>
bool DynamicBVH<IdType>::isBetterHit(const RayCandidate& candidate, const RayCandidate& best) const
{
    if (candidate.entryTime != best.entryTime)
        return candidate.entryTime < best.entryTime;
    return best.index != INVALID_NODE_INDEX && precedesInTraversal(candidate.index, best.index);
}

// Whether a depth-first traversal visiting the second child first reaches firstLeaf before secondLeaf
template <typename IdType>
bool DynamicBVH<IdType>::precedesInTraversal(NodeIndex firstLeaf, NodeIndex secondLeaf) const
{
    NodeIndex first = firstLeaf;
    NodeIndex second = secondLeaf;
    int32_t firstDepth = depthOf(first);
    int32_t secondDepth = depthOf(second);
    for (; firstDepth > secondDepth; --firstDepth)
        first = mNodes[first].mParentIndex;
    for (; secondDepth > firstDepth; --secondDepth)
        second = mNodes[second].mParentIndex;

    while (mNodes[first].mParentIndex != mNodes[second].mParentIndex)
    {
        first = mNodes[first].mParentIndex;
        second = mNodes[second].mParentIndex;
    }
    return mNodes[mNodes[first].mParentIndex].mChild2Index == first;
}

template <typename IdType>
int32_t DynamicBVH<IdType>::depthOf(NodeIndex index) const
{
    int32_t depth = 0;
    for (NodeIndex current = mNodes[index].mParentIndex; current != INVALID_NODE_INDEX;
         current = mNodes[current].mParentIndex)
        ++depth;
    return depth;
}

template <typename IdType>
template <IsRay RayType, typename Callback>
float DynamicBVH<IdType>::raycast(RayType ray, Callback&& callback, BitMaskType maskBits, float maxTime) const
{
    struct EntryTime
    {
        float value;
    };
    const PrecomputedRay precomputedRay(ray);
    traverse<EntryTime>(
        maskBits,
        [&](const BVHNode<IdType>& node, EntryTime& entryTime)
        {
            float exitTime;
            return precomputedRay.intersects(node.mBoundingBox, entryTime.value, exitTime);
        },
        [&](const BVHNode<IdType>& node, EntryTime entryTime)
        {
            // Children are contained in their node, so they cannot be entered earlier than it
            if (entryTime.value > maxTime)
                return false;
            if (node.isLeaf())
                maxTime = callback(node.mId, entryTime.value);
            return true;
        });
    return maxTime;
}

template <typename IdType>
void DynamicBVH<IdType>::piercingRaycast(Ray ray, std::set<RaycastInfo>& hits, BitMaskType maskBits) const
{
    piercingRaycastImpl(ray, hits, maskBits);
}

template <typename IdType>
std::optional<typename DynamicBVH<IdType>::RaycastInfo> DynamicBVH<IdType>::firstHitRaycast(Ray ray,
                                                                                            BitMaskType maskBits,
                                                                                            float maxTime) const
{
    return firstHitRaycastImpl(ray, maskBits, maxTime);
}

template <typename IdType>
void DynamicBVH<IdType>::piercingRaycast(InfiniteRay ray, std::set<RaycastInfo>& hits, BitMaskType maskBits) const
{
    piercingRaycastImpl(ray, hits, maskBits);
}

template <typename IdType>
std::optional<typename DynamicBVH<IdType>::RaycastInfo> DynamicBVH<IdType>::firstHitRaycast(InfiniteRay ray,
                                                                                            BitMaskType maskBits,
                                                                                            float maxTime) const
{
    return firstHitRaycastImpl(ray, maskBits, maxTime);
}

template <typename IdType>
template <typename Callback>
void DynamicBVH<IdType>::findAllCollisions(Callback&& callback) const
{
    findAllCollisionsRecursive(mRootIndex, callback);
}

template <typename IdType>
template <typename Callback>
void DynamicBVH<IdType>::findAllCollisions(const DynamicBVH<IdType>& other, Callback&& callback) const
{
    findPairsBetween(other, mRootIndex, other.mRootIndex, callback);
}

template <typename IdType>
template <typename Callback>
void DynamicBVH<IdType>::findPairsBetween(const DynamicBVH<IdType>& other,
                                          NodeIndex nodeAIdx,
                                          NodeIndex nodeBIdx,
                                          Callback& callback) const
{
    if (nodeAIdx == INVALID_NODE_INDEX || nodeBIdx == INVALID_NODE_INDEX)
        return;
    // Within the same tree, a node never pairs with itself
    if (this == &other && nodeAIdx == nodeBIdx)
        return;

    const auto& nodeA = mNodes[nodeAIdx];
    const auto& nodeB = other.mNodes[nodeBIdx];

    // Check bitmask compatibility
    if (!nodeA.matchesMask(nodeB.mCategoryBits) || !nodeB.matchesMask(nodeA.mCategoryBits))
        return;
    if (!nodeA.mBoundingBox.intersects(nodeB.mBoundingBox))
        return;

    const bool isLeafA = nodeA.isLeaf();
    const bool isLeafB = nodeB.isLeaf();
    if (isLeafA && isLeafB)
    {
        callback(nodeA.mId, nodeB.mId);
        return;
    }

    // Expand the node with greater height (heuristic)
    if (isLeafA || (!isLeafB && nodeB.mHeight > nodeA.mHeight))
    {
        findPairsBetween(other, nodeAIdx, nodeB.mChild1Index, callback);
        findPairsBetween(other, nodeAIdx, nodeB.mChild2Index, callback);
    }
    else
    {
        findPairsBetween(other, nodeA.mChild1Index, nodeBIdx, callback);
        findPairsBetween(other, nodeA.mChild2Index, nodeBIdx, callback);
    }
}

template <typename IdType>
template <typename Callback>
void DynamicBVH<IdType>::findAllCollisionsRecursive(NodeIndex nodeIdx, Callback& callback) const
{
    if (nodeIdx == INVALID_NODE_INDEX)
        return;

    const auto& node = mNodes[nodeIdx];
    if (node.isLeaf())
        return;

    // Check all pairs between children
    findPairsBetween(*this, node.mChild1Index, node.mChild2Index, callback);

    // Check pairs within each child
    findAllCollisionsRecursive(node.mChild1Index, callback);
    findAllCollisionsRecursive(node.mChild2Index, callback);
}

template <typename IdType>
void DynamicBVH<IdType>::serialize(std::ostream& out) const
{
    Writer writer(out);

    writer(mFatAABBMargin);
    writer(mRootIndex);
    writer(mNodeCount);
    writer(mProxyCount);
    writer(mNextAvailableIndex);

    // Write nodes vector size
    const size_t nodesSize = mNodes.size();
    writer(nodesSize);

    // Write nodes
    for (const auto& node : mNodes)
        node.serialize(out);
}

template <typename IdType>
DynamicBVH<IdType> DynamicBVH<IdType>::deserialize(std::istream& in)
{
    Reader reader(in);

    float fatAABBMargin;
    reader(fatAABBMargin);

    DynamicBVH<IdType> bvh(fatAABBMargin);

    reader(bvh.mRootIndex);
    reader(bvh.mNodeCount);
    reader(bvh.mProxyCount);
    reader(bvh.mNextAvailableIndex);

    size_t nodesSize;
    reader(nodesSize);

    // Replace the preallocated storage created by the constructor
    bvh.mNodes.clear();
    bvh.mNodes.reserve(nodesSize);
    for (size_t i = 0; i < nodesSize; ++i)
        bvh.mNodes.emplace_back(BVHNode<IdType>::deserialize(in));

    return bvh;
}

#ifdef C2D_USE_CEREAL
template <typename IdType>
template <IsCerealArchive Archive>
void DynamicBVH<IdType>::serialize(Archive& archive)
{
    archive(mFatAABBMargin);
    archive(mRootIndex);
    archive(mNodeCount);
    archive(mProxyCount);
    archive(mNextAvailableIndex);
    archive(mNodes);
}
#endif

template <typename IdType>
bool DynamicBVH<IdType>::operator==(const DynamicBVH& other) const
{
    if (!float_equals(mFatAABBMargin, other.mFatAABBMargin))
        return false;
    if (mNodeCount != other.mNodeCount)
        return false;
    if (mProxyCount != other.mProxyCount)
        return false;
    if (mRootIndex != other.mRootIndex)
        return false;
    if (mNextAvailableIndex != other.mNextAvailableIndex)
        return false;
    if (mNodes != other.mNodes)
        return false;

    return true;
}

template <typename IdType>
void BVHNode<IdType>::serialize(std::ostream& out) const
{
    Writer writer(out);

    writer(mBoundingBox.min.x);
    writer(mBoundingBox.min.y);
    writer(mBoundingBox.max.x);
    writer(mBoundingBox.max.y);
    writer(mCategoryBits);
    writer(serializedHittingBits);
    writer(mParentIndex);
    writer(mChild1Index);
    writer(mChild2Index);
    writer(mHeight);
    writer(mId);
}

template <typename IdType>
BVHNode<IdType> BVHNode<IdType>::deserialize(std::istream& in)
{
    Reader reader(in);
    BVHNode<IdType> node;

    reader(node.mBoundingBox);
    reader(node.mCategoryBits);
    BitMaskType hittingBits;
    reader(hittingBits);
    reader(node.mParentIndex);
    reader(node.mChild1Index);
    reader(node.mChild2Index);
    reader(node.mHeight);
    reader(node.mId);

    return node;
}

#ifdef C2D_USE_CEREAL
template <typename IdType>
template <IsCerealArchive Archive>
void BVHNode<IdType>::serialize(Archive& archive)
{
    BitMaskType hittingBits = serializedHittingBits;
    archive(mBoundingBox, mCategoryBits, hittingBits, mParentIndex, mChild1Index, mChild2Index, mHeight, mId);
}
#endif

template <typename IdType>
bool BVHNode<IdType>::operator==(const BVHNode& other) const
{
    if (mBoundingBox != other.mBoundingBox)
        return false;
    if (mCategoryBits != other.mCategoryBits)
        return false;

    if (mParentIndex != other.mParentIndex)
        return false;
    if (mChild1Index != other.mChild1Index)
        return false;
    if (mChild2Index != other.mChild2Index)
        return false;

    if (mHeight != other.mHeight)
        return false;

    if (mId != other.mId)
        return false;

    return true;
}

} // namespace c2d
