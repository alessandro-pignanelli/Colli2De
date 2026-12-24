#pragma once

#include <colli2de/Constants.hpp>
#include <colli2de/Ray.hpp>
#include <colli2de/Vec2.hpp>
#include <colli2de/internal/data_structures/DynamicBVH.hpp>
#include <colli2de/internal/geometry/AABB.hpp>
#include <colli2de/internal/utils/Debug.hpp>
#include <colli2de/internal/utils/Methods.hpp>
#include <colli2de/internal/utils/Serialization.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <istream>
#include <limits>
#include <map>
#include <optional>
#include <ostream>
#include <set>
#include <tsl/robin_map.h>
#include <type_traits>
#include <utility>
#include <vector>

namespace c2d::detail
{

template <typename IdType>
using RaycastInfo = typename DynamicBVH<IdType>::RaycastInfo;
using BroadPhaseTreeHandle = std::size_t;


struct GridCell
{
    int32_t x;
    int32_t y;

    bool operator==(GridCell other) const
    {
        return x == other.x && y == other.y;
    }

    bool operator!=(GridCell other) const
    {
        return !(*this == other);
    }

    bool operator<(GridCell other) const
    {
        return (x < other.x) || (x == other.x && y < other.y);
    }

    bool operator>(GridCell other) const
    {
        return (x > other.x) || (x == other.x && y > other.y);
    }

    bool operator<=(GridCell other) const
    {
        return !(*this > other);
    }

    bool operator>=(GridCell other) const
    {
        return !(*this < other);
    }

#ifdef C2D_USE_CEREAL
    template <IsCerealArchive Archive>
    void serialize(Archive& archive)
    {
        archive(x, y);
    }
#endif
};

struct GridCellHash
{
    size_t operator()(GridCell cell) const
    {
        // Mixes both coordinates into every bit: the hash map uses the low bits to pick the bucket
        const uint64_t packed = (static_cast<uint64_t>(static_cast<uint32_t>(cell.x)) << 32) |
                                static_cast<uint64_t>(static_cast<uint32_t>(cell.y));
        const uint64_t mixed = packed * 0x9E3779B97F4A7C15ull;
        return static_cast<size_t>(mixed ^ (mixed >> 32));
    }
};

inline GridCell getCellFor(Vec2 position, int32_t cellSize)
{
    const int32_t posX = int32_t(position.x);
    const int32_t posY = int32_t(position.y);

    return {.x = int32_t(position.x) - (position.x >= 0 ? posX % cellSize : (posX % cellSize) + cellSize),
            .y = int32_t(position.y) - (position.y >= 0 ? posY % cellSize : (posY % cellSize) + cellSize)};
}

template <typename Callback>
void forEachCell(AABB boundingBox, int32_t cellSize, Callback&& callback)
{
    const GridCell startCell = getCellFor(boundingBox.min, cellSize);
    const GridCell endCell = getCellFor(boundingBox.max, cellSize);

    for (int32_t y = startCell.y; y <= endCell.y; y += cellSize)
        for (int32_t x = startCell.x; x <= endCell.x; x += cellSize)
            callback(GridCell{x, y});
}

// How a grid finds the closest box hit by a ray
enum class FirstHitPrecision
{
    // The closest hit along the whole ray
    Exact,
    // The closest hit among the proxies of the first cell crossed with any hit. Faster on dense grids, but a box of
    // that cell hit further along the ray hides any closer box of the following cells
    FirstCell,
};

// Handle of a proxy in the BVH of a cell it overlaps
struct CellHandle
{
    GridCell cell;
    NodeIndex handle;
    // The BVH of a cell keeps its index while it holds proxies, so it is stable while the proxy stays in the cell
    uint32_t bvhIndex;

    bool operator==(const CellHandle& other) const = default;
};

// Handles of a proxy in the BVH of each cell it overlaps, sorted by cell. Most proxies overlap very few cells, so a
// flat vector beats a node based map, and moving a proxy across cells reuses its storage instead of allocating.
class CellHandles
{
  public:
    using value_type = CellHandle;
    using const_iterator = std::vector<value_type>::const_iterator;

    void emplace(GridCell cell, NodeIndex handle, size_t bvhIndex)
    {
        mHandles.emplace(lowerBound(cell), CellHandle{cell, handle, static_cast<uint32_t>(bvhIndex)});
    }

    const_iterator find(GridCell cell) const
    {
        const auto it = lowerBound(cell);
        return it != mHandles.end() && it->cell == cell ? it : mHandles.end();
    }

    const CellHandle& at(GridCell cell) const
    {
        const auto it = find(cell);
        C2D_DEBUG_ASSERT(it != mHandles.end());
        return *it;
    }

    // Sets the BVH index of every cell again, as bvhIndexOf(cell)
    template <typename BvhIndexOf>
    void reassignBvhIndices(const BvhIndexOf& bvhIndexOf)
    {
        for (CellHandle& entry : mHandles)
            entry.bvhIndex = static_cast<uint32_t>(bvhIndexOf(entry.cell));
    }

    void erase(const_iterator it)
    {
        mHandles.erase(it);
    }

    void clear()
    {
        mHandles.clear();
    }

    size_t size() const
    {
        return mHandles.size();
    }

    const_iterator begin() const
    {
        return mHandles.begin();
    }

    const_iterator end() const
    {
        return mHandles.end();
    }

    bool operator==(const CellHandles& other) const = default;

  private:
    std::vector<value_type> mHandles;

    std::vector<value_type>::const_iterator lowerBound(GridCell cell) const
    {
        const auto isBefore = [](const value_type& entry, GridCell key) { return entry.cell < key; };
        return std::lower_bound(mHandles.begin(), mHandles.end(), cell, isBefore);
    }
};

template <typename IdType>
class BroadPhaseTree
{
  public:
    // The cell BVHs grow the box of each proxy by the fat margin: moves within it leave the BVHs untouched, at the
    // cost of looser queries
    BroadPhaseTree(int32_t cellSize = 120, float fatAABBMargin = 0.0f)
        : mCellSize(cellSize), mFatAABBMargin(fatAABBMargin)
    {
        mProxies.reserve(32);
    }

    float getFatAABBMargin() const
    {
        return mFatAABBMargin;
    }

    // Add a new proxy, returns handle for later moves/removal
    BroadPhaseTreeHandle addProxy(IdType entityId,
                                  AABB boundingBox,
                                  BitMaskType categoryBits = 1,
                                  BitMaskType maskBits = ~0ull);
    void removeProxy(BroadPhaseTreeHandle handle);
    void moveProxy(BroadPhaseTreeHandle handle, AABB boundingBox);

    // AABB queries
    template <typename Allocator>
    void query(AABB queryBoundingBox,
               std::vector<IdType, Allocator>& intersections,
               BitMaskType maskBits = ~0ull) const;
    // Callback signature: void(size_t queryIndex, std::vector<IdType>& hits)
    template <typename Callback>
    void batchQuery(const std::vector<std::pair<AABB, BitMaskType>>& queries, Callback&& callback) const;
    // Callback signature: void(IdType, IdType)
    template <typename Callback>
    void findAllCollisions(Callback&& callback) const;
    template <typename Callback>
    void findAllCollisions(const BroadPhaseTree<IdType>& other, Callback&& callback) const;
    // The same searches over the cell BVHs in [first, second) only, to split them among threads
    using CellRange = std::pair<size_t, size_t>;
    template <typename Callback>
    void findAllCollisions(CellRange cellRange, Callback&& callback) const;
    template <typename Callback>
    void findAllCollisions(const BroadPhaseTree<IdType>& other, CellRange cellRange, Callback&& callback) const;

    // Number of cell BVHs the cell ranges index, including the free ones
    size_t cellCount() const
    {
        return mBvhs.size();
    }

    // Raycast queries
    std::optional<RaycastInfo<IdType>> firstHitRaycast(
        Ray ray, BitMaskType maskBits = ~0ull, FirstHitPrecision precision = FirstHitPrecision::Exact) const;
    void piercingRaycast(Ray ray, std::set<RaycastInfo<IdType>>& hits, BitMaskType maskBits = ~0ull) const;
    std::optional<RaycastInfo<IdType>> firstHitRaycast(
        InfiniteRay ray, BitMaskType maskBits = ~0ull, FirstHitPrecision precision = FirstHitPrecision::Exact) const;
    void piercingRaycast(InfiniteRay ray, std::set<RaycastInfo<IdType>>& hits, BitMaskType maskBits = ~0ull) const;

    // Reports every proxy whose box is hit by the ray, as callback(id, boxEntryTime), walking the grid cells in ray
    // order. The callback returns the new max time of the ray: the walk stops at the first cell entered after it.
    // A proxy overlapping several cells can be reported once per cell. Returns the final max time.
    template <IsRay RayType, typename Callback>
    float raycast(RayType ray,
                  Callback&& callback,
                  BitMaskType maskBits = ~0ull,
                  float maxTime = std::numeric_limits<float>::max()) const;

    void serialize(std::ostream& out) const;
    static BroadPhaseTree deserialize(std::istream& in);

#ifdef C2D_USE_CEREAL
    template <IsCerealArchive Archive>
    void serialize(Archive& archive);
#endif

    // For debugging/statistics
    std::size_t size() const
    {
        return mProxies.size() - mProxiesFreeList.size();
    }

    void clear();

    bool operator==(const BroadPhaseTree& other) const;

    bool operator!=(const BroadPhaseTree& other) const
    {
        return !(*this == other);
    }

    // Optionally, support spatial partitioning (e.g. grid or region BVHs)
    // Each grid cell/region can have its own BVH
  private:
    bool isValidHandle(BroadPhaseTreeHandle handle) const;
    size_t getBVHIndexForCell(GridCell cell);

    // Walks the cells crossed by the segment in order, as onCell(cell, cellEntryPoint) -> whether to continue
    template <typename OnCell>
    void forEachCellOnSegment(Ray segment, OnCell&& onCell) const;
    // The part of the ray over the cells that have held proxies, the only ones worth walking, if it crosses them
    template <IsRay RayType>
    std::optional<Ray> walkedSegment(RayType ray) const;
    // The direction the hit times of a ray are measured along
    template <IsRay RayType>
    static Vec2 directionOf(RayType ray);
    void extendOccupiedCells(GridCell cell);
    // The margin is not part of the serialized grid, to keep its format: every cell BVH stores it. A grid that never
    // held a proxy has no BVH and gets the default margin back
    void restoreFatAABBMargin();
    // The BVH indices of the proxy cells are not part of the serialized grid: they are found from the regions
    void restoreCellBvhIndices();
    template <IsRay RayType>
    std::optional<RaycastInfo<IdType>> firstHitRaycastImpl(RayType ray,
                                                           BitMaskType maskBits,
                                                           FirstHitPrecision precision) const;
    template <IsRay RayType>
    void piercingRaycastImpl(RayType ray, std::set<RaycastInfo<IdType>>& hits, BitMaskType maskBits) const;

    struct Proxy
    {
        CellHandles mBvhHandles;
        IdType mEntityId;
        AABB mBoundingBox;
        BitMaskType mCategoryBits; // For collision filtering
        BitMaskType mMaskBits;     // For collision filtering

        void serialize(std::ostream& out) const;
        static Proxy deserialize(std::istream& in);

#ifdef C2D_USE_CEREAL
        template <IsCerealArchive Archive>
        void serialize(Archive& archive);
#endif

        bool operator==(const Proxy& other) const;

        bool operator!=(const Proxy& other) const
        {
            return !(*this == other);
        }
    };

    int32_t mCellSize;                                          // Size of each grid cell for spatial partitioning
    float mFatAABBMargin;                                       // Fat margin of every cell BVH
    std::vector<Proxy> mProxies;                                // Indexed by BroadPhaseTreeHandle
    std::vector<BroadPhaseTreeHandle> mProxiesFreeList;         // For fast recycling
    std::vector<std::pair<GridCell, DynamicBVH<IdType>>> mBvhs; // Each grid cell has its own BVH
    tsl::robin_map<GridCell, size_t, GridCellHash> mRegions;    // Maps grid cells to their BVH index
    std::vector<size_t> mBvhFreeList;                           // For fast recycling of BVH indices
    // Bounds of the cells that have held proxies since the grid was cleared, empty while min is past max
    GridCell mMinOccupiedCell{std::numeric_limits<int32_t>::max(), std::numeric_limits<int32_t>::max()};
    GridCell mMaxOccupiedCell{std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::min()};
};

template <typename IdType>
BroadPhaseTreeHandle BroadPhaseTree<IdType>::addProxy(IdType entityId,
                                                      AABB boundingBox,
                                                      BitMaskType categoryBits,
                                                      BitMaskType maskBits)
{
    BroadPhaseTreeHandle treeHandle;
    if (!mProxiesFreeList.empty())
    {
        treeHandle = mProxiesFreeList.back();
        mProxiesFreeList.pop_back();
    }
    else
    {
        treeHandle = static_cast<IdType>(mProxies.size());
        mProxies.emplace_back();
    }

    auto& proxy = mProxies[treeHandle];
    proxy.mEntityId = entityId;
    proxy.mBoundingBox = boundingBox;
    proxy.mCategoryBits = categoryBits;
    proxy.mMaskBits = maskBits;

    forEachCell(boundingBox,
                mCellSize,
                [&](GridCell cell)
                {
                    const size_t bvhIndex = getBVHIndexForCell(cell);
                    DynamicBVH<IdType>& bvh = mBvhs[bvhIndex].second;

                    // Proxy stores the BVH handle for each cell (region) it belongs to
                    const auto bvhHandle = bvh.addProxy(entityId, boundingBox, categoryBits, maskBits);
                    proxy.mBvhHandles.emplace(cell, bvhHandle, bvhIndex);
                });

    return treeHandle;
}

template <typename IdType>
void BroadPhaseTree<IdType>::removeProxy(BroadPhaseTreeHandle handle)
{
    C2D_DEBUG_ASSERT(isValidHandle(handle));

    Proxy& proxy = mProxies.at(handle);

    // Remove the proxy from all regions it belongs to
    for (const auto& [cell, bvhHandle, bvhIndex] : proxy.mBvhHandles)
    {
        auto& bvh = mBvhs[bvhIndex].second;
        bvh.removeProxy(bvhHandle);

        if (bvh.size() == 0)
        {
            mRegions.erase(cell);
            mBvhFreeList.push_back(bvhIndex);
        }
    }

    proxy.mBvhHandles.clear();
    mProxiesFreeList.push_back(handle);
}

template <typename IdType>
void BroadPhaseTree<IdType>::moveProxy(BroadPhaseTreeHandle handle, AABB boundingBox)
{
    C2D_DEBUG_ASSERT(isValidHandle(handle));
    Proxy& proxy = mProxies.at(handle);

    if (proxy.mBoundingBox.contains(boundingBox))
        return;

    const auto oldMinCell = getCellFor(proxy.mBoundingBox.min, mCellSize);
    const auto oldMaxCell = getCellFor(proxy.mBoundingBox.max, mCellSize);
    const auto newMinCell = getCellFor(boundingBox.min, mCellSize);
    const auto newMaxCell = getCellFor(boundingBox.max, mCellSize);

    proxy.mBoundingBox = boundingBox;

    const bool isSameCellRange = oldMinCell == newMinCell && oldMaxCell == newMaxCell;
    if (isSameCellRange)
    {
        for (const auto& [cell, bvhHandle, bvhIndex] : proxy.mBvhHandles)
            mBvhs[bvhIndex].second.moveProxy(bvhHandle, boundingBox);
        return;
    }

    const auto addToCell = [this, handle, boundingBox](GridCell cell)
    {
        // Region stores every proxy that belongs to it
        size_t bvhIndex = getBVHIndexForCell(cell);
        auto& bvh = mBvhs[bvhIndex].second;

        // Proxy stores the BVH handle for each cell (region) it belongs to
        auto& proxy = mProxies.at(handle);
        const auto bvhHandle = bvh.addProxy(proxy.mEntityId, boundingBox, proxy.mCategoryBits, proxy.mMaskBits);
        proxy.mBvhHandles.emplace(cell, bvhHandle, bvhIndex);
    };
    const auto removeFromCell = [this, handle](GridCell cell)
    {
        // Destroy the proxy from the BVH in that region and remove the bvh handle
        auto& proxy = mProxies.at(handle);
        const auto bvhHandleInRegion = proxy.mBvhHandles.find(cell);
        C2D_DEBUG_ASSERT(bvhHandleInRegion != proxy.mBvhHandles.end());
        const size_t bvhIndex = bvhHandleInRegion->bvhIndex;
        auto& bvh = mBvhs[bvhIndex].second;
        bvh.removeProxy(bvhHandleInRegion->handle);
        proxy.mBvhHandles.erase(bvhHandleInRegion);

        if (bvh.size() == 0)
        {
            mRegions.erase(cell);
            mBvhFreeList.push_back(bvhIndex);
        }
    };
    const auto moveSameCell = [this, handle, boundingBox](GridCell cell)
    {
        // If the proxy is still in the same cell, just update the BVH
        const auto& cellHandle = mProxies.at(handle).mBvhHandles.at(cell);
        mBvhs[cellHandle.bvhIndex].second.moveProxy(cellHandle.handle, boundingBox);
    };

    const int32_t minX = std::min(oldMinCell.x, newMinCell.x);
    const int32_t minY = std::min(oldMinCell.y, newMinCell.y);
    const int32_t maxX = std::max(oldMaxCell.x, newMaxCell.x);
    const int32_t maxY = std::max(oldMaxCell.y, newMaxCell.y);

    for (int32_t x = minX; x <= maxX; x += mCellSize)
        for (int32_t y = minY; y <= maxY; y += mCellSize)
        {
            const GridCell cell{x, y};
            const bool isNotInOld = (x < oldMinCell.x || x > oldMaxCell.x || y < oldMinCell.y || y > oldMaxCell.y);
            const bool isNotInNew = (x < newMinCell.x || x > newMaxCell.x || y < newMinCell.y || y > newMaxCell.y);

            // The corners of the union of both ranges can be in neither of them
            if (isNotInOld && isNotInNew)
                continue;
            if (isNotInOld)
                addToCell(cell);
            else if (isNotInNew)
                removeFromCell(cell);
            else
                moveSameCell(cell);
        }
}

// AABB queries
template <typename IdType>
template <typename Allocator>
void BroadPhaseTree<IdType>::query(AABB queryBoundingBox,
                                   std::vector<IdType, Allocator>& intersections,
                                   BitMaskType maskBits) const
{
    forEachCell(queryBoundingBox,
                mCellSize,
                [&](GridCell cell)
                {
                    const auto regionIt = mRegions.find(cell);
                    if (regionIt == mRegions.end())
                        return; // No region here

                    const auto& bvh = mBvhs[regionIt->second].second;
                    bvh.query(queryBoundingBox, intersections, maskBits);
                });
}

template <typename IdType>
template <typename Callback>
void BroadPhaseTree<IdType>::batchQuery(const std::vector<std::pair<AABB, BitMaskType>>& queries,
                                        Callback&& callback) const
{
    for (size_t i = 0; i < queries.size(); ++i)
    {
        std::vector<IdType> hits;
        query(queries[i].first, hits, queries[i].second);
        if (!hits.empty())
            callback(i, hits);
    }
}

template <typename IdType>
template <typename Callback>
void BroadPhaseTree<IdType>::findAllCollisions(Callback&& callback) const
{
    findAllCollisions(CellRange{0, mBvhs.size()}, callback);
}

template <typename IdType>
template <typename Callback>
void BroadPhaseTree<IdType>::findAllCollisions(const BroadPhaseTree<IdType>& other, Callback&& callback) const
{
    findAllCollisions(other, CellRange{0, mBvhs.size()}, callback);
}

template <typename IdType>
template <typename Callback>
void BroadPhaseTree<IdType>::findAllCollisions(CellRange cellRange, Callback&& callback) const
{
    for (size_t i = cellRange.first; i < cellRange.second; i++)
    {
        const auto& bvh = mBvhs[i].second;
        bvh.findAllCollisions(callback);
    }
}

template <typename IdType>
template <typename Callback>
void BroadPhaseTree<IdType>::findAllCollisions(const BroadPhaseTree<IdType>& other,
                                               CellRange cellRange,
                                               Callback&& callback) const
{
    for (size_t i = cellRange.first; i < cellRange.second; ++i)
    {
        const auto& cell = mBvhs[i].first;
        const auto& bvh = mBvhs[i].second;

        // No region in the other tree
        const auto otherIt = other.mRegions.find(cell);
        if (otherIt == other.mRegions.end())
            continue;

        const auto& otherBvh = other.mBvhs[otherIt->second].second;
        bvh.findAllCollisions(otherBvh, callback);
    }
}

// Raycast queries
template <typename IdType>
template <typename OnCell>
void BroadPhaseTree<IdType>::forEachCellOnSegment(Ray segment, OnCell&& onCell) const
{
    const auto direction = segment.end - segment.start;
    const int32_t directionX = (direction.x > 0 ? mCellSize : -mCellSize);
    const int32_t directionY = (direction.y > 0 ? mCellSize : -mCellSize);

    const bool isParallelX = std::abs(direction.y) < 1e-6f;
    const bool isParallelY = std::abs(direction.x) < 1e-6f;

    const GridCell lastCell = getCellFor(segment.end, mCellSize);
    auto currentCell = getCellFor(segment.start, mCellSize);
    auto currentPoint = segment.start;

    while (currentCell.x * directionX <= lastCell.x * directionX &&
           currentCell.y * directionY <= lastCell.y * directionY)
    {
        if (!onCell(currentCell, currentPoint))
            return;

        // The ray leaves the cell through its right/top edge when moving forward, through its left/bottom otherwise
        const auto exitX = static_cast<float>(directionX > 0 ? currentCell.x + mCellSize : currentCell.x);
        const auto exitY = static_cast<float>(directionY > 0 ? currentCell.y + mCellSize : currentCell.y);

        if (isParallelX)
        {
            currentPoint.x = exitX;
            currentCell.x += directionX;
            continue;
        }
        if (isParallelY)
        {
            currentPoint.y = exitY;
            currentCell.y += directionY;
            continue;
        }

        // Fraction of the segment needed to reach the next vertical and horizontal grid lines
        const float timeX = (exitX - currentPoint.x) / direction.x;
        const float timeY = (exitY - currentPoint.y) / direction.y;

        if (timeX < timeY)
        {
            currentPoint.x = exitX;
            currentPoint.y += direction.y * timeX;
            currentCell.x += directionX;
        }
        else
        {
            currentPoint.y = exitY;
            currentPoint.x += direction.x * timeY;
            currentCell.y += directionY;
        }
    }
}

template <typename IdType>
template <IsRay RayType>
Vec2 BroadPhaseTree<IdType>::directionOf(RayType ray)
{
    if constexpr (std::is_same_v<RayType, Ray>)
        return ray.end - ray.start;
    else
        return ray.direction;
}

template <typename IdType>
template <IsRay RayType>
std::optional<Ray> BroadPhaseTree<IdType>::walkedSegment(RayType ray) const
{
    if (mMinOccupiedCell.x > mMaxOccupiedCell.x)
        return std::nullopt;

    const auto cellSize = static_cast<float>(mCellSize);
    const AABB occupied{Vec2{static_cast<float>(mMinOccupiedCell.x), static_cast<float>(mMinOccupiedCell.y)},
                        Vec2{static_cast<float>(mMaxOccupiedCell.x) + cellSize,
                             static_cast<float>(mMaxOccupiedCell.y) + cellSize}};
    float entryTime;
    float exitTime;
    if (!PrecomputedRay(ray).intersects(occupied, entryTime, exitTime))
        return std::nullopt;

    const Vec2 direction = directionOf(ray);
    return Ray{ray.start + direction * entryTime, ray.start + direction * exitTime};
}

template <typename IdType>
void BroadPhaseTree<IdType>::restoreFatAABBMargin()
{
    if (!mBvhs.empty())
        mFatAABBMargin = mBvhs.front().second.getFatAABBMargin();
}

template <typename IdType>
void BroadPhaseTree<IdType>::restoreCellBvhIndices()
{
    for (Proxy& proxy : mProxies)
        proxy.mBvhHandles.reassignBvhIndices([this](GridCell cell) { return mRegions.at(cell); });
}

template <typename IdType>
void BroadPhaseTree<IdType>::extendOccupiedCells(GridCell cell)
{
    mMinOccupiedCell = {std::min(mMinOccupiedCell.x, cell.x), std::min(mMinOccupiedCell.y, cell.y)};
    mMaxOccupiedCell = {std::max(mMaxOccupiedCell.x, cell.x), std::max(mMaxOccupiedCell.y, cell.y)};
}

template <typename IdType>
template <IsRay RayType>
std::optional<RaycastInfo<IdType>> BroadPhaseTree<IdType>::firstHitRaycastImpl(RayType ray,
                                                                               BitMaskType maskBits,
                                                                               FirstHitPrecision precision) const
{
    std::optional<RaycastInfo<IdType>> firstHit;
    const auto segment = walkedSegment(ray);
    if (!segment)
        return firstHit;

    const Vec2 direction = directionOf(ray);
    const float inverseLengthSqr = 1.0f / direction.lengthSqr();
    forEachCellOnSegment(*segment,
                         [&](GridCell cell, Vec2 cellEntryPoint)
                         {
                             // Boxes first hit in this cell or later ones are hit after the cell entry
                             const float cellEntryTime = (cellEntryPoint - ray.start).dot(direction) * inverseLengthSqr;
                             if (firstHit && cellEntryTime > firstHit->entryTime)
                                 return false;
                             const auto regionIt = mRegions.find(cell);
                             if (regionIt == mRegions.end())
                                 return true;

                             // Only a box entered before the best hit so far can replace it
                             const float maxTime = firstHit ? firstHit->entryTime : std::numeric_limits<float>::max();
                             const auto& bvh = mBvhs[regionIt->second].second;
                             if (auto cellHit = bvh.firstHitRaycast(ray, maskBits, maxTime))
                                 firstHit = cellHit;
                             return precision == FirstHitPrecision::Exact || !firstHit;
                         });
    return firstHit;
}

template <typename IdType>
std::optional<RaycastInfo<IdType>> BroadPhaseTree<IdType>::firstHitRaycast(Ray ray,
                                                                           BitMaskType maskBits,
                                                                           FirstHitPrecision precision) const
{
    return firstHitRaycastImpl(ray, maskBits, precision);
}

template <typename IdType>
std::optional<RaycastInfo<IdType>> BroadPhaseTree<IdType>::firstHitRaycast(InfiniteRay ray,
                                                                           BitMaskType maskBits,
                                                                           FirstHitPrecision precision) const
{
    return firstHitRaycastImpl(ray, maskBits, precision);
}

template <typename IdType>
template <IsRay RayType>
void BroadPhaseTree<IdType>::piercingRaycastImpl(RayType ray,
                                                 std::set<RaycastInfo<IdType>>& hits,
                                                 BitMaskType maskBits) const
{
    const auto segment = walkedSegment(ray);
    if (!segment)
        return;

    forEachCellOnSegment(*segment,
                         [&](GridCell cell, Vec2)
                         {
                             if (const auto regionIt = mRegions.find(cell); regionIt != mRegions.end())
                                 mBvhs[regionIt->second].second.piercingRaycast(ray, hits, maskBits);
                             return true;
                         });
}

template <typename IdType>
void BroadPhaseTree<IdType>::piercingRaycast(Ray ray, std::set<RaycastInfo<IdType>>& hits, BitMaskType maskBits) const
{
    piercingRaycastImpl(ray, hits, maskBits);
}

template <typename IdType>
void BroadPhaseTree<IdType>::piercingRaycast(InfiniteRay ray,
                                             std::set<RaycastInfo<IdType>>& hits,
                                             BitMaskType maskBits) const
{
    piercingRaycastImpl(ray, hits, maskBits);
}

template <typename IdType>
template <IsRay RayType, typename Callback>
float BroadPhaseTree<IdType>::raycast(RayType ray, Callback&& callback, BitMaskType maskBits, float maxTime) const
{
    const auto segment = walkedSegment(ray);
    if (!segment)
        return maxTime;

    const Vec2 direction = directionOf(ray);
    const float inverseLengthSqr = 1.0f / direction.lengthSqr();
    forEachCellOnSegment(*segment,
                         [&](GridCell cell, Vec2 cellEntryPoint)
                         {
                             if ((cellEntryPoint - ray.start).dot(direction) * inverseLengthSqr > maxTime)
                                 return false;
                             if (const auto regionIt = mRegions.find(cell); regionIt != mRegions.end())
                                 maxTime = mBvhs[regionIt->second].second.raycast(ray, callback, maskBits, maxTime);
                             return true;
                         });
    return maxTime;
}

template <typename IdType>
void BroadPhaseTree<IdType>::serialize(std::ostream& out) const
{
    Writer writer(out);

    writer(mCellSize);

    // Write proxies
    size_t proxiesSize = mProxies.size();
    writer(proxiesSize);

    for (const Proxy& proxy : mProxies)
        proxy.serialize(out);

    // Write regions, ordered by cell so equal trees always produce the same bytes
    const std::map<GridCell, size_t> orderedRegions(mRegions.begin(), mRegions.end());
    size_t regionsSize = orderedRegions.size();
    writer(regionsSize);
    for (const auto& [cell, bvhIndex] : orderedRegions)
    {
        writer(cell.x);
        writer(cell.y);
        writer(bvhIndex);
    }

    // Write BVHs
    size_t bvhsSize = mBvhs.size();
    writer(bvhsSize);
    for (const auto& [cell, bvh] : mBvhs)
    {
        writer(cell.x);
        writer(cell.y);
        bvh.serialize(out);
    }

    // Write proxies free list
    size_t proxiesFreeListSize = mProxiesFreeList.size();
    writer(proxiesFreeListSize);
    for (const BroadPhaseTreeHandle& handle : mProxiesFreeList)
        writer(handle);

    // Write BVH free list
    size_t bvhFreeListSize = mBvhFreeList.size();
    writer(bvhFreeListSize);
    for (const size_t index : mBvhFreeList)
        writer(index);
}

template <typename IdType>
BroadPhaseTree<IdType> BroadPhaseTree<IdType>::deserialize(std::istream& in)
{
    Reader reader(in);

    int32_t cellSize;
    reader(cellSize);

    BroadPhaseTree<IdType> tree(cellSize);

    // Read proxies
    size_t proxiesSize;
    reader(proxiesSize);

    tree.mProxies.reserve(proxiesSize);
    for (size_t i = 0; i < proxiesSize; ++i)
        tree.mProxies.push_back(Proxy::deserialize(in));

    // Read regions
    size_t regionsSize;
    reader(regionsSize);

    for (size_t i = 0; i < regionsSize; ++i)
    {
        GridCell cell;
        reader(cell.x);
        reader(cell.y);

        size_t bvhIndex;
        reader(bvhIndex);

        tree.mRegions.emplace(cell, bvhIndex);
        tree.extendOccupiedCells(cell);
    }
    tree.restoreCellBvhIndices();

    // Read BVHs
    size_t bvhsSize;
    reader(bvhsSize);

    tree.mBvhs.reserve(bvhsSize);
    for (size_t i = 0; i < bvhsSize; ++i)
    {
        GridCell cell;
        reader(cell.x);
        reader(cell.y);

        DynamicBVH<IdType> bvh = DynamicBVH<IdType>::deserialize(in);
        tree.mBvhs.emplace_back(cell, std::move(bvh));
    }
    tree.restoreFatAABBMargin();

    // Read proxies free list
    size_t proxiesFreeListSize;
    reader(proxiesFreeListSize);

    tree.mProxiesFreeList.reserve(proxiesFreeListSize);
    for (size_t i = 0; i < proxiesFreeListSize; ++i)
    {
        BroadPhaseTreeHandle handle;
        reader(handle);
        tree.mProxiesFreeList.push_back(handle);
    }

    // Read BVH free list
    size_t bvhFreeListSize;
    reader(bvhFreeListSize);

    tree.mBvhFreeList.reserve(bvhFreeListSize);
    for (size_t i = 0; i < bvhFreeListSize; ++i)
    {
        size_t index;
        reader(index);
        tree.mBvhFreeList.push_back(index);
    }

    return tree;
}

#ifdef C2D_USE_CEREAL
template <typename IdType>
template <IsCerealArchive Archive>
void BroadPhaseTree<IdType>::serialize(Archive& archive)
{
    archive(mCellSize);
    archive(mProxies);
    archive(mProxiesFreeList);
    // Archived as an ordered map, which cereal supports and keeps the archives deterministic
    std::map<GridCell, size_t> orderedRegions(mRegions.begin(), mRegions.end());
    archive(orderedRegions);
    mRegions = decltype(mRegions)(orderedRegions.begin(), orderedRegions.end());
    for (const auto& [cell, bvhIndex] : orderedRegions)
        extendOccupiedCells(cell);
    restoreCellBvhIndices();
    archive(mBvhs);
    restoreFatAABBMargin();
    archive(mBvhFreeList);
}
#endif

template <typename IdType>
void BroadPhaseTree<IdType>::Proxy::serialize(std::ostream& out) const
{
    Writer writer(out);

    writer(mEntityId);
    writer(mBoundingBox.min.x);
    writer(mBoundingBox.min.y);
    writer(mBoundingBox.max.x);
    writer(mBoundingBox.max.y);
    writer(mCategoryBits);
    writer(mMaskBits);

    // Write bvhHandles size
    size_t bvhHandlesSize = mBvhHandles.size();
    writer(bvhHandlesSize);

    // Write bvhHandles
    for (const auto& [cell, nodeIndex, bvhIndex] : mBvhHandles)
    {
        writer(cell.x);
        writer(cell.y);
        writer(nodeIndex);
    }
}

template <typename IdType>
typename BroadPhaseTree<IdType>::Proxy BroadPhaseTree<IdType>::Proxy::deserialize(std::istream& in)
{
    Reader reader(in);

    Proxy proxy;
    reader(proxy.mEntityId);
    reader(proxy.mBoundingBox.min.x);
    reader(proxy.mBoundingBox.min.y);
    reader(proxy.mBoundingBox.max.x);
    reader(proxy.mBoundingBox.max.y);
    reader(proxy.mCategoryBits);
    reader(proxy.mMaskBits);

    // Read bvhHandles
    size_t bvhHandlesSize;
    reader(bvhHandlesSize);

    for (size_t i = 0; i < bvhHandlesSize; ++i)
    {
        GridCell cell;
        reader(cell.x);
        reader(cell.y);

        NodeIndex nodeIndex;
        reader(nodeIndex);

        // The BVH indices are known once the regions are read
        proxy.mBvhHandles.emplace(cell, nodeIndex, 0);
    }

    return proxy;
}

#ifdef C2D_USE_CEREAL
template <typename IdType>
template <IsCerealArchive Archive>
void BroadPhaseTree<IdType>::Proxy::serialize(Archive& archive)
{
    // Archived as an ordered map, which cereal supports
    std::map<GridCell, NodeIndex> bvhHandles;
    for (const auto& [cell, handle, bvhIndex] : mBvhHandles)
        bvhHandles.emplace(cell, handle);
    archive(mEntityId, mBoundingBox, mCategoryBits, mMaskBits, bvhHandles);
    // The BVH indices are known once the regions are archived
    mBvhHandles.clear();
    for (const auto& [cell, handle] : bvhHandles)
        mBvhHandles.emplace(cell, handle, 0);
}
#endif

template <typename IdType>
bool BroadPhaseTree<IdType>::isValidHandle(BroadPhaseTreeHandle handle) const
{
    return static_cast<size_t>(handle) < mProxies.size();
}

template <typename IdType>
size_t BroadPhaseTree<IdType>::getBVHIndexForCell(GridCell cell)
{
    const auto it = mRegions.find(cell);
    if (it != mRegions.end())
        return it->second;

    // If the cell does not exist, create a new BVH for it
    if (!mBvhFreeList.empty())
    {
        size_t bvhIndex = mBvhFreeList.back();
        mBvhFreeList.pop_back();
        mRegions.emplace(cell, bvhIndex);
        mBvhs[bvhIndex].first = cell;
        extendOccupiedCells(cell);
        return bvhIndex;
    }
    else
    {
        size_t newBvhIndex = mBvhs.size();
        mBvhs.emplace_back(cell, DynamicBVH<IdType>(mFatAABBMargin));
        mRegions.emplace(cell, newBvhIndex);
        extendOccupiedCells(cell);
        return newBvhIndex;
    }
}

template <typename IdType>
void BroadPhaseTree<IdType>::clear()
{
    mProxies.clear();
    mProxies.reserve(32);
    mProxiesFreeList.clear();
    mRegions.clear();
    mBvhs.clear();
    mBvhFreeList.clear();
    mMinOccupiedCell = {std::numeric_limits<int32_t>::max(), std::numeric_limits<int32_t>::max()};
    mMaxOccupiedCell = {std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::min()};
}

template <typename IdType>
bool BroadPhaseTree<IdType>::operator==(const BroadPhaseTree& other) const
{
    if (mCellSize != other.mCellSize)
        return false;
    if (mProxies != other.mProxies)
        return false;
    if (mProxiesFreeList != other.mProxiesFreeList)
        return false;
    if (mRegions != other.mRegions)
        return false;
    if (mBvhs != other.mBvhs)
        return false;
    if (mBvhFreeList != other.mBvhFreeList)
        return false;

    return true;
}

template <typename IdType>
bool BroadPhaseTree<IdType>::Proxy::operator==(const Proxy& other) const
{
    if (mBvhHandles != other.mBvhHandles)
        return false;
    if (mEntityId != other.mEntityId)
        return false;
    if (mBoundingBox != other.mBoundingBox)
        return false;
    if (mCategoryBits != other.mCategoryBits)
        return false;
    if (mMaskBits != other.mMaskBits)
        return false;

    return true;
}

} // namespace c2d::detail
