#pragma once

#include <colli2de/Collision.hpp>
#include <colli2de/Constants.hpp>
#include <colli2de/Manifold.hpp>
#include <colli2de/Ray.hpp>
#include <colli2de/Raycast.hpp>
#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>
#include <colli2de/Vec2.hpp>
#include <colli2de/internal/data_structures/BroadPhaseTree.hpp>
#include <colli2de/internal/geometry/AABB.hpp>
#include <colli2de/internal/geometry/ShapesUtils.hpp>
#include <colli2de/internal/utils/Debug.hpp>
#include <colli2de/internal/utils/Methods.hpp>
#include <colli2de/internal/utils/RadixSort.hpp>
#include <colli2de/internal/utils/Serialization.hpp>

#include <tsl/robin_map.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <istream>
#include <limits>
#include <memory_resource>
#include <optional>
#include <ostream>
#include <set>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace c2d
{

using ShapeId = uint32_t;

constexpr uint8_t bodyTypesCount = 3;
enum class BodyType : uint8_t
{
    Static = 0,
    Dynamic,
    Bullet,
};

enum class PartitioningMethod
{
    None = 0,
    Grid,
};

template <typename EntityId, PartitioningMethod Method = PartitioningMethod::None>
class Registry
{
  public:
    struct EntityCollision
    {
        EntityId entityA;
        EntityId entityB;
        ShapeId shapeA;
        ShapeId shapeB;
        Manifold manifold;
    };

    struct ShapeOverlap
    {
        EntityId entity;
        ShapeId shape;
        Manifold manifold; // From the queried shape to the overlapped one
    };

    Registry() = default;

    Registry(uint32_t cellSize) requires(Method == PartitioningMethod::Grid)
        : mTrees{detail::BroadPhaseTree<ShapeId>(cellSize),
                 detail::BroadPhaseTree<ShapeId>(cellSize),
                 detail::BroadPhaseTree<ShapeId>(cellSize)}
    {
    }

    void createEntity(EntityId id, BodyType type, const Transform& transform = Transform{});
    void removeEntity(EntityId id);

    template <IsShape Shape>
    ShapeId addShape(EntityId entityId, const Shape& shape, uint64_t categoryBits = 1, uint64_t maskBits = ~0ull);
    void removeShape(ShapeId shapeId);
    void setShapeActive(ShapeId shapeId, bool isActive = true);

    void teleportEntity(EntityId id, const Transform& transform);
    void teleportEntity(EntityId id, Translation translation);
    void moveEntity(EntityId id, const Transform& delta);
    void moveEntity(EntityId id, Translation deltaTranslation);
    Transform getEntityTransform(EntityId id) const;

    std::vector<EntityCollision> getCollidingPairs();
    std::vector<EntityCollision> getCollisions(EntityId id) const;
    bool areColliding(EntityId a, EntityId b) const;

    // Shapes overlapping the given one, which is not added to the registry, among those whose category bits match the
    // mask. Bullets are tested along their last motion, as when finding colliding pairs
    template <IsShape Shape>
    std::vector<ShapeOverlap> overlapShape(const Shape& shape,
                                           const Transform& transform,
                                           BitMaskType maskBits = ~0ull) const;

    std::optional<RaycastHit<std::pair<EntityId, ShapeId>>> firstHitRayCast(Ray ray,
                                                                            BitMaskType maskBits = ~0ull) const;
    std::optional<RaycastHit<std::pair<EntityId, ShapeId>>> firstHitRayCast(InfiniteRay ray,
                                                                            BitMaskType maskBits = ~0ull) const;
    std::set<RaycastHit<std::pair<EntityId, ShapeId>>> rayCast(Ray ray, BitMaskType maskBits = ~0ull) const;
    std::set<RaycastHit<std::pair<EntityId, ShapeId>>> rayCast(InfiniteRay ray, BitMaskType maskBits = ~0ull) const;

    size_t size() const;
    void clear();

    // Most threads getCollidingPairs runs on, the calling one included, once the world holds enough shapes for threads
    // to pay off. With 1, every query runs on the calling thread
    void setMaxThreadCount(size_t threadCount);
    size_t getMaxThreadCount() const;

    void serialize(std::ostream& out) const;
    static Registry deserialize(std::istream& in);

#ifdef C2D_USE_CEREAL
    template <detail::IsCerealArchive Archive>
    void save(Archive& archive) const;

    template <detail::IsCerealArchive Archive>
    void load(Archive& archive);
#endif

    // Used for testing equality
    bool operator==(const Registry& other) const;

    bool operator!=(const Registry& other) const
    {
        return !(*this == other);
    }

  private:
    template <IsShape Shape>
    std::optional<Manifold> narrowPhaseOverlap(const Shape& shape, const Transform& transform, ShapeId shapeId) const;

    template <IsRay RayType>
    std::optional<std::pair<float, float>> narrowPhaseRaycast(ShapeId shapeId, RayType ray) const;
    template <IsRay RayType>
    std::optional<RaycastHit<std::pair<EntityId, ShapeId>>> firstHitRayCastImpl(RayType ray,
                                                                                BitMaskType maskBits) const;
    template <IsRay RayType>
    std::set<RaycastHit<std::pair<EntityId, ShapeId>>> rayCastImpl(RayType ray, BitMaskType maskBits) const;

    struct ShapeInstance
    {
        ShapeVariant mShape;
        detail::AABB mBoundingBox;
        std::pair<uint8_t, uint8_t> mMoveFncIndices;
        uint8_t mTranslateFncIndex;
        bool mIsActive = true;
        // Copies of the owner entity state, so that the narrow phase reads a single record per shape. The previous
        // transform is only kept up to date for bullets
        BodyType mEntityType = BodyType::Static;
        Transform mEntityTransform{};
        Transform mEntityPreviousTransform{};
        BitMaskType mCategoryBits = {1};
        BitMaskType mMaskBits = {~0ull};

        void serialize(std::ostream& out) const;
        static ShapeInstance deserialize(std::istream& in);

#ifdef C2D_USE_CEREAL
        template <detail::IsCerealArchive Archive>
        void serialize(Archive& archive);
#endif

        bool operator==(const ShapeInstance& other) const;

        bool operator!=(const ShapeInstance& other) const
        {
            return !(*this == other);
        }
    };

    struct EntityInfo
    {
        std::vector<ShapeId> mShapeIds;
        Transform mTransform;
        BodyType mType;

        void serialize(std::ostream& out) const;
        static EntityInfo deserialize(std::istream& in);

#ifdef C2D_USE_CEREAL
        template <detail::IsCerealArchive Archive>
        void serialize(Archive& archive);
#endif

        bool operator==(const EntityInfo& other) const;

        bool operator!=(const EntityInfo& other) const
        {
            return !(*this == other);
        }
    };

    tsl::robin_map<EntityId, EntityInfo> mEntities;
    std::vector<EntityId> mShapeEntity;
    std::vector<ShapeInstance> mShapes;
    std::vector<detail::BroadPhaseTreeHandle> mShapeTreeHandles;
    std::vector<ShapeId> mFreeShapeIds;

    using TreeType = std::conditional_t<Method == PartitioningMethod::Grid,
                                        detail::BroadPhaseTree<ShapeId>,
                                        detail::DynamicBVH<ShapeId>>;
    TreeType mTrees[3]; // 0: Static, 1: Dynamic, 2: Bullet

    tsl::robin_map<EntityId, Transform> mBulletPreviousTransforms;
    static constexpr uint32_t initialCollisionsCapacity = 1024;
    uint32_t mPreviousAllCollisionsCount = initialCollisionsCapacity;
    size_t mMaxThreadCount = std::max(1u, std::thread::hardware_concurrency());

    constexpr inline TreeType& treeFor(BodyType type)
    {
        return mTrees[static_cast<size_t>(type)];
    }

    constexpr inline const TreeType& treeFor(BodyType type) const
    {
        return mTrees[static_cast<size_t>(type)];
    }

    // Pairs ahead of the one tested whose shapes are fetched from memory in the meantime
    static constexpr size_t shapePrefetchDistance = 8;
    static constexpr size_t cacheLineSize = 64;

    void prefetchShapes(std::pair<ShapeId, ShapeId> pair) const
    {
        const auto prefetchShape = [](const ShapeInstance& shape)
        {
            const auto* bytes = reinterpret_cast<const char*>(&shape);
            for (size_t offset = 0; offset < sizeof(ShapeInstance); offset += cacheLineSize)
                detail::prefetchForRead(bytes + offset);
            detail::prefetchForRead(bytes + sizeof(ShapeInstance) - 1);
        };
        prefetchShape(mShapes[pair.first]);
        prefetchShape(mShapes[pair.second]);
    }

    void narrowPhaseCollision(ShapeId shapeAId,
                              ShapeId shapeBId,
                              std::vector<EntityCollision>& outCollisionsInfo) const;
    // The copies of the entity state in the shapes are not serialized
    void restoreShapeEntityStates();

    // Either shape accepts the category of the other
    static bool canCollide(const ShapeInstance& shapeA, const ShapeInstance& shapeB)
    {
        return (shapeA.mMaskBits & shapeB.mCategoryBits) != 0 || (shapeB.mMaskBits & shapeA.mCategoryBits) != 0;
    }

    template <typename Allocator>
    void narrowPhaseCollisions(ShapeId shapeQueried,
                               std::vector<ShapeId, Allocator>& collisions,
                               std::vector<EntityCollision>& outCollisionsInfo) const;
    using PairRange = std::pair<size_t, size_t>;
    template <typename Allocator>
    void narrowPhaseCollisions(const std::vector<std::pair<ShapeId, ShapeId>, Allocator>& collisions,
                               PairRange range,
                               std::vector<EntityCollision>& outCollisionsInfo) const;
    // Tests the pairs in the range of the concatenation of the sorted pair lists
    template <typename PairLists>
    void narrowPhaseCollisions(const PairLists& pairLists,
                               PairRange range,
                               std::vector<EntityCollision>& outCollisionsInfo) const;
    // Splits the pairs among threads, then joins their collisions in the order a single thread finds them
    template <typename PairLists>
    void parallelNarrowPhaseCollisions(const PairLists& pairLists,
                                       size_t threadCount,
                                       std::vector<EntityCollision>& outCollisionsInfo) const;
    template <typename PairLists>
    static size_t totalPairCount(const PairLists& pairLists);

    // Below this many shapes, starting threads costs more than they save
    static constexpr size_t minShapeCountForThreads = 9'000;

    using PairList = std::vector<std::pair<ShapeId, ShapeId>>;
    using BodyTypePair = std::pair<BodyType, BodyType>;
    static constexpr std::array<BodyTypePair, 5> candidatePairSearches{{
        {BodyType::Dynamic, BodyType::Static},
        {BodyType::Dynamic, BodyType::Dynamic},
        {BodyType::Bullet, BodyType::Static},
        {BodyType::Bullet, BodyType::Dynamic},
        {BodyType::Bullet, BodyType::Bullet},
    }};
    static constexpr size_t gridCellPartsPerSearch = 4;

    // Splits every search among threads by grid cells, then sorts the pairs each search found
    std::array<PairList, candidatePairSearches.size()> findGridCandidatePairsInParallel(size_t threadCount) const
        requires(Method == PartitioningMethod::Grid);
    void findGridCandidatePairs(BodyTypePair search, PairRange cellRange, PairList& outPairs) const
        requires(Method == PartitioningMethod::Grid);
    template <typename Task>
    static void runTasksInParallel(size_t taskCount, size_t threadCount, const Task& task);

    template <IsShape Shape>
    static void moveDynamicShape(ShapeInstance& shapeInstance,
                                 Transform newTransform,
                                 TreeType& tree,
                                 detail::BroadPhaseTreeHandle treeHandle)
    {
        const auto& concreteShape = std::get<Shape>(shapeInstance.mShape);
        shapeInstance.mBoundingBox = detail::computeAABB(concreteShape, newTransform);
        tree.moveProxy(treeHandle, shapeInstance.mBoundingBox);
    }

    // Box around every pose of a bullet shape along its motion: turning can sweep the shape out of the boxes of the
    // start and end poses
    template <IsShape Shape>
    static detail::AABB bulletMotionBox(const Shape& shape, Transform start, Transform end, detail::AABB endBox)
    {
        const detail::AABB endsBox = detail::AABB::combine(detail::computeAABB(shape, start), endBox);
        if (start.rotation.angleRadians == end.rotation.angleRadians)
            return endsBox;

        const detail::SweptDisc disc = detail::sweptBoundingDisc(shape, start, end);
        if (!std::isfinite(disc.radius))
            return endsBox;
        const Vec2 halfSize{disc.radius, disc.radius};
        const detail::AABB discBox =
            detail::AABB::combine(detail::AABB::fromCenter(disc.start, halfSize),
                                  detail::AABB::fromCenter(disc.start + disc.displacement, halfSize));
        return detail::AABB::combine(endsBox, discBox);
    }

    template <IsShape Shape>
    static void moveBulletShape(ShapeInstance& shapeInstance,
                                Transform newTransform,
                                TreeType& tree,
                                detail::BroadPhaseTreeHandle treeHandle)
    {
        const auto& concreteShape = std::get<Shape>(shapeInstance.mShape);
        shapeInstance.mBoundingBox = detail::computeAABB(concreteShape, newTransform);
        tree.moveProxy(
            treeHandle,
            bulletMotionBox(concreteShape, shapeInstance.mEntityTransform, newTransform, shapeInstance.mBoundingBox));
    }

    static void translateDynamicShape(ShapeInstance& shapeInstance,
                                      Translation translation,
                                      TreeType& tree,
                                      detail::BroadPhaseTreeHandle treeHandle)
    {
        shapeInstance.mBoundingBox.translate(translation);
        tree.moveProxy(treeHandle, shapeInstance.mBoundingBox);
    }

    static void translateBulletShape(ShapeInstance& shapeInstance,
                                     Translation translation,
                                     TreeType& tree,
                                     detail::BroadPhaseTreeHandle treeHandle)
    {
        const auto oldAABB = shapeInstance.mBoundingBox;
        shapeInstance.mBoundingBox.translate(translation);
        tree.moveProxy(treeHandle, detail::AABB::combine(oldAABB, shapeInstance.mBoundingBox));
    }

    using MoveFunction = void (*)(ShapeInstance&, Transform, TreeType&, detail::BroadPhaseTreeHandle);
    using TranslateFunction = void (*)(ShapeInstance&, Translation, TreeType&, detail::BroadPhaseTreeHandle);

    static constexpr MoveFunction mMoveFnc[bodyTypesCount][shapeTypesCount] = {
        {
            &Registry<EntityId, Method>::moveDynamicShape<Shape0>,
            &Registry<EntityId, Method>::moveDynamicShape<Shape1>,
            &Registry<EntityId, Method>::moveDynamicShape<Shape2>,
            &Registry<EntityId, Method>::moveDynamicShape<Shape3>,
        },
        {
            &Registry<EntityId, Method>::moveDynamicShape<Shape0>,
            &Registry<EntityId, Method>::moveDynamicShape<Shape1>,
            &Registry<EntityId, Method>::moveDynamicShape<Shape2>,
            &Registry<EntityId, Method>::moveDynamicShape<Shape3>,
        },
        {
            &Registry<EntityId, Method>::moveBulletShape<Shape0>,
            &Registry<EntityId, Method>::moveBulletShape<Shape1>,
            &Registry<EntityId, Method>::moveBulletShape<Shape2>,
            &Registry<EntityId, Method>::moveBulletShape<Shape3>,
        },
    };
    static constexpr TranslateFunction mTranslateFnc[bodyTypesCount] = {
        &Registry<EntityId, Method>::translateDynamicShape,
        &Registry<EntityId, Method>::translateDynamicShape,
        &Registry<EntityId, Method>::translateBulletShape,
    };
};

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::createEntity(EntityId id, BodyType type, const Transform& transform)
{
    C2D_DEBUG_ASSERT(mEntities.find(id) == mEntities.end(), "Entity with this ID already exists");
    mEntities.emplace(id, EntityInfo{.mShapeIds = {}, .mTransform = transform, .mType = type});

    if (type == BodyType::Bullet)
        mBulletPreviousTransforms.emplace(id, transform);
}

template <typename EntityId, PartitioningMethod Method>
template <IsShape Shape>
ShapeId Registry<EntityId, Method>::addShape(EntityId entityId,
                                             const Shape& shape,
                                             uint64_t categoryBits,
                                             uint64_t maskBits)
{
    C2D_DEBUG_ASSERT(mEntities.find(entityId) != mEntities.end(), "Entity with this ID does not exist");
    EntityInfo& entity = mEntities.at(entityId);

    const bool reuseShapeId = !mFreeShapeIds.empty();
    ShapeId shapeId;
    if (reuseShapeId)
    {
        shapeId = mFreeShapeIds.back();
        mFreeShapeIds.pop_back();
    }
    else
    {
        shapeId = mShapes.size();
        C2D_DEBUG_ASSERT(shapeId == mShapeEntity.size());
        C2D_DEBUG_ASSERT(shapeId == mShapeTreeHandles.size());
    }

    auto& tree = treeFor(entity.mType);
    const auto shapeAABB = detail::computeAABB(shape, entity.mTransform);
    const Transform previousTransform =
        entity.mType == BodyType::Bullet ? mBulletPreviousTransforms.at(entityId) : entity.mTransform;
    const auto treeAABB = entity.mType == BodyType::Bullet
                              ? bulletMotionBox(shape, previousTransform, entity.mTransform, shapeAABB)
                              : shapeAABB;
    const auto treeHandle = tree.addProxy(shapeId, treeAABB, categoryBits, maskBits);

    if (reuseShapeId)
    {
        mShapeEntity[shapeId] = entityId;
        mShapes[shapeId] = ShapeInstance{
            .mShape = shape,
            .mBoundingBox = shapeAABB,
            .mMoveFncIndices = {static_cast<uint8_t>(entity.mType), static_cast<uint8_t>(shape.getType())},
            .mTranslateFncIndex = static_cast<uint8_t>(entity.mType),
            .mEntityType = entity.mType,
            .mEntityTransform = entity.mTransform,
            .mEntityPreviousTransform = previousTransform,
            .mCategoryBits = categoryBits,
            .mMaskBits = maskBits,
        };
        mShapeTreeHandles[shapeId] = treeHandle;
        entity.mShapeIds.push_back(shapeId);
    }
    else
    {
        mShapeEntity.push_back(entityId);
        mShapes.emplace_back(ShapeInstance{
            .mShape = shape,
            .mBoundingBox = shapeAABB,
            .mMoveFncIndices = {static_cast<uint8_t>(entity.mType), static_cast<uint8_t>(shape.getType())},
            .mTranslateFncIndex = static_cast<uint8_t>(entity.mType),
            .mEntityType = entity.mType,
            .mEntityTransform = entity.mTransform,
            .mEntityPreviousTransform = previousTransform,
            .mCategoryBits = categoryBits,
            .mMaskBits = maskBits,
        });
        mShapeTreeHandles.push_back(treeHandle);
        entity.mShapeIds.push_back(shapeId);
    }

    return shapeId;
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::removeShape(ShapeId shapeId)
{
    C2D_DEBUG_ASSERT(shapeId < mShapes.size(), "Shape ID out of bounds");
    const EntityId entityId = mShapeEntity.at(shapeId);

    C2D_DEBUG_ASSERT(mEntities.find(entityId) != mEntities.end(), "Entity with this ID does not exist");
    EntityInfo& entity = mEntities.at(entityId);

    const auto treeHandle = mShapeTreeHandles.at(shapeId);
    auto& tree = treeFor(entity.mType);
    tree.removeProxy(treeHandle);

    mFreeShapeIds.push_back(shapeId);

    const auto shapeIt = std::find(entity.mShapeIds.begin(), entity.mShapeIds.end(), shapeId);
    C2D_DEBUG_ASSERT(shapeIt != entity.mShapeIds.end(), "Shape with this ID does not exist in the entity");
    entity.mShapeIds.erase(shapeIt);
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::setShapeActive(ShapeId shapeId, bool isActive)
{
    C2D_DEBUG_ASSERT(shapeId < mShapes.size(), "Shape ID out of bounds");
    mShapes[shapeId].mIsActive = isActive;
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::removeEntity(EntityId id)
{
    auto entityIt = mEntities.find(id);
    C2D_DEBUG_ASSERT(entityIt != mEntities.end(), "Entity with this ID does not exist");
    auto& entity = entityIt->second;

    auto& tree = treeFor(entity.mType);
    for (const auto shapeId : entity.mShapeIds)
    {
        C2D_DEBUG_ASSERT(shapeId < mShapes.size(), "Shape ID out of bounds");
        const auto treeHandle = mShapeTreeHandles[shapeId];
        tree.removeProxy(treeHandle);
        mFreeShapeIds.push_back(shapeId);
    }

    if (entity.mType == BodyType::Bullet)
        mBulletPreviousTransforms.erase(id);

    mEntities.erase(entityIt);
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::teleportEntity(EntityId entityId, const Transform& transform)
{
    C2D_DEBUG_ASSERT(mEntities.find(entityId) != mEntities.end());
    EntityInfo& entity = mEntities.at(entityId);
    auto& tree = treeFor(entity.mType);

    for (const auto shapeId : entity.mShapeIds)
    {
        C2D_DEBUG_ASSERT(shapeId < mShapes.size(), "Shape ID out of bounds");
        const auto treeHandle = mShapeTreeHandles[shapeId];
        auto& shape = mShapes[shapeId];
        mMoveFnc[shape.mMoveFncIndices.first][shape.mMoveFncIndices.second](shape, transform, tree, treeHandle);
        if (entity.mType == BodyType::Bullet)
            shape.mEntityPreviousTransform = entity.mTransform;
        shape.mEntityTransform = transform;
    }

    if (entity.mType == BodyType::Bullet)
        mBulletPreviousTransforms.at(entityId) = entity.mTransform;

    entity.mTransform = transform;
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::teleportEntity(EntityId entityId, Translation translation)
{
    C2D_DEBUG_ASSERT(mEntities.find(entityId) != mEntities.end());
    const EntityInfo& entity = mEntities.at(entityId);

    const auto deltaTranslation = translation - entity.mTransform.translation;
    moveEntity(entityId, deltaTranslation);
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::moveEntity(EntityId entityId, const Transform& delta)
{
    C2D_DEBUG_ASSERT(mEntities.find(entityId) != mEntities.end());
    auto& entity = mEntities.at(entityId);
    auto& tree = treeFor(entity.mType);

    if (entity.mType == BodyType::Bullet)
        mBulletPreviousTransforms.at(entityId) = entity.mTransform;

    const Transform previousTransform = entity.mTransform;
    entity.mTransform += delta;

    for (const auto shapeId : entity.mShapeIds)
    {
        C2D_DEBUG_ASSERT(shapeId < mShapes.size(), "Shape ID out of bounds");
        const auto treeHandle = mShapeTreeHandles[shapeId];
        auto& shape = mShapes[shapeId];
        mMoveFnc[shape.mMoveFncIndices.first][shape.mMoveFncIndices.second](shape, entity.mTransform, tree, treeHandle);
        if (entity.mType == BodyType::Bullet)
            shape.mEntityPreviousTransform = previousTransform;
        shape.mEntityTransform = entity.mTransform;
    }
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::moveEntity(EntityId id, Translation deltaTranslation)
{
    C2D_DEBUG_ASSERT(mEntities.find(id) != mEntities.end());
    auto& entity = mEntities.at(id);
    auto& tree = treeFor(entity.mType);

    if (entity.mType == BodyType::Bullet)
        mBulletPreviousTransforms.at(id) = entity.mTransform;

    const Transform previousTransform = entity.mTransform;
    entity.mTransform.translation += deltaTranslation;

    for (const auto shapeId : entity.mShapeIds)
    {
        C2D_DEBUG_ASSERT(shapeId < mShapes.size(), "Shape ID out of bounds");
        const auto treeHandle = mShapeTreeHandles[shapeId];
        auto& shape = mShapes[shapeId];
        mTranslateFnc[shape.mTranslateFncIndex](shape, deltaTranslation, tree, treeHandle);
        if (entity.mType == BodyType::Bullet)
            shape.mEntityPreviousTransform = previousTransform;
        shape.mEntityTransform = entity.mTransform;
    }
}

template <typename EntityId, PartitioningMethod Method>
Transform Registry<EntityId, Method>::getEntityTransform(EntityId id) const
{
    C2D_DEBUG_ASSERT(mEntities.find(id) != mEntities.end());
    const EntityInfo& entity = mEntities.at(id);
    return entity.mTransform;
}

template <typename EntityId, PartitioningMethod Method>
std::vector<typename Registry<EntityId, Method>::EntityCollision> Registry<EntityId, Method>::getCollidingPairs()
{
    std::vector<EntityCollision> collisionsInfo;
    collisionsInfo.reserve(mPreviousAllCollisionsCount + 10);

    const size_t threadCount = mShapes.size() > minShapeCountForThreads ? mMaxThreadCount : 1;
    const bool runInParallel = threadCount > 1;
    if constexpr (Method == PartitioningMethod::Grid)
    {
        if (runInParallel)
        {
            parallelNarrowPhaseCollisions(findGridCandidatePairsInParallel(threadCount), threadCount, collisionsInfo);
            mPreviousAllCollisionsCount = collisionsInfo.size();
            return collisionsInfo;
        }
    }

    std::vector<std::pmr::unsynchronized_pool_resource> poolResource(runInParallel ? 5 : 1);

    auto collisions = runInParallel ? std::array<std::pmr::vector<std::pair<ShapeId, ShapeId>>, 5>{
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[0]},
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[1]},
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[2]},
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[3]},
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[4]},
    } : std::array<std::pmr::vector<std::pair<ShapeId, ShapeId>>, 5>{
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[0]},
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[0]},
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[0]},
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[0]},
        std::pmr::vector<std::pair<ShapeId, ShapeId>>{&poolResource[0]},
    };

    const auto dynamicVsStatic = [&]()
    {
        treeFor(BodyType::Dynamic)
            .findAllCollisions(treeFor(BodyType::Static),
                               [&](ShapeId shapeAId, ShapeId shapeBId)
                               { collisions[0].emplace_back(shapeAId, shapeBId); });

        // A pair overlapping several grid cells is found once per cell: sorting makes the duplicates adjacent
        if constexpr (Method == PartitioningMethod::Grid)
            detail::sortIdPairs(collisions[0]);
    };
    const auto dynamicVsDynamic = [&]()
    {
        treeFor(BodyType::Dynamic)
            .findAllCollisions(
                [&](ShapeId shapeAId, ShapeId shapeBId)
                { collisions[1].emplace_back(std::min(shapeAId, shapeBId), std::max(shapeAId, shapeBId)); });

        // A pair overlapping several grid cells is found once per cell: sorting makes the duplicates adjacent
        if constexpr (Method == PartitioningMethod::Grid)
            detail::sortIdPairs(collisions[1]);
    };
    const auto bulletVsStatic = [&]()
    {
        treeFor(BodyType::Bullet)
            .findAllCollisions(treeFor(BodyType::Static),
                               [&](ShapeId shapeAId, ShapeId shapeBId)
                               { collisions[2].emplace_back(shapeAId, shapeBId); });

        // A pair overlapping several grid cells is found once per cell: sorting makes the duplicates adjacent
        if constexpr (Method == PartitioningMethod::Grid)
            detail::sortIdPairs(collisions[2]);
    };
    const auto bulletVsDynamic = [&]()
    {
        treeFor(BodyType::Bullet)
            .findAllCollisions(treeFor(BodyType::Dynamic),
                               [&](ShapeId shapeAId, ShapeId shapeBId)
                               { collisions[3].emplace_back(shapeAId, shapeBId); });

        // A pair overlapping several grid cells is found once per cell: sorting makes the duplicates adjacent
        if constexpr (Method == PartitioningMethod::Grid)
            detail::sortIdPairs(collisions[3]);
    };
    const auto bulletVsBullet = [&]()
    {
        treeFor(BodyType::Bullet)
            .findAllCollisions(
                [&](ShapeId shapeAId, ShapeId shapeBId)
                { collisions[4].emplace_back(std::min(shapeAId, shapeBId), std::max(shapeAId, shapeBId)); });

        // A pair overlapping several grid cells is found once per cell: sorting makes the duplicates adjacent
        if constexpr (Method == PartitioningMethod::Grid)
            detail::sortIdPairs(collisions[4]);
    };

    const std::array<std::function<void()>, candidatePairSearches.size()> searches{
        dynamicVsStatic, dynamicVsDynamic, bulletVsStatic, bulletVsDynamic, bulletVsBullet};
    runTasksInParallel(searches.size(), threadCount, [&searches](size_t searchIndex) { searches[searchIndex](); });

    if (runInParallel)
        parallelNarrowPhaseCollisions(collisions, threadCount, collisionsInfo);
    else
        narrowPhaseCollisions(collisions, {0, totalPairCount(collisions)}, collisionsInfo);

    mPreviousAllCollisionsCount = collisionsInfo.size();
    return collisionsInfo;
}

template <typename EntityId, PartitioningMethod Method>
std::vector<typename Registry<EntityId, Method>::EntityCollision> Registry<EntityId, Method>::getCollisions(
    EntityId id) const
{
    C2D_DEBUG_ASSERT(mEntities.find(id) != mEntities.end());
    const EntityInfo& entity = mEntities.at(id);

    // Every category is queried: the narrow phase filters each pair by the masks of both shapes
    std::vector<detail::AABB> queries;
    std::vector<ShapeId> shapesQueried;

    queries.reserve(entity.mShapeIds.size());
    shapesQueried.reserve(entity.mShapeIds.size());

    if (entity.mType == BodyType::Bullet)
    {
        for (const auto shapeId : entity.mShapeIds)
        {
            const auto& shape = mShapes[shapeId];
            if (!shape.mIsActive)
                continue;

            const auto& previousTransform = mBulletPreviousTransforms.at(id);
            queries.emplace_back(std::visit(
                [&](const auto& concreteShape)
                { return bulletMotionBox(concreteShape, previousTransform, entity.mTransform, shape.mBoundingBox); },
                shape.mShape));
            shapesQueried.push_back(shapeId);
        }
    }
    else
    {
        for (const auto shapeId : entity.mShapeIds)
        {
            const auto& shape = mShapes[shapeId];
            if (!shape.mIsActive)
                continue;

            queries.emplace_back(shape.mBoundingBox);
            shapesQueried.push_back(shapeId);
        }
    }

    // Sequential on purpose: the narrow phase appends to a single result vector
    std::vector<EntityCollision> collisionsInfo;
    std::vector<ShapeId> hits;
    const auto queryTree = [&](const TreeType& tree)
    {
        for (size_t i = 0; i < queries.size(); ++i)
        {
            hits.clear();
            tree.query(queries[i], hits);
            if (hits.empty())
                continue;

            // A shape spanning several grid cells is found once per cell: sorting makes the duplicates adjacent
            if constexpr (Method == PartitioningMethod::Grid)
                std::sort(hits.begin(), hits.end());
            narrowPhaseCollisions(shapesQueried[i], hits, collisionsInfo);
        }
    };

    if (entity.mType != BodyType::Static)
        queryTree(treeFor(BodyType::Static));
    queryTree(treeFor(BodyType::Dynamic));
    queryTree(treeFor(BodyType::Bullet));

    return collisionsInfo;
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::narrowPhaseCollision(ShapeId shapeAId,
                                                      ShapeId shapeBId,
                                                      std::vector<EntityCollision>& outCollisionsInfo) const
{
    const auto entityAId = mShapeEntity[shapeAId];
    const auto entityBId = mShapeEntity[shapeBId];
    const auto& shapeA = mShapes[shapeAId];
    const auto& shapeB = mShapes[shapeBId];

    // Skip self-collision
    if (entityAId == entityBId)
        return;

    if (!shapeA.mIsActive || !shapeB.mIsActive || !canCollide(shapeA, shapeB))
        return;

    std::optional<Manifold> manifold;

    // Sweep for bullets
    if (shapeA.mEntityType == BodyType::Bullet && shapeB.mEntityType == BodyType::Bullet)
    {
        manifold = std::visit(
            [&](const auto& queryShapeConcrete, const auto& otherShapeConcrete)
            {
                const auto sweepCollision = c2d::sweep(queryShapeConcrete,
                                                       shapeA.mEntityPreviousTransform,
                                                       shapeA.mEntityTransform,
                                                       otherShapeConcrete,
                                                       shapeB.mEntityPreviousTransform,
                                                       shapeB.mEntityTransform);
                return sweepCollision ? std::make_optional(sweepCollision->manifold) : std::nullopt;
            },
            shapeA.mShape,
            shapeB.mShape);
    }
    else if (shapeA.mEntityType == BodyType::Bullet || shapeB.mEntityType == BodyType::Bullet)
    {
        const bool isBulletA = shapeA.mEntityType == BodyType::Bullet;
        const auto& bulletShape = isBulletA ? shapeA : shapeB;
        const auto& otherShape = isBulletA ? shapeB : shapeA;

        manifold = std::visit(
            [&](const auto& bulletShapeConcrete, const auto& otherShapeConcrete)
            {
                const auto sweepCollision = c2d::sweep(bulletShapeConcrete,
                                                       bulletShape.mEntityPreviousTransform,
                                                       bulletShape.mEntityTransform,
                                                       otherShapeConcrete,
                                                       otherShape.mEntityTransform);
                return sweepCollision ? std::make_optional(sweepCollision->manifold) : std::nullopt;
            },
            bulletShape.mShape,
            otherShape.mShape);

        // The sweep is computed from the bullet: turn the manifold around when the bullet is entity B
        if (manifold && !isBulletA)
            manifold->reverse();
    }
    else
    {
        manifold = std::visit(
            [&](const auto& queryShapeConcrete, const auto& otherShapeConcrete)
            {
                const Manifold collision = c2d::collide(
                    queryShapeConcrete, shapeA.mEntityTransform, otherShapeConcrete, shapeB.mEntityTransform);
                return collision.isColliding() ? std::make_optional(collision) : std::nullopt;
            },
            shapeA.mShape,
            shapeB.mShape);
    }

    if (!manifold)
        return;

    C2D_DEBUG_ASSERT(manifold->isColliding());
    outCollisionsInfo.emplace_back(EntityCollision{entityAId, entityBId, shapeAId, shapeBId, std::move(*manifold)});
}

template <typename EntityId, PartitioningMethod Method>
template <typename Allocator>
void Registry<EntityId, Method>::narrowPhaseCollisions(
    const std::vector<std::pair<ShapeId, ShapeId>, Allocator>& collisions,
    PairRange range,
    std::vector<EntityCollision>& outCollisionsInfo) const
{
    // NOTE: collisions are already sorted when passed to this function
    const auto [begin, end] = range;
    for (size_t i = begin; i < std::min(begin + shapePrefetchDistance, end); ++i)
        prefetchShapes(collisions[i]);

    for (size_t i = begin; i < end; i++)
    {
        if (i + shapePrefetchDistance < end)
            prefetchShapes(collisions[i + shapePrefetchDistance]);

        // Skip duplicates
        if (i > 0 &&
            ((collisions[i].first == collisions[i - 1].first && collisions[i].second == collisions[i - 1].second) ||
             (collisions[i].first == collisions[i - 1].second && collisions[i].second == collisions[i - 1].first)))
            continue;

        narrowPhaseCollision(collisions[i].first, collisions[i].second, outCollisionsInfo);
    }
}

template <typename EntityId, PartitioningMethod Method>
template <typename PairLists>
void Registry<EntityId, Method>::narrowPhaseCollisions(const PairLists& pairLists,
                                                       PairRange range,
                                                       std::vector<EntityCollision>& outCollisionsInfo) const
{
    size_t listStart = 0;
    for (const auto& pairs : pairLists)
    {
        const size_t listEnd = listStart + pairs.size();
        const size_t begin = std::max(range.first, listStart);
        const size_t end = std::min(range.second, listEnd);
        if (begin < end)
            narrowPhaseCollisions(pairs, {begin - listStart, end - listStart}, outCollisionsInfo);
        listStart = listEnd;
    }
}

template <typename EntityId, PartitioningMethod Method>
template <typename PairLists>
void Registry<EntityId, Method>::parallelNarrowPhaseCollisions(const PairLists& pairLists,
                                                               size_t threadCount,
                                                               std::vector<EntityCollision>& outCollisionsInfo) const
{
    const size_t pairCount = totalPairCount(pairLists);
    const auto rangeOf = [pairCount, threadCount](size_t part) -> PairRange
    { return {pairCount * part / threadCount, pairCount * (part + 1) / threadCount}; };

    std::vector<std::vector<EntityCollision>> partCollisions(threadCount);
    std::vector<std::thread> threads;
    threads.reserve(threadCount - 1);
    for (size_t part = 1; part < threadCount; ++part)
        threads.emplace_back([&, part]() { narrowPhaseCollisions(pairLists, rangeOf(part), partCollisions[part]); });

    narrowPhaseCollisions(pairLists, rangeOf(0), outCollisionsInfo);
    for (size_t part = 1; part < threadCount; ++part)
    {
        threads[part - 1].join();
        outCollisionsInfo.insert(outCollisionsInfo.end(), partCollisions[part].begin(), partCollisions[part].end());
    }
}

template <typename EntityId, PartitioningMethod Method>
auto Registry<EntityId, Method>::findGridCandidatePairsInParallel(size_t threadCount) const
    -> std::array<PairList, candidatePairSearches.size()>
    requires(Method == PartitioningMethod::Grid)
{
    std::array<std::array<PairList, gridCellPartsPerSearch>, candidatePairSearches.size()> searchParts;
    const auto findPart = [&](size_t task)
    {
        const size_t searchIndex = task / gridCellPartsPerSearch;
        const size_t part = task % gridCellPartsPerSearch;
        const BodyTypePair search = candidatePairSearches[searchIndex];
        const size_t cellCount = treeFor(search.first).cellCount();
        const PairRange cellRange{cellCount * part / gridCellPartsPerSearch,
                                  cellCount * (part + 1) / gridCellPartsPerSearch};
        findGridCandidatePairs(search, cellRange, searchParts[searchIndex][part]);
    };
    runTasksInParallel(candidatePairSearches.size() * gridCellPartsPerSearch, threadCount, findPart);

    // A pair overlapping several grid cells is found once per cell: sorting makes the duplicates adjacent
    std::array<PairList, candidatePairSearches.size()> searchPairs;
    const auto joinAndSort = [&](size_t searchIndex)
    {
        auto& pairs = searchPairs[searchIndex];
        pairs.reserve(totalPairCount(searchParts[searchIndex]));
        for (const PairList& partPairs : searchParts[searchIndex])
            pairs.insert(pairs.end(), partPairs.begin(), partPairs.end());
        detail::sortIdPairs(pairs);
    };
    runTasksInParallel(candidatePairSearches.size(), threadCount, joinAndSort);
    return searchPairs;
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::findGridCandidatePairs(BodyTypePair search,
                                                        PairRange cellRange,
                                                        PairList& outPairs) const
    requires(Method == PartitioningMethod::Grid)
{
    const auto& tree = treeFor(search.first);
    if (search.first == search.second)
    {
        tree.findAllCollisions(cellRange,
                               [&](ShapeId shapeAId, ShapeId shapeBId)
                               { outPairs.emplace_back(std::min(shapeAId, shapeBId), std::max(shapeAId, shapeBId)); });
        return;
    }

    tree.findAllCollisions(treeFor(search.second),
                           cellRange,
                           [&](ShapeId shapeAId, ShapeId shapeBId) { outPairs.emplace_back(shapeAId, shapeBId); });
}

template <typename EntityId, PartitioningMethod Method>
template <typename Task>
void Registry<EntityId, Method>::runTasksInParallel(size_t taskCount, size_t threadCount, const Task& task)
{
    std::atomic<size_t> nextTask{0};
    const auto runTasks = [&]()
    {
        for (size_t taskIndex = nextTask++; taskIndex < taskCount; taskIndex = nextTask++)
            task(taskIndex);
    };

    const size_t usedThreadCount = std::max<size_t>(std::min(threadCount, taskCount), 1);
    std::vector<std::thread> threads;
    threads.reserve(usedThreadCount - 1);
    for (size_t i = 1; i < usedThreadCount; ++i)
        threads.emplace_back(runTasks);
    runTasks();
    for (auto& thread : threads)
        thread.join();
}

template <typename EntityId, PartitioningMethod Method>
template <typename PairLists>
size_t Registry<EntityId, Method>::totalPairCount(const PairLists& pairLists)
{
    size_t pairCount = 0;
    for (const auto& pairs : pairLists)
        pairCount += pairs.size();
    return pairCount;
}

template <typename EntityId, PartitioningMethod Method>
template <typename Allocator>
void Registry<EntityId, Method>::narrowPhaseCollisions(ShapeId shapeQueried,
                                                       std::vector<ShapeId, Allocator>& collisions,
                                                       std::vector<EntityCollision>& outCollisionsInfo) const
{
    narrowPhaseCollision(shapeQueried, collisions[0], outCollisionsInfo);
    for (size_t i = 1; i < collisions.size(); i++)
    {
        // Skip duplicates
        if (collisions[i] == collisions[i - 1])
            continue;

        narrowPhaseCollision(shapeQueried, collisions[i], outCollisionsInfo);
    }
}

template <typename EntityId, PartitioningMethod Method>
bool Registry<EntityId, Method>::areColliding(EntityId entityAId, EntityId entityBId) const
{
    C2D_DEBUG_ASSERT(mEntities.find(entityAId) != mEntities.end(), "Entity A does not exist");
    C2D_DEBUG_ASSERT(mEntities.find(entityBId) != mEntities.end(), "Entity B does not exist");

    const auto& entityA = mEntities.at(entityAId);
    const auto& entityB = mEntities.at(entityBId);

    if (entityAId == entityBId || (entityA.mType == BodyType::Static && entityB.mType == BodyType::Static))
        return false;

    if (entityA.mType == BodyType::Bullet && entityB.mType == BodyType::Bullet)
    {
        const auto& entityAPreviousTransform = mBulletPreviousTransforms.at(entityAId);
        const auto& entityBPreviousTransform = mBulletPreviousTransforms.at(entityBId);
        const auto& entityACurrentTransform = entityA.mTransform;
        const auto& entityBCurrentTransform = entityB.mTransform;

        for (const auto shapeAId : entityA.mShapeIds)
        {
            const auto& shapeA = mShapes[shapeAId];
            if (!shapeA.mIsActive)
                continue;

            for (const auto shapeBId : entityB.mShapeIds)
            {
                const auto& shapeB = mShapes[shapeBId];
                if (!shapeB.mIsActive || !canCollide(shapeA, shapeB))
                    continue;

                const bool areColliding = std::visit(
                    [&](const auto& shapeAConcrete, const auto& shapeBConcrete)
                    {
                        return c2d::sweepAreColliding(shapeAConcrete,
                                                      entityAPreviousTransform,
                                                      entityACurrentTransform,
                                                      shapeBConcrete,
                                                      entityBPreviousTransform,
                                                      entityBCurrentTransform);
                    },
                    shapeA.mShape,
                    shapeB.mShape);

                if (areColliding)
                    return true;
            }
        }

        return false;
    }

    if (entityA.mType == BodyType::Bullet || entityB.mType == BodyType::Bullet)
    {
        const auto& bulletEntity = (entityA.mType == BodyType::Bullet) ? entityA : entityB;
        const auto& bulletEntityId = (entityA.mType == BodyType::Bullet) ? entityAId : entityBId;
        const auto& otherEntity = (entityA.mType == BodyType::Bullet) ? entityB : entityA;
        const auto& bulletPreviousTransform = mBulletPreviousTransforms.at(bulletEntityId);
        const auto& bulletCurrentTransform = bulletEntity.mTransform;

        for (const auto shapeBulletId : bulletEntity.mShapeIds)
        {
            const auto& shapeBullet = mShapes[shapeBulletId];
            if (!shapeBullet.mIsActive)
                continue;

            for (const auto shapeOtherId : otherEntity.mShapeIds)
            {
                const auto& shapeOther = mShapes[shapeOtherId];
                if (!shapeOther.mIsActive || !canCollide(shapeBullet, shapeOther))
                    continue;

                const bool areColliding = std::visit(
                    [&](const auto& shapeBulletConcrete, const auto& shapeOtherConcrete)
                    {
                        return c2d::sweepAreColliding(shapeBulletConcrete,
                                                      bulletPreviousTransform,
                                                      bulletCurrentTransform,
                                                      shapeOtherConcrete,
                                                      otherEntity.mTransform);
                    },
                    shapeBullet.mShape,
                    shapeOther.mShape);

                if (areColliding)
                    return true;
            }
        }

        return false;
    }

    for (const auto shapeAId : entityA.mShapeIds)
    {
        const auto& shapeA = mShapes[shapeAId];
        if (!shapeA.mIsActive)
            continue;

        for (const auto shapeBId : entityB.mShapeIds)
        {
            const auto& shapeB = mShapes[shapeBId];
            if (!shapeB.mIsActive || !canCollide(shapeA, shapeB))
                continue;

            const bool colliding =
                std::visit([&](const auto& shapeA, const auto& shapeB)
                           { return c2d::areColliding(shapeA, entityA.mTransform, shapeB, entityB.mTransform); },
                           shapeA.mShape,
                           shapeB.mShape);

            if (colliding)
                return true;
        }
    }

    return false;
}

template <typename EntityId, PartitioningMethod Method>
template <IsShape Shape>
std::vector<typename Registry<EntityId, Method>::ShapeOverlap> Registry<EntityId, Method>::overlapShape(
    const Shape& shape, const Transform& transform, BitMaskType maskBits) const
{
    const detail::AABB queryBoundingBox = detail::computeAABB(shape, transform);
    std::vector<ShapeId> candidates;
    for (const BodyType type : {BodyType::Static, BodyType::Dynamic, BodyType::Bullet})
        treeFor(type).query(queryBoundingBox, candidates, maskBits);

    // A shape spanning several grid cells is found once per cell
    if constexpr (Method == PartitioningMethod::Grid)
    {
        std::sort(candidates.begin(), candidates.end());
        candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
    }

    std::vector<ShapeOverlap> overlaps;
    for (const ShapeId candidate : candidates)
        if (auto manifold = narrowPhaseOverlap(shape, transform, candidate))
            overlaps.push_back(ShapeOverlap{mShapeEntity[candidate], candidate, std::move(*manifold)});
    return overlaps;
}

template <typename EntityId, PartitioningMethod Method>
template <IsShape Shape>
std::optional<Manifold> Registry<EntityId, Method>::narrowPhaseOverlap(const Shape& shape,
                                                                       const Transform& transform,
                                                                       ShapeId shapeId) const
{
    const auto& otherShape = mShapes[shapeId];
    if (!otherShape.mIsActive)
        return std::nullopt;

    if (otherShape.mEntityType != BodyType::Bullet)
    {
        const Manifold manifold =
            std::visit([&](const auto& otherShapeConcrete)
                       { return c2d::collide(shape, transform, otherShapeConcrete, otherShape.mEntityTransform); },
                       otherShape.mShape);
        return manifold.isColliding() ? std::make_optional(manifold) : std::nullopt;
    }

    auto sweepCollision = std::visit(
        [&](const auto& bulletShapeConcrete)
        {
            return c2d::sweep(bulletShapeConcrete,
                              otherShape.mEntityPreviousTransform,
                              otherShape.mEntityTransform,
                              shape,
                              transform);
        },
        otherShape.mShape);
    if (!sweepCollision)
        return std::nullopt;

    // The sweep is computed from the bullet: turn the manifold around to start from the queried shape
    sweepCollision->manifold.reverse();
    return sweepCollision->manifold;
}

template <typename EntityId, PartitioningMethod Method>
template <IsRay RayType>
std::optional<std::pair<float, float>> Registry<EntityId, Method>::narrowPhaseRaycast(ShapeId shapeId,
                                                                                      RayType ray) const
{
    const auto& shape = mShapes[shapeId];
    if (!shape.mIsActive)
        return std::nullopt;

    if (shape.mEntityType != BodyType::Bullet)
        return std::visit([&](const auto& shapeConcrete)
                          { return c2d::raycast(shapeConcrete, shape.mEntityTransform, ray); },
                          shape.mShape);

    return std::visit(
        [&](const auto& shapeConcrete)
        { return c2d::sweep(shapeConcrete, shape.mEntityPreviousTransform, shape.mEntityTransform, ray); },
        shape.mShape);
}

template <typename EntityId, PartitioningMethod Method>
template <IsRay RayType>
std::optional<RaycastHit<std::pair<EntityId, ShapeId>>> Registry<EntityId, Method>::firstHitRayCastImpl(
    RayType ray, BitMaskType maskBits) const
{
    using HitType = RaycastHit<std::pair<EntityId, ShapeId>>;
    std::optional<HitType> bestHit;
    float bestEntryTime = std::numeric_limits<float>::max();

    // A shape cannot be hit before its bounding box: the trees skip every box entered after the best hit so far
    const auto onProxyHit = [&](ShapeId shapeId, float)
    {
        const auto narrowHit = narrowPhaseRaycast(shapeId, ray);
        if (narrowHit && narrowHit->first < bestEntryTime)
        {
            bestEntryTime = narrowHit->first;
            bestHit = HitType::fromRay({mShapeEntity[shapeId], shapeId}, ray, *narrowHit);
        }
        return bestEntryTime;
    };

    for (const BodyType type : {BodyType::Static, BodyType::Dynamic, BodyType::Bullet})
        treeFor(type).raycast(ray, onProxyHit, maskBits, bestEntryTime);

    return bestHit;
}

template <typename EntityId, PartitioningMethod Method>
template <IsRay RayType>
std::set<RaycastHit<std::pair<EntityId, ShapeId>>> Registry<EntityId, Method>::rayCastImpl(RayType ray,
                                                                                           BitMaskType maskBits) const
{
    std::vector<ShapeId> candidates;
    const auto onProxyHit = [&](ShapeId shapeId, float)
    {
        candidates.push_back(shapeId);
        return std::numeric_limits<float>::max();
    };
    for (const BodyType type : {BodyType::Static, BodyType::Dynamic, BodyType::Bullet})
        treeFor(type).raycast(ray, onProxyHit, maskBits);

    // A shape spanning several grid cells is found once per cell
    if constexpr (Method == PartitioningMethod::Grid)
    {
        std::sort(candidates.begin(), candidates.end());
        candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
    }

    using HitType = RaycastHit<std::pair<EntityId, ShapeId>>;
    std::set<HitType> hits;
    for (const ShapeId shapeId : candidates)
        if (const auto narrowHit = narrowPhaseRaycast(shapeId, ray))
            hits.insert(HitType::fromRay({mShapeEntity[shapeId], shapeId}, ray, *narrowHit));
    return hits;
}

template <typename EntityId, PartitioningMethod Method>
std::optional<RaycastHit<std::pair<EntityId, ShapeId>>> Registry<EntityId, Method>::firstHitRayCast(
    Ray ray, BitMaskType maskBits) const
{
    return firstHitRayCastImpl(ray, maskBits);
}

template <typename EntityId, PartitioningMethod Method>
std::optional<RaycastHit<std::pair<EntityId, ShapeId>>> Registry<EntityId, Method>::firstHitRayCast(
    InfiniteRay ray, BitMaskType maskBits) const
{
    return firstHitRayCastImpl(ray, maskBits);
}

template <typename EntityId, PartitioningMethod Method>
std::set<RaycastHit<std::pair<EntityId, ShapeId>>> Registry<EntityId, Method>::rayCast(Ray ray,
                                                                                       BitMaskType maskBits) const
{
    return rayCastImpl(ray, maskBits);
}

template <typename EntityId, PartitioningMethod Method>
std::set<RaycastHit<std::pair<EntityId, ShapeId>>> Registry<EntityId, Method>::rayCast(InfiniteRay ray,
                                                                                       BitMaskType maskBits) const
{
    return rayCastImpl(ray, maskBits);
}

template <typename EntityId, PartitioningMethod Method>
size_t Registry<EntityId, Method>::size() const
{
    return mEntities.size();
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::setMaxThreadCount(size_t threadCount)
{
    if (threadCount == 0)
        throw std::invalid_argument("A registry needs at least one thread");
    mMaxThreadCount = threadCount;
}

template <typename EntityId, PartitioningMethod Method>
size_t Registry<EntityId, Method>::getMaxThreadCount() const
{
    return mMaxThreadCount;
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::clear()
{
    mEntities.clear();
    mShapeEntity.clear();
    mShapes.clear();
    mShapeTreeHandles.clear();
    mFreeShapeIds.clear();
    treeFor(BodyType::Static).clear();
    treeFor(BodyType::Dynamic).clear();
    treeFor(BodyType::Bullet).clear();
    mBulletPreviousTransforms.clear();
    mPreviousAllCollisionsCount = initialCollisionsCapacity;
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::serialize(std::ostream& out) const
{
    detail::Writer writer(out);

    // Write entities
    const size_t entitiesSize = mEntities.size();
    writer(entitiesSize);
    for (const auto& [entityId, entityInfo] : mEntities)
    {
        writer(entityId);
        entityInfo.serialize(out);
    }

    // Write shape to entity map
    const size_t shapeEntitySize = mShapeEntity.size();
    writer(shapeEntitySize);
    for (const auto entityId : mShapeEntity)
        writer(entityId);

    // Write shapes
    const size_t shapesSize = mShapes.size();
    writer(shapesSize);
    for (const auto& shapeInfo : mShapes)
        shapeInfo.serialize(out);

    // Write shape tree handles
    const size_t shapeTreeHandlesSize = mShapeTreeHandles.size();
    writer(shapeTreeHandlesSize);
    for (const auto handle : mShapeTreeHandles)
        writer(handle);

    // Write free shape IDs
    const size_t freeShapeIdsSize = mFreeShapeIds.size();
    writer(freeShapeIdsSize);
    for (const auto shapeId : mFreeShapeIds)
        writer(shapeId);

    // Write broad-phase trees
    treeFor(BodyType::Static).serialize(out);
    treeFor(BodyType::Dynamic).serialize(out);
    treeFor(BodyType::Bullet).serialize(out);

    // Write bullet previous transforms
    const size_t bulletPrevTransformsSize = mBulletPreviousTransforms.size();
    writer(bulletPrevTransformsSize);
    for (const auto& [entityId, transform] : mBulletPreviousTransforms)
    {
        writer(entityId);

        writer(transform.translation.x);
        writer(transform.translation.y);
        writer(transform.rotation.angleRadians);
        writer(transform.rotation.sin);
        writer(transform.rotation.cos);
    }

    writer(mPreviousAllCollisionsCount);
}

template <typename EntityId, PartitioningMethod Method>
Registry<EntityId, Method> Registry<EntityId, Method>::deserialize(std::istream& in)
{
    detail::Reader reader(in);
    Registry<EntityId, Method> registry;

    // Read entities
    size_t entitiesSize;
    reader(entitiesSize);

    for (size_t i = 0; i < entitiesSize; i++)
    {
        EntityId entityId;
        reader(entityId);

        auto entityInfo = EntityInfo::deserialize(in);

        registry.mEntities.emplace(entityId, std::move(entityInfo));
    }

    // Read shape to entity map
    size_t shapeEntitySize;
    reader(shapeEntitySize);

    registry.mShapeEntity.resize(shapeEntitySize);
    for (auto& shapeEntity : registry.mShapeEntity)
        reader(shapeEntity);

    // Read shapes
    size_t shapesSize;
    reader(shapesSize);

    registry.mShapes.resize(shapesSize);
    for (auto& shape : registry.mShapes)
        shape = ShapeInstance::deserialize(in);

    // Read shape tree handles
    size_t shapeTreeHandlesSize;
    reader(shapeTreeHandlesSize);

    registry.mShapeTreeHandles.resize(shapeTreeHandlesSize);
    for (auto& handle : registry.mShapeTreeHandles)
        reader(handle);

    // Read free shape IDs
    size_t freeShapeIdsSize;
    reader(freeShapeIdsSize);

    registry.mFreeShapeIds.resize(freeShapeIdsSize);
    for (auto& freeShapeId : registry.mFreeShapeIds)
        reader(freeShapeId);

    // Read broad-phase trees
    registry.treeFor(BodyType::Static) = TreeType::deserialize(in);
    registry.treeFor(BodyType::Dynamic) = TreeType::deserialize(in);
    registry.treeFor(BodyType::Bullet) = TreeType::deserialize(in);

    // Read bullet previous transforms
    size_t bulletPrevTransformsSize;
    reader(bulletPrevTransformsSize);

    for (size_t i = 0; i < bulletPrevTransformsSize; i++)
    {
        EntityId entityId;
        reader(entityId);

        Transform transform;
        reader(transform.translation.x);
        reader(transform.translation.y);
        reader(transform.rotation.angleRadians);
        reader(transform.rotation.sin);
        reader(transform.rotation.cos);

        registry.mBulletPreviousTransforms.emplace(entityId, std::move(transform));
    }

    reader(registry.mPreviousAllCollisionsCount);
    registry.restoreShapeEntityStates();

    return registry;
}

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::restoreShapeEntityStates()
{
    for (const auto& [entityId, entity] : mEntities)
    {
        const Transform previousTransform =
            entity.mType == BodyType::Bullet ? mBulletPreviousTransforms.at(entityId) : entity.mTransform;
        for (const auto shapeId : entity.mShapeIds)
        {
            auto& shape = mShapes[shapeId];
            shape.mEntityTransform = entity.mTransform;
            shape.mEntityPreviousTransform = previousTransform;
            shape.mEntityType = entity.mType;
        }
    }
}

#ifdef C2D_USE_CEREAL
template <typename EntityId, PartitioningMethod Method>
template <detail::IsCerealArchive Archive>
void Registry<EntityId, Method>::save(Archive& archive) const
{
    // Write entities
    const size_t entitiesSize = mEntities.size();
    archive(entitiesSize);
    for (const auto& [entityId, entityInfo] : mEntities)
    {
        archive(entityId);
        archive(entityInfo);
    }

    // Write shape to entity map
    archive(mShapeEntity);

    // Write shapes
    archive(mShapes);

    // Write shape tree handles
    archive(mShapeTreeHandles);

    // Write free shape IDs
    archive(mFreeShapeIds);

    // Write broad-phase trees
    archive(treeFor(BodyType::Static));
    archive(treeFor(BodyType::Dynamic));
    archive(treeFor(BodyType::Bullet));

    // Write bullet previous transforms
    const size_t bulletPrevTransformsSize = mBulletPreviousTransforms.size();
    archive(bulletPrevTransformsSize);
    for (const auto& [entityId, transform] : mBulletPreviousTransforms)
    {
        archive(entityId);
        archive(transform);
    }

    archive(mPreviousAllCollisionsCount);
}

template <typename EntityId, PartitioningMethod Method>
template <detail::IsCerealArchive Archive>
void Registry<EntityId, Method>::load(Archive& archive)
{
    // Read entities
    size_t entitiesSize;
    archive(entitiesSize);

    for (size_t i = 0; i < entitiesSize; i++)
    {
        EntityId entityId;
        archive(entityId);

        EntityInfo entityInfo;
        archive(entityInfo);

        mEntities.emplace(entityId, std::move(entityInfo));
    }

    // Read shape to entity map
    archive(mShapeEntity);

    // Read shapes
    archive(mShapes);

    // Read shape tree handles
    archive(mShapeTreeHandles);

    // Read free shape IDs
    archive(mFreeShapeIds);

    // Read broad-phase trees
    archive(treeFor(BodyType::Static));
    archive(treeFor(BodyType::Dynamic));
    archive(treeFor(BodyType::Bullet));

    // Read bullet previous transforms
    size_t bulletPrevTransformsSize;
    archive(bulletPrevTransformsSize);

    for (size_t i = 0; i < bulletPrevTransformsSize; i++)
    {
        EntityId entityId;
        archive(entityId);

        Transform transform;
        archive(transform);

        mBulletPreviousTransforms.emplace(entityId, std::move(transform));
    }

    archive(mPreviousAllCollisionsCount);
    restoreShapeEntityStates();
}
#endif

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::EntityInfo::serialize(std::ostream& out) const
{
    detail::Writer writer(out);

    // Write body type
    writer(static_cast<uint8_t>(mType));

    // Write transform
    writer(mTransform.translation.x);
    writer(mTransform.translation.y);
    writer(mTransform.rotation.angleRadians);
    writer(mTransform.rotation.sin);
    writer(mTransform.rotation.cos);

    // Write shapes
    const size_t shapesSize = mShapeIds.size();
    writer(shapesSize);
    for (const auto shapeId : mShapeIds)
        writer(shapeId);
}

template <typename EntityId, PartitioningMethod Method>
Registry<EntityId, Method>::EntityInfo Registry<EntityId, Method>::EntityInfo::deserialize(std::istream& in)
{
    detail::Reader reader(in);
    EntityInfo entityInfo;

    // Read body type
    reader(entityInfo.mType);

    // Read transform
    reader(entityInfo.mTransform.translation.x);
    reader(entityInfo.mTransform.translation.y);
    reader(entityInfo.mTransform.rotation.angleRadians);
    reader(entityInfo.mTransform.rotation.sin);
    reader(entityInfo.mTransform.rotation.cos);

    // Read shapes
    size_t shapesSize;
    reader(shapesSize);

    entityInfo.mShapeIds.resize(shapesSize);
    for (auto& shapeId : entityInfo.mShapeIds)
        reader(shapeId);

    return entityInfo;
}

#ifdef C2D_USE_CEREAL
template <typename EntityId, PartitioningMethod Method>
template <detail::IsCerealArchive Archive>
void Registry<EntityId, Method>::EntityInfo::serialize(Archive& archive)
{
    archive(mType, mTransform, mShapeIds);
}
#endif

template <typename EntityId, PartitioningMethod Method>
void Registry<EntityId, Method>::ShapeInstance::serialize(std::ostream& out) const
{
    detail::Writer writer(out);

    // Write shape variant
    uint8_t shapeType = static_cast<uint8_t>(mShape.index());
    writer(shapeType);

    // Write shape data
    if (std::holds_alternative<Circle>(mShape))
    {
        const Circle& circle = std::get<Circle>(mShape);
        writer(circle.center.x);
        writer(circle.center.y);
        writer(circle.radius);
    }
    else if (std::holds_alternative<Capsule>(mShape))
    {
        const Capsule& capsule = std::get<Capsule>(mShape);
        writer(capsule.center1.x);
        writer(capsule.center1.y);
        writer(capsule.center2.x);
        writer(capsule.center2.y);
        writer(capsule.radius);
    }
    else if (std::holds_alternative<Segment>(mShape))
    {
        const Segment& segment = std::get<Segment>(mShape);
        writer(segment.start.x);
        writer(segment.start.y);
        writer(segment.end.x);
        writer(segment.end.y);
    }
    else if (std::holds_alternative<Polygon>(mShape))
    {
        const Polygon& polygon = std::get<Polygon>(mShape);
        writer(polygon.count);

        for (size_t i = 0; i < polygon.count; i++)
        {
            writer(polygon.vertices[i].x);
            writer(polygon.vertices[i].y);
        }
        for (size_t i = 0; i < polygon.count; i++)
        {
            writer(polygon.normals[i].x);
            writer(polygon.normals[i].y);
        }
    }

    // Write AABB
    writer(mBoundingBox.min.x);
    writer(mBoundingBox.min.y);
    writer(mBoundingBox.max.x);
    writer(mBoundingBox.max.y);

    // Write mask bits
    writer(mCategoryBits);
    writer(mMaskBits);

    // Write function indices
    writer(mMoveFncIndices.first);
    writer(mMoveFncIndices.second);
    writer(mTranslateFncIndex);

    // Write isActive
    writer(mIsActive);
}

template <typename EntityId, PartitioningMethod Method>
typename Registry<EntityId, Method>::ShapeInstance Registry<EntityId, Method>::ShapeInstance::deserialize(
    std::istream& in)
{
    detail::Reader reader(in);
    ShapeInstance shapeInstance;

    // Read shape variant
    uint8_t shapeType;
    reader(shapeType);

    // Read shape data
    if (shapeType == static_cast<uint8_t>(ShapeType::Circle))
    {
        Circle circle;
        reader(circle.center.x);
        reader(circle.center.y);
        reader(circle.radius);
        shapeInstance.mShape = circle;
    }
    else if (shapeType == static_cast<uint8_t>(ShapeType::Capsule))
    {
        Capsule capsule;
        reader(capsule.center1.x);
        reader(capsule.center1.y);
        reader(capsule.center2.x);
        reader(capsule.center2.y);
        reader(capsule.radius);
        shapeInstance.mShape = capsule;
    }
    else if (shapeType == static_cast<uint8_t>(ShapeType::Segment))
    {
        Segment segment;
        reader(segment.start.x);
        reader(segment.start.y);
        reader(segment.end.x);
        reader(segment.end.y);
        shapeInstance.mShape = segment;
    }
    else if (shapeType == static_cast<uint8_t>(ShapeType::Polygon))
    {
        Polygon polygon;
        reader(polygon.count);

        for (size_t i = 0; i < polygon.count; i++)
        {
            reader(polygon.vertices[i].x);
            reader(polygon.vertices[i].y);
        }
        for (size_t i = 0; i < polygon.count; i++)
        {
            reader(polygon.normals[i].x);
            reader(polygon.normals[i].y);
        }

        shapeInstance.mShape = polygon;
    }

    // Read AABB
    reader(shapeInstance.mBoundingBox.min.x);
    reader(shapeInstance.mBoundingBox.min.y);
    reader(shapeInstance.mBoundingBox.max.x);
    reader(shapeInstance.mBoundingBox.max.y);

    // Read mask bits
    reader(shapeInstance.mCategoryBits);
    reader(shapeInstance.mMaskBits);

    // Read function indices
    reader(shapeInstance.mMoveFncIndices.first);
    reader(shapeInstance.mMoveFncIndices.second);
    reader(shapeInstance.mTranslateFncIndex);

    // Read isActive
    reader(shapeInstance.mIsActive);

    return shapeInstance;
}

#ifdef C2D_USE_CEREAL
template <typename EntityId, PartitioningMethod Method>
template <detail::IsCerealArchive Archive>
void Registry<EntityId, Method>::ShapeInstance::serialize(Archive& archive)
{
    archive(mShape);
    archive(mBoundingBox);
    archive(mCategoryBits, mMaskBits);
    archive(mMoveFncIndices);
    archive(mTranslateFncIndex, mIsActive);
}
#endif

template <typename EntityId, PartitioningMethod Method>
bool Registry<EntityId, Method>::operator==(const Registry& other) const
{
    if (mEntities.size() != other.mEntities.size())
        return false;

    for (const auto& [id, entity] : mEntities)
    {
        auto it = other.mEntities.find(id);
        if (it == other.mEntities.end() || it->second != entity)
            return false;
    }

    if (mShapeEntity != other.mShapeEntity)
        return false;
    if (mShapes != other.mShapes)
        return false;
    if (mShapeTreeHandles != other.mShapeTreeHandles)
        return false;
    if (mFreeShapeIds != other.mFreeShapeIds)
        return false;

    if (treeFor(BodyType::Static) != other.treeFor(BodyType::Static))
        return false;
    if (treeFor(BodyType::Dynamic) != other.treeFor(BodyType::Dynamic))
        return false;
    if (treeFor(BodyType::Bullet) != other.treeFor(BodyType::Bullet))
        return false;

    if (mBulletPreviousTransforms.size() != other.mBulletPreviousTransforms.size())
        return false;

    for (const auto& [id, transform] : mBulletPreviousTransforms)
    {
        auto it = other.mBulletPreviousTransforms.find(id);
        if (it == other.mBulletPreviousTransforms.end() || it->second != transform)
            return false;
    }

    // The capacity reserved for the colliding pairs only depends on the queries made, not on the scene
    return true;
}

template <typename EntityId, PartitioningMethod Method>
bool Registry<EntityId, Method>::EntityInfo::operator==(const EntityInfo& other) const
{
    if (mShapeIds != other.mShapeIds)
        return false;
    if (mTransform != other.mTransform)
        return false;
    if (mType != other.mType)
        return false;

    return true;
}

template <typename EntityId, PartitioningMethod Method>
bool Registry<EntityId, Method>::ShapeInstance::operator==(const ShapeInstance& other) const
{
    if (mShape != other.mShape)
        return false;
    if (mBoundingBox != other.mBoundingBox)
        return false;
    if (mCategoryBits != other.mCategoryBits)
        return false;
    if (mMaskBits != other.mMaskBits)
        return false;
    if (mIsActive != other.mIsActive)
        return false;

    return true;
}

} // namespace c2d

template <>
struct std::formatter<c2d::BodyType> : std::formatter<std::string>
{
    template <typename FormatContext>
    auto format(c2d::BodyType bodyType, FormatContext& ctx) const
    {
        switch (bodyType)
        {
        case c2d::BodyType::Static:
            return std::formatter<std::string>::format("Static", ctx);
        case c2d::BodyType::Dynamic:
            return std::formatter<std::string>::format("Dynamic", ctx);
        case c2d::BodyType::Bullet:
            return std::formatter<std::string>::format("Bullet", ctx);
        default:
            return std::formatter<std::string>::format("Unknown", ctx);
        }
    }
};

template <>
struct std::formatter<c2d::PartitioningMethod> : std::formatter<std::string>
{
    template <typename FormatContext>
    auto format(c2d::PartitioningMethod method, FormatContext& ctx) const
    {
        switch (method)
        {
        case c2d::PartitioningMethod::None:
            return std::formatter<std::string>::format("None", ctx);
        case c2d::PartitioningMethod::Grid:
            return std::formatter<std::string>::format("Grid", ctx);
        default:
            return std::formatter<std::string>::format("Unknown", ctx);
        }
    }
};
