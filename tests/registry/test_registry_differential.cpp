#include "utils/RandomShapes.hpp"

#include <colli2de/Collision.hpp>
#include <colli2de/Raycast.hpp>
#include <colli2de/Registry.hpp>

#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <format>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

using namespace c2d;
using namespace c2d::testing;

namespace
{

using PlainRegistry = Registry<int>;
using GridRegistry = Registry<int, PartitioningMethod::Grid>;
using AnyShape = std::variant<Circle, Capsule, Segment, Polygon>;
using ShapePair = std::pair<ShapeId, ShapeId>;
using EntityShape = std::pair<int, ShapeId>;

constexpr uint32_t operationsPerScene = 400;
constexpr uint32_t operationsBetweenChecks = 20;
constexpr uint32_t queriesPerCheck = 12;
constexpr uint32_t maxEntityCount = 40;
constexpr float sceneExtent = 8.0f;
constexpr float timeTolerance = 1e-5f;
constexpr std::array<BitMaskType, 4> categories{0b001, 0b010, 0b100, 0b011};
constexpr std::array<BitMaskType, 5> masks{~0ull, ~0ull, 0b001, 0b110, 0b000};

struct ModelShape
{
    ShapeId id;
    AnyShape shape;
    BitMaskType category;
    BitMaskType mask;
    bool isActive = true;
};

struct ModelEntity
{
    BodyType type;
    Transform transform;
    Transform previousTransform;
    std::vector<ModelShape> shapes;
};

struct ShapeView
{
    int entityId;
    const ModelEntity* entity;
    const ModelShape* shape;
};

AnyShape randomAnyShape(DeterministicRNG& rng)
{
    switch (static_cast<uint32_t>(rng.next() * 4.0f))
    {
    case 0:
        return randomShape<Circle>(rng);
    case 1:
        return randomShape<Capsule>(rng);
    case 2:
        return randomShape<Segment>(rng);
    default:
        return randomShape<Polygon>(rng);
    }
}

template <typename Container>
const auto& pick(DeterministicRNG& rng, const Container& container)
{
    const auto index = static_cast<size_t>(rng.next() * static_cast<float>(container.size()));
    return *std::next(container.begin(), static_cast<std::ptrdiff_t>(index));
}

// Brute force copy of the registry semantics: every query tests every shape
class ReferenceModel
{
  public:
    std::map<int, ModelEntity> entities;

    void createEntity(int id, BodyType type, Transform transform)
    {
        entities.emplace(id, ModelEntity{type, transform, transform, {}});
    }

    void moveEntity(int id, Transform delta)
    {
        ModelEntity& entity = entities.at(id);
        entity.previousTransform = entity.transform;
        entity.transform += delta;
    }

    void moveEntity(int id, Vec2 delta)
    {
        ModelEntity& entity = entities.at(id);
        entity.previousTransform = entity.transform;
        entity.transform.translation += delta;
    }

    void teleportEntity(int id, Transform transform)
    {
        ModelEntity& entity = entities.at(id);
        entity.previousTransform = entity.transform;
        entity.transform = transform;
    }

    ModelShape* findShape(ShapeId shapeId)
    {
        for (auto& [entityId, entity] : entities)
            for (auto& shape : entity.shapes)
                if (shape.id == shapeId)
                    return &shape;
        return nullptr;
    }

    void removeShape(ShapeId shapeId)
    {
        for (auto& [entityId, entity] : entities)
            std::erase_if(entity.shapes, [&](const ModelShape& shape) { return shape.id == shapeId; });
    }

    std::vector<ShapeView> shapeViews() const
    {
        std::vector<ShapeView> views;
        for (const auto& [entityId, entity] : entities)
            for (const auto& shape : entity.shapes)
                views.push_back({entityId, &entity, &shape});
        return views;
    }
};

bool isPairAllowed(const ShapeView& first, const ShapeView& second)
{
    const bool areBothStatic = first.entity->type == BodyType::Static && second.entity->type == BodyType::Static;
    const bool doBitsMatch =
        (first.shape->mask & second.shape->category) != 0 || (second.shape->mask & first.shape->category) != 0;
    return first.entityId != second.entityId && !areBothStatic && first.shape->isActive && second.shape->isActive &&
           doBitsMatch;
}

std::optional<Manifold> referenceManifold(const ShapeView& first, const ShapeView& second)
{
    if (!isPairAllowed(first, second))
        return std::nullopt;
    const bool isFirstBullet = first.entity->type == BodyType::Bullet;
    const bool isSecondBullet = second.entity->type == BodyType::Bullet;
    return std::visit(
        [&](const auto& shapeA, const auto& shapeB) -> std::optional<Manifold>
        {
            const Transform& startA = isFirstBullet ? first.entity->previousTransform : first.entity->transform;
            const Transform& startB = isSecondBullet ? second.entity->previousTransform : second.entity->transform;
            if (!isFirstBullet && !isSecondBullet)
            {
                const Manifold manifold = collide(shapeA, startA, shapeB, startB);
                return manifold.isColliding() ? std::make_optional(manifold) : std::nullopt;
            }
            const auto hit = sweep(shapeA, startA, first.entity->transform, shapeB, startB, second.entity->transform);
            return hit ? std::make_optional(hit->manifold) : std::nullopt;
        },
        first.shape->shape,
        second.shape->shape);
}

template <IsRay RayType>
std::optional<std::pair<float, float>> referenceRaycast(const ShapeView& view, RayType ray)
{
    return std::visit(
        [&](const auto& shape)
        {
            if (view.entity->type == BodyType::Bullet)
                return sweep(shape, view.entity->previousTransform, view.entity->transform, ray);
            return raycast(shape, view.entity->transform, ray);
        },
        view.shape->shape);
}

template <IsShape Probe>
bool referenceOverlaps(const ShapeView& view, const Probe& probe, const Transform& probeTransform)
{
    return std::visit(
        [&](const auto& shape)
        {
            if (view.entity->type == BodyType::Bullet)
                return sweep(shape, view.entity->previousTransform, view.entity->transform, probe, probeTransform)
                    .has_value();
            return collide(probe, probeTransform, shape, view.entity->transform).isColliding();
        },
        view.shape->shape);
}

template <typename Key>
std::string describeKey(const Key& key)
{
    return std::format("({}, {})", key.first, key.second);
}

template <typename Container>
std::string describeDifference(const Container& found, const Container& expected)
{
    std::string description = "missing:";
    for (const auto& entry : expected)
        if (!found.contains(entry.first))
            description += " " + describeKey(entry.first);
    description += " unexpected:";
    for (const auto& entry : found)
        if (!expected.contains(entry.first))
            description += " " + describeKey(entry.first);
    return description;
}

template <typename Key>
std::string describeDifference(const std::set<Key>& found, const std::set<Key>& expected)
{
    std::map<Key, bool> foundMap;
    std::map<Key, bool> expectedMap;
    for (const Key& key : found)
        foundMap[key] = true;
    for (const Key& key : expected)
        expectedMap[key] = true;
    return describeDifference(foundMap, expectedMap);
}

ShapePair unordered(ShapeId first, ShapeId second)
{
    return {std::min(first, second), std::max(first, second)};
}

template <typename RegistryType>
class DifferentialScene
{
  public:
    DifferentialScene(RegistryType registry, uint32_t seed) : mRegistry(std::move(registry)), mRng(seed) {}

    void run()
    {
        for (uint32_t operation = 1; operation <= operationsPerScene; ++operation)
        {
            applyRandomOperation();
            if (operation % operationsBetweenChecks != 0)
                continue;
            INFO("after operation " << operation);
            checkAllQueries();
        }
    }

  private:
    RegistryType mRegistry;
    ReferenceModel mModel;
    DeterministicRNG mRng;
    int mNextEntityId = 0;

    void applyRandomOperation()
    {
        const float roll = mRng.next();
        if (mModel.entities.empty() || (roll < 0.25f && mModel.entities.size() < maxEntityCount))
            createRandomEntity();
        else if (roll < 0.30f)
            removeRandomEntity();
        else if (roll < 0.40f)
            addRandomShape(pick(mRng, mModel.entities).first);
        else if (roll < 0.45f)
            removeRandomShape();
        else if (roll < 0.50f)
            toggleRandomShape();
        else
            moveRandomEntity(pick(mRng, mModel.entities).first);
    }

    void createRandomEntity()
    {
        const int id = mNextEntityId++;
        const std::array<BodyType, 4> types{BodyType::Static, BodyType::Dynamic, BodyType::Dynamic, BodyType::Bullet};
        const BodyType type = pick(mRng, types);
        const Transform transform = randomTransform(mRng, sceneExtent);
        mRegistry.createEntity(id, type, transform);
        mModel.createEntity(id, type, transform);
        const auto shapeCount = 1 + static_cast<uint32_t>(mRng.next() * 3.0f);
        for (uint32_t shape = 0; shape < shapeCount; ++shape)
            addRandomShape(id);
    }

    void removeRandomEntity()
    {
        const int id = pick(mRng, mModel.entities).first;
        mRegistry.removeEntity(id);
        mModel.entities.erase(id);
    }

    void addRandomShape(int entityId)
    {
        const AnyShape shape = randomAnyShape(mRng);
        const BitMaskType category = pick(mRng, categories);
        const BitMaskType mask = pick(mRng, masks);
        const ShapeId id = std::visit(
            [&](const auto& concrete) { return mRegistry.addShape(entityId, concrete, category, mask); }, shape);
        REQUIRE(mModel.findShape(id) == nullptr);
        mModel.entities.at(entityId).shapes.push_back({id, shape, category, mask});
    }

    std::optional<ShapeId> randomShapeId()
    {
        const auto views = mModel.shapeViews();
        if (views.empty())
            return std::nullopt;
        return pick(mRng, views).shape->id;
    }

    void removeRandomShape()
    {
        if (const auto shapeId = randomShapeId())
        {
            mRegistry.removeShape(*shapeId);
            mModel.removeShape(*shapeId);
        }
    }

    void toggleRandomShape()
    {
        if (const auto shapeId = randomShapeId())
        {
            ModelShape& shape = *mModel.findShape(*shapeId);
            shape.isActive = !shape.isActive;
            mRegistry.setShapeActive(*shapeId, shape.isActive);
        }
    }

    void moveRandomEntity(int id)
    {
        const float roll = mRng.next();
        const Transform current = mModel.entities.at(id).transform;
        if (roll < 0.4f)
        {
            const Transform delta{randomPoint(mRng, 1.5f), mRng.nextFloat(-1.0f, 1.0f)};
            mRegistry.moveEntity(id, delta);
            mModel.moveEntity(id, delta);
        }
        else if (roll < 0.7f)
        {
            const Vec2 delta = randomPoint(mRng, 1.5f);
            mRegistry.moveEntity(id, delta);
            mModel.moveEntity(id, delta);
        }
        else if (roll < 0.85f)
        {
            const Transform target = randomTransform(mRng, sceneExtent);
            mRegistry.teleportEntity(id, target);
            mModel.teleportEntity(id, target);
        }
        else
        {
            const Vec2 target = randomPoint(mRng, sceneExtent);
            mRegistry.teleportEntity(id, target);
            mModel.moveEntity(id, target - current.translation);
        }
    }

    std::string describeScene() const
    {
        std::string description;
        for (const auto& [id, entity] : mModel.entities)
        {
            description += std::format("entity {} type {} at {} from {}:",
                                       id,
                                       static_cast<int>(entity.type),
                                       entity.transform,
                                       entity.previousTransform);
            for (const auto& shape : entity.shapes)
                description += std::format(
                    " [{} {} cat {} mask {} active {}]",
                    shape.id,
                    std::visit([](const auto& concrete) { return std::format("{}", concrete); }, shape.shape),
                    shape.category,
                    shape.mask,
                    shape.isActive);
            description += "\n";
        }
        return description;
    }

    void checkAllQueries()
    {
        REQUIRE(mRegistry.size() == mModel.entities.size());
        for (const auto& [id, entity] : mModel.entities)
            CHECK(mRegistry.getEntityTransform(id) == entity.transform);
        checkCollidingPairs();
        checkEntityCollisions();
        checkRaycasts();
        checkOverlaps();
        checkSerialization();
    }

    template <typename Collision>
    void checkCollisionManifold(const Collision& collision)
    {
        const auto views = mModel.shapeViews();
        const auto findView = [&](ShapeId shapeId)
        {
            return *std::find_if(
                views.begin(), views.end(), [&](const ShapeView& view) { return view.shape->id == shapeId; });
        };
        const ShapeView first = findView(collision.shapeA);
        const ShapeView second = findView(collision.shapeB);
        CHECK(collision.entityA == first.entityId);
        CHECK(collision.entityB == second.entityId);
        const auto expected = referenceManifold(first, second);
        REQUIRE(expected.has_value());
        CHECK(collision.manifold.pointCount == expected->pointCount);
        CHECK((collision.manifold.normal - expected->normal).length() < timeTolerance);
    }

    std::set<ShapePair> referenceCollidingPairs() const
    {
        const auto views = mModel.shapeViews();
        std::set<ShapePair> pairs;
        for (size_t first = 0; first < views.size(); ++first)
            for (size_t second = first + 1; second < views.size(); ++second)
                if (referenceManifold(views[first], views[second]))
                    pairs.insert(unordered(views[first].shape->id, views[second].shape->id));
        return pairs;
    }

    void checkCollidingPairs()
    {
        const auto collisions = mRegistry.getCollidingPairs();
        std::set<ShapePair> pairs;
        for (const auto& collision : collisions)
        {
            pairs.insert(unordered(collision.shapeA, collision.shapeB));
            checkCollisionManifold(collision);
        }
        CHECK(pairs.size() == collisions.size());
        const auto expected = referenceCollidingPairs();
        INFO(describeDifference(pairs, expected) << "\n" << describeScene());
        CHECK(pairs == expected);
    }

    void checkEntityCollisions()
    {
        const auto views = mModel.shapeViews();
        for (const auto& [id, entity] : mModel.entities)
        {
            std::set<ShapePair> expected;
            std::set<int> collidingEntities;
            for (const ShapeView& own : views)
                for (const ShapeView& other : views)
                    if (own.entityId == id && referenceManifold(own, other))
                    {
                        expected.insert({own.shape->id, other.shape->id});
                        collidingEntities.insert(other.entityId);
                    }

            std::set<ShapePair> found;
            for (const auto& collision : mRegistry.getCollisions(id))
            {
                found.insert({collision.shapeA, collision.shapeB});
                checkCollisionManifold(collision);
            }
            INFO("entity " << id << " " << describeDifference(found, expected));
            CHECK(found == expected);
            for (const auto& [otherId, other] : mModel.entities)
            {
                INFO("other entity " << otherId);
                CHECK(mRegistry.areColliding(id, otherId) == collidingEntities.contains(otherId));
            }
        }
    }

    template <IsRay RayType>
    void checkRaycast(RayType ray, BitMaskType mask)
    {
        std::map<EntityShape, std::pair<float, float>> expected;
        for (const ShapeView& view : mModel.shapeViews())
            if (view.shape->isActive && (view.shape->category & mask) != 0)
                if (const auto hit = referenceRaycast(view, ray))
                    expected[{view.entityId, view.shape->id}] = *hit;

        std::map<EntityShape, std::pair<float, float>> found;
        for (const auto& hit : mRegistry.rayCast(ray, mask))
            found[hit.id] = {hit.entryTime, hit.exitTime};
        INFO(describeDifference(found, expected));
        CHECK(found == expected);

        const auto firstHit = mRegistry.firstHitRayCast(ray, mask);
        REQUIRE(firstHit.has_value() == !expected.empty());
        if (!firstHit)
            return;
        float earliest = std::numeric_limits<float>::max();
        for (const auto& [id, times] : expected)
            earliest = std::min(earliest, times.first);
        INFO("first hit " << describeKey(firstHit->id) << " at " << firstHit->entryTime);
        CHECK(std::abs(firstHit->entryTime - earliest) < timeTolerance);
        REQUIRE(expected.contains(firstHit->id));
        CHECK(expected.at(firstHit->id).first == firstHit->entryTime);
    }

    void checkRaycasts()
    {
        for (uint32_t query = 0; query < queriesPerCheck; ++query)
        {
            const Vec2 start = randomPoint(mRng, sceneExtent + 2.0f);
            const Vec2 end = randomPoint(mRng, sceneExtent + 2.0f);
            const BitMaskType mask = pick(mRng, masks);
            INFO("ray from " << start.toString() << " to " << end.toString() << " mask " << mask);
            checkRaycast(Ray{start, end}, mask);
            checkRaycast(InfiniteRay{start, end - start}, mask);
        }
    }

    template <IsShape Probe>
    void checkOverlap(const Probe& probe, const Transform& transform, BitMaskType mask)
    {
        std::set<EntityShape> expected;
        for (const ShapeView& view : mModel.shapeViews())
            if (view.shape->isActive && (view.shape->category & mask) != 0 && referenceOverlaps(view, probe, transform))
                expected.insert({view.entityId, view.shape->id});

        std::set<EntityShape> found;
        for (const auto& overlap : mRegistry.overlapShape(probe, transform, mask))
            found.insert({overlap.entity, overlap.shape});
        CHECK(found == expected);
    }

    void checkOverlaps()
    {
        for (uint32_t query = 0; query < queriesPerCheck; ++query)
        {
            const AnyShape probe = randomAnyShape(mRng);
            const Transform transform = randomTransform(mRng, sceneExtent);
            const BitMaskType mask = pick(mRng, masks);
            std::visit([&](const auto& concrete) { checkOverlap(concrete, transform, mask); }, probe);
        }
    }

    void checkSerialization()
    {
        std::stringstream stream;
        mRegistry.serialize(stream);
        RegistryType copy = RegistryType::deserialize(stream);
        CHECK(copy == mRegistry);

        std::set<ShapePair> copyPairs;
        for (const auto& collision : copy.getCollidingPairs())
            copyPairs.insert(unordered(collision.shapeA, collision.shapeB));
        const auto expected = referenceCollidingPairs();
        INFO(describeDifference(copyPairs, expected));
        CHECK(copyPairs == expected);
    }
};

template <typename RegistryType>
RegistryType makeRegistry(uint32_t cellSize)
{
    if constexpr (std::is_same_v<RegistryType, GridRegistry>)
        return GridRegistry(cellSize);
    else
        return PlainRegistry();
}

} // namespace

TEMPLATE_TEST_CASE("Registry queries agree with a brute force model of the same scene",
                   "[Registry][differential]",
                   PlainRegistry,
                   GridRegistry)
{
    for (const uint32_t cellSize : {2u, 8u})
    {
        for (uint32_t seed = 1; seed <= 4; ++seed)
        {
            INFO("seed " << seed << ", cell size " << cellSize);
            DifferentialScene<TestType>(makeRegistry<TestType>(cellSize), seed * 7919 + cellSize).run();
        }
    }
}
