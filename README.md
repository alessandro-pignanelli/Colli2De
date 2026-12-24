# Colli2De

Colli2De is a modern C++23 library focused solely on 2D collision detection. It is designed to offer a clean and high-level API suitable for games or any application that requires reliable collision queries without the overhead of a full physics engine. The project was inspired by [Box2D](https://github.com/erincatto/box2d) and aims to provide similar accuracy and performance while presenting a simpler interface.


## Why Colli2De?

Most collision detection libraries are either part of larger physics engines or are too low-level.
You might want to create your own physics engine, especially for simple games like platformers, and avoid dealing with the intricacies of a full physics simulation, but you'll still need a way to detect collisions between your entities without having to dive deep into low-level details of how collision detection works.  
Colli2De fills this gap by providing a lightweight, easy-to-use efficient library that focuses on collision detection without the complexities of a full physics simulation.


## Features

- A `Registry` class that manages entities and their shapes, allowing for easy creation, removal and transformation of entities.
- Support for different body types: static, dynamic, and bullet bodies. [See more details](#body-types).
- Collision detection for various shapes: circles, capsules, line segments, and convex polygons.
- Easy-to-use collision queries that return pairs of colliding entities or check if two entities are colliding.
- Overlap queries that find the shapes a given shape would touch, without adding it to the registry.
- Easy-to-use ray casting for both finite and infinite rays, with support for ray casting queries that return hits.
- Collision filtering through category and mask bits.
- Binary serialization, with optional support for [cereal](https://uscilab.github.io/cereal/).
- Public narrow phase functions, to test shapes you keep outside a registry.


## Building

Colli2De needs CMake 3.22 or later and a compiler and standard library that support C++23, including `<format>`. Its only required dependency, [robin-map](https://github.com/Tessil/robin-map), is downloaded while configuring if it is not already installed. The quick start and the tests also use `<print>`.

The repository provides helper scripts for common tasks. They use [Ninja](https://ninja-build.org/) and `g++`, which on Windows comes with MinGW-w64.

### Windows

```batch
REM configure and build in Debug mode
build.bat --cmake

REM build in Release mode
build.bat --cmake --release
```

### MacOS / Linux

```bash
# configure and build in Debug mode
./build.sh --cmake

# build in Release mode
./build.sh --cmake --release
```

`build.sh` also installs the library to `install/Debug` or `install/Release`.

### Using the Library in a CMake Project

Add the sources to your project:

```cmake
add_subdirectory(Colli2De)
target_link_libraries(your_target PRIVATE colli2de)
```

Or install the library, then find the installed package:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DC2D_UNIT_TESTS=OFF -DCMAKE_INSTALL_PREFIX=/path/to/colli2de
cmake --build build --config Release
cmake --install build --config Release
```

```cmake
find_package(colli2de 0.2 REQUIRED) # With /path/to/colli2de in CMAKE_PREFIX_PATH
target_link_libraries(your_target PRIVATE colli2de::colli2de)
```

Either way, targets that link the library are compiled as C++23.

### CMake Options

| Option | Default | Description |
| --- | --- | --- |
| `C2D_UNIT_TESTS` | `ON` | Build the tests. Ignored when the library is added to another project. |
| `C2D_USE_CEREAL` | `OFF` | Support serialization through cereal. |
| `C2D_ENABLE_LTO` | `OFF` | Enable link time optimization. |
| `C2D_WARNINGS_AS_ERRORS` | `OFF` | Treat the compiler warnings of the library as errors. |
| `C2D_BOX2D_REFERENCE_BENCHMARKS` | `OFF` | Build benchmarks that run the same scenes on Box2D, which is downloaded. |

### Running the Tests

Tests are written with [Catch2](https://github.com/catchorg/Catch2) and can be built and executed with:

#### Windows

```batch
REM configure and build tests in Debug mode
test.bat --cmake --build --debug

REM build tests in Release mode to execute performance tests
test.bat --cmake --build --release
```

#### MacOS / Linux

```bash
# configure and build tests in Debug mode
./test.sh --cmake --build --debug

# build tests in Release mode to execute performance tests
./test.sh --cmake --build --release
```

You can pass additional arguments to the test scripts to filter tests or run specific ones. Refer to the Catch2 documentation for more details on available command-line options.

## Quick Start

```cpp
#include <colli2de/Registry.hpp>
#include <print>

using namespace c2d;

int main()
{
    // Create a registry for managing entities with `uint32_t` as the entity ID type, no partitioning
    Registry<uint32_t> registry;

    // Static entity, ID 1, positioned at (0.0f, 0.0f), no rotation
    // Circle shape with center at (0, 0) and radius of 1.0f
    registry.createEntity(1, BodyType::Static, Transform(Vec2{0.0f, 0.0f}));
    const auto shapeId1 = registry.addShape(1, Circle{Vec2{0.0f, 0.0f}, 1.0f});

    // Dynamic entity, ID 2, positioned at (3.0f, 0.0f) with a rotation of PI/4 radians
    // Regular pentagon, centered at (0, 0), with a radius of 2.0f, and rotated by PI/3 radians
    registry.createEntity(2, BodyType::Dynamic, Transform(Vec2{3.0f, 0.0f}, Rotation{PI / 4}));
    const auto polygonShape = makeRegularPolygon(5, Vec2{0.0f, 0.0f}, 2.0f, PI / 3);
    const auto shapeId2 = registry.addShape(2, std::move(polygonShape));

    // Move the dynamic entity closer
    registry.moveEntity(2, Vec2{-2.0f, 0.0f});

    // Check for collisions
    if (registry.areColliding(1, 2))
        std::println("Entities 1 and 2 are colliding");
    else
        std::println("Entities 1 and 2 are not colliding");

    // Get all colliding pairs
    const auto pairs = registry.getCollidingPairs();
    for (const auto& collision : pairs)
    {
        std::println("Colliding (EntityId={}, ShapeId={}) with (EntityId={}, ShapeId={})",
                     collision.entityA, collision.shapeA,
                     collision.entityB, collision.shapeB);
    }

    // Ray cast
    Ray ray{Vec2{-2.0f, 0.0f}, Vec2{2.0f, 0.0f}};
    const auto hits = registry.rayCast(ray);
    for (const auto& hit : hits)
    {
        const auto [entityId, shapeId] = hit.id;
        std::println("Hit entityId={}, shapeId={}", entityId, shapeId);
    }
}
```


## Public API Overview

### Body Types

The library supports three body types, accessible via the `BodyType` enum in the `c2d` namespace:
- **Static**: Used for entities that do not change position or rotation after creation. They can't collide with other static bodies, but can collide with dynamic and bullet bodies.
- **Dynamic**: Used for entities that can move and rotate. They can collide with static, dynamic, and bullet bodies. For this type of body, collisions are computed at the final position of the entity, after all transformations have been applied. This means that collisions might not be accurate for fast moving bodies, and some collisions might be missed.
- **Bullet**: Similar to dynamic bodies, but optimized for fast moving entities. They can collide with static, dynamic, and other bullet bodies. Bullet bodies are checked for collisions at different positions along their movement path, which helps to prevent missing collisions due to high speeds. Collisions' manifolds are relative to the first detected position in which the body collides with another body, leading to more accurate collision responses. This means that handling bullet bodies is more expensive, so they should be used only when necessary, such as for fast moving projectiles.

### Registry Class

The `Registry` class is the core of Colli2De, managing entities and their shapes for fast collision detection. The class has been designed to be used in an entity-component-system (ECS) style, i.e., entities are identified by a unique ID of the given template type.  
An entity is a combination of an ID, a BodyType, a Transform (position and rotation) and a list of shapes. The registry allows you to create, remove, and manipulate entities and their shapes.  
An entity can be composed of multiple shapes, whose position and rotation are relative to the entity's Transform, and which cannot be moved independently.  
Beware that the registry **is not designed as thread-safe**, so you should not modify it from multiple threads at the same time. You can still query the registry from multiple threads, but you should ensure that no modifications are made while querying it. The exception is `getCollidingPairs`, which must not run on several threads at once for the same registry: it already splits its work among threads by itself, see [`setMaxThreadCount`](#utility-methods).  
The registry's methods are designed to assume that the user won't make any invalid calls, such as trying to create an entity with an ID that already exists or trying to remove a shape that doesn't exist. If you need to handle such cases, you should check for the existence of the entity or shape before calling the methods, as they will throw a `std::runtime_error` in debug builds and result in undefined behavior in release builds.

#### Creating the registry

`Registry<EntityIdType>::Registry()`: creates a new registry without partitioning.  
`Registry<EntityIdType, PartitioningMethod::Grid>::Registry()`: creates a new registry with the default cell size of 120.  
`Registry<EntityIdType, PartitioningMethod::Grid>::Registry(cellSize)`: creates a new registry with the specified cell size.

The `Registry` class is a templated class that takes two template parameters, `EntityIdType`, which is the type of the entity ID, and `PartitioningMethod`, which determines how the registry partitions space for efficient collision detection.  
`EntityIdType` allows for flexibility in choosing the type of entity ID, such as `int` or more complex types like `std::string` or `entt::entity` (from the [EnTT](https://github.com/skypjack/entt) library). The type needs a `std::hash` specialization, `==` and `<`. Serialization copies the bytes of the IDs, so it only works with trivially copyable types: not with `std::string`.  
`PartitioningMethod` can be:
- `None` (default): the registry will not use any spatial partitioning, and stores all the shapes of the same body type in a single tree. This is suitable for small scenes with few entities, where the overhead of partitioning would be greater than the benefits.
- `Grid`: the registry will use a grid-based partitioning method to efficiently manage collisions and ray casting queries, which is more suitable for larger scenes with many entities.  

When using `Grid`, the cell size can be specified through the constructor to optimize performance for your specific use case, with a default value of 120 otherwise (thought as 120 pixels, dividing a 1920 x 1080 screen into a 16 x 9 grid).  
The `Registry` class is unit-agnostic, meaning you can use any unit of measurement for positions and sizes of entities and shapes, as well as for the size of the grid cells. The `cellSize` parameter, a whole number, can then be adjusted to match the scale of your game world or application. The optimal cell size is balanced based on the scale of your entities and the density of collisions in your scene. A larger cell size leads to a faster entity movement and reduced partition overhead due to fewer cells, but slower collision detection in dense scenes due to larger internal trees.

#### Creating and removing entities

`void createEntity(id, bodyType, transform = Transform{})`:
- `id`: unique identifier for the entity.
- `bodyType`: describes how the entity responds to collisions.
- `transform`: specifies the position and rotation of the entity.  

This method creates a new entity in the registry without any shapes. Until you add shapes to the entity, it will not participate in collision detection. Make sure that the specified entity ID does not already exist in the registry before calling this method.

`void removeEntity(id)`: 
- `id`: the unique identifier for the entity you want to remove.  

This method removes the entity from the registry, along with all its associated shapes. Make sure that the specified entity ID exists in the registry before calling this method.

```cpp
using EntityIdType = uint32_t;
c2d::Registry<EntityIdType, c2d::PartitioningMethod::Grid> registry(1); // Registry with Grid partitioning and cell size of 1 (meter)

// Create a static entity with ID 1 at position (0, 0)
registry.createEntity(1, c2d::BodyType::Static, c2d::Transform(c2d::Vec2{0.0f, 0.0f}, c2d::Rotation{0.0f}));

// Remove the entity with ID 1
registry.removeEntity(1);
```

#### Handling shapes

`ShapeId addShape(id, shape, categoryBits = 1, maskBits = ~0ull)`:
- `id`: unique identifier of the entity to which you want to add the shape.
- `shape`: the shape to be added, which can be a `Circle`, `Capsule`, `Segment`, or `Polygon`.
           [See more](#shapes) on how to create shapes.
- `categoryBits`: a bitmask that defines the category of the shape, used for collision filtering.
- `maskBits`: a bitmask that defines which categories this shape can collide with.
- -> `ShapeId`: a unique identifier for the shape within the registry.  

This method adds a shape to the specified entity and returns a `ShapeId`, which is a unique identifier for the shape within the whole registry. The identifier of a removed shape can be given to a shape added later. Make sure that the specified entity ID exists in the registry before calling this method.
The shape's position and rotation are relative to the entity's Transform. This means that when you move or rotate the entity, all its shapes will move and rotate accordingly.
The returned `ShapeId` will be referenced in the collision manifolds and ray casting results, allowing you to identify which shape was involved in a collision or hit. You can also use it to remove the shape later.

Read more about collision filtering in the [Collision Filtering](#collision-filtering) section.

`void removeShape(shapeId)`:
- `shapeId`: unique identifier of the shape you want to remove.  

This method removes the specified shape from the entity. Make sure that the specified `shapeId` exists in the registry before calling this method.
Entities are not designed to have their shapes added and removed frequently, so this method is not intended to be used in a tight loop. Instead, it is recommended to create entities with all their shapes at once and then manipulate the entities as a whole, and set shapes as inactive if you want to temporarily disable them without removing them from the entity.

`void setShapeActive(shapeId, isActive = true)`:
- `shapeId`: unique identifier of the shape you want to activate or deactivate.
- `isActive`: a boolean value indicating whether the shape should be active or not.  

This method allows you to activate or deactivate a shape within an entity without removing it. When a shape is inactive, it will not participate in collision detection, overlap or ray casting queries, but it will still be part of the entity and can be reactivated later. This is useful for temporarily disabling shapes without losing their data. When a shape is deactivated, it will stay inactive until explicitly reactivated.

```cpp
// Add a circle shape to the entity with ID 1
const c2d::ShapeId shapeId = registry.addShape(1, c2d::Circle{c2d::Vec2{0.0f, 0.0f}, 1.0f}, 0x0001, 0xFFFF);

// Set the shape as inactive
registry.setShapeActive(shapeId, false);

// Remove the shape with the given shapeId from the entity
registry.removeShape(shapeId);
```

#### Transforming entities

Since Colli2De is not a physics engine, it does not handle forces or velocities. Instead, it provides methods to directly manipulate the position and rotation of entities, either by teleporting them to a new position or moving them by a given offset.  
For bullet bodies, the registry stores the last position of the entity before the update, so that collisions can be computed at different positions along the movement path. This means that bullets should be moved only once per frame to ensure accurate collision detection, but it's best to apply this also to dynamic entities for performance reasons: compute the final position of the entity after all transformations have been applied, and then call one of the following methods to update the entity's position and rotation.  
A bullet keeps colliding along its last motion until it is moved again: when a bullet stops, move it by `Vec2{0.0f, 0.0f}` so that only its current position is tested. Teleporting a bullet counts as a motion too, so it collides with what lies between its old and new positions.  
Note that it's possible to move static entities as well, but this is not recommended since they are not designed to change position or rotation after creation. Still, it's more efficient to just move the static entity rather than removing it and creating a new one at the new position, this is why Colli2De allows it.

`void teleportEntity(id, transform)`:
- `id`: unique identifier of the entity you want to teleport.
- `transform`: a `Transform` object representing the new position and rotation of the entity.  

This method replaces the entity's current Transform with the new one. Make sure that the specified entity ID exists in the registry before calling this method.

`void teleportEntity(id, translation)`:
- `id`: unique identifier of the entity you want to teleport.
- `translation`: a `Translation` object describing the new position of the entity, without changing its rotation.  

This method updates the entity's position to the specified translation, keeping its current rotation. It's a faster alternative to the previous overload if you only need to change the position of the entity without changing its rotation.

`void moveEntity(id, deltaTransform)`:
- `id`: unique identifier of the entity you want to move.
- `deltaTransform`: a `Transform` object describing the translation and rotation to add to the current ones. The translation is along the world axes, whatever the rotation of the entity.  

This method updates the entity's Transform by applying the specified delta transform. Make sure that the specified entity ID exists in the registry before calling this method.

`void moveEntity(id, deltaTranslation)`:
- `id`: unique identifier of the entity you want to move.
- `deltaTranslation`: a `Translation` object describing the translation to add to the current position along the world axes, without changing the rotation.  

This method updates the entity's position by adding the specified translation to its current position, keeping its current rotation. It's a faster alternative to the previous overload if you only need to change the position of the entity without changing its rotation.  
  
The above four methods are completely interchangeable, meaning you can use any of them to achieve the same result. The choice of which one to use depends on your specific use case and performance considerations.

```cpp
// Teleport entity with ID 1 to a new position (2.0f, 3.0f) with no rotation
registry.teleportEntity(1, c2d::Transform(c2d::Translation{2.0f, 3.0f}, 0.0f));
registry.teleportEntity(1, c2d::Translation{2.0f, 3.0f}); // Same as above, but faster

// Move entity with ID 1 by an offset of (1.0f, -1.0f)
registry.moveEntity(1, c2d::Transform(c2d::Translation{1.0f, -1.0f}, 0.0f));
registry.moveEntity(1, c2d::Translation{1.0f, -1.0f}); // Same as above, but faster
```

#### Collision queries

The registry provides several methods to query collisions between entities and shapes. They are designed to return a list of objects describing the colliding pairs of entities and their shapes, and there is no support for collision callbacks. This is because a callback might access the registry and modify it while the registry is iterating over the colliding pairs, leading to undefined behavior. Instead, you should use the returned list of collisions to handle them in your game logic. If you need to, wrapping the collision queries methods to calling listeners and callbacks on the returned pairs should be pretty straightforward.  

`std::vector<EntityCollision> getCollidingPairs()`:
- -> `std::vector<EntityCollision>`: list of objects representing all currently colliding entity pairs in the registry.  

This method returns a list of all pairs of entities that are currently colliding, taking into account their positions, shapes, BodyType, shapes' active state and [filtering](#collision-filtering). Each pair is represented by an [`EntityCollision`](#entitycollision) object, describing the two colliding entities and their shapes.  
Note that:
- Each pair is returned only once, i.e., if shape A collides with shape B, either (A, B) or (B, A) will be returned, but not both.
- The same pair of entities may appear multiple times in the list if they have multiple shapes that are colliding.
- Two shapes belonging to the same entity cannot collide since they cannot be moved independently from each other.  
- The pairs are returned in this order:
  - Dynamic vs Static entities.
  - Dynamic vs Dynamic entities.
  - Bullet vs Static entities.
  - Bullet vs Dynamic entities.
  - Bullet vs Bullet entities.  

`std::vector<EntityCollision> getCollisions(id)`:
- `id`: unique identifier of the entity for which you want to get the collisions.
- -> `std::vector<EntityCollision>`: list of objects representing all currently colliding pairs for the specified entity.  

This method returns a list of all the collisions of the specified entity, taking into account its position, shapes, BodyType, shapes' active state and [filtering](#collision-filtering). Each pair is represented by an [`EntityCollision`](#entitycollision) object, describing the two colliding entities and their shapes.  
Note that:
- Each pair is returned only once, and the specified entity is always entity A.
- The same entity may appear multiple times in the list if it has multiple shapes that are colliding with the specified entity.
- Two shapes belonging to the same entity cannot collide since they cannot be moved independently from each other.   
- The pairs are returned in this order:
  - Static entities colliding with the specified entity.
  - Dynamic entities colliding with the specified entity.
  - Bullet entities colliding with the specified entity.  

`bool areColliding(idA, idB)`:
- `idA`: unique identifier of the first entity.
- `idB`: unique identifier of the second entity.
- -> `bool`: true if the entities are colliding, false otherwise.

This method checks if the two specified entities are currently colliding, taking into account their positions, shapes, BodyType, shapes' active state and [filtering](#collision-filtering). It returns true if the entities are colliding, false otherwise.

```cpp
// Get all colliding pairs in the registry, a c2d::Registry<int>
const std::vector<c2d::Registry<int>::EntityCollision> pairs = registry.getCollidingPairs();
for (const auto& collision : pairs)
{
    std::println("Colliding (EntityId={}, ShapeId={}) with (EntityId={}, ShapeId={})",
                 collision.entityA, collision.shapeA,
                 collision.entityB, collision.shapeB);
}

// Get all colliding pairs for the entity with ID 1
const std::vector<c2d::Registry<int>::EntityCollision> collisions = registry.getCollisions(1);
for (const auto& collision : collisions)
    std::println("Entity 1 colliding with (EntityId={}, ShapeId={})", collision.entityB, collision.shapeB);

// Check if entities with IDs 1 and 2 are colliding
if (registry.areColliding(1, 2))
    std::println("Entities 1 and 2 are colliding");
else
    std::println("Entities 1 and 2 are not colliding");
```

`std::vector<ShapeOverlap> overlapShape(shape, transform, maskBits = ~0ull)`:
- `shape`: the shape to test, which is not added to the registry.
- `transform`: where the shape is.
- `maskBits`: only shapes whose category bits match this mask are tested.
- -> `std::vector<ShapeOverlap>`: the entity, shape and manifold of every shape the queried one overlaps. The manifold normal points from the queried shape to the overlapped one.

This method answers "what would this shape touch if it were here?" without creating an entity, so the shape never shows up in `getCollidingPairs` or `getCollisions`. Use it for probes such as ground and ceiling checks, attack hitboxes, area triggers and checking that a spawn point is free. Bullets are tested along their last motion, as when finding colliding pairs. The query only reads the registry: it can run from several threads at once, as long as no thread changes the registry meanwhile.

```cpp
// Is there floor in the thin strip below the feet of entity 1, whose box is 1 wide and 2 tall?
constexpr c2d::BitMaskType FLOOR_CATEGORY = 0b10;
const c2d::Polygon feet = c2d::makeRectangle(c2d::Vec2{0.0f, -1.05f}, 0.5f, 0.05f);
const bool isOnGround = !registry.overlapShape(feet, registry.getEntityTransform(1), FLOOR_CATEGORY).empty();
```

#### Ray casting

`std::set<RaycastHit> rayCast(ray, maskBits = ~0ull)`:
- `ray`: an object representing the ray to cast.
- `maskBits`: a bitmask used to filter the shapes that can be hit by the ray.
- -> `std::set<RaycastHit>`: set of objects representing all shapes hit by the ray.  

This method takes either a finite [`Ray`](#ray) object or an [`InfiniteRay`](#infiniteray) object and performs a ray casting query, returning a set of all shapes hit by the ray. Each hit is represented by a [`RaycastHit`](#raycasthit) object, describing the hit entities and shapes. The ray is cast against all shapes in the registry that match the specified mask bits. Since the hits are returned in the order they were hit by the ray, `std::set` is used as return type for automatic sorting of the hits.

`std::optional<RaycastHit> firstHitRayCast(ray, maskBits = ~0ull)`:
- `ray`: an object representing the ray to cast.
- `maskBits`: a bitmask used to filter the shapes that can be hit by the ray.
- -> `std::optional<RaycastHit>`: the first hit shape by the ray or an empty optional if no shapes were hit.  

This method takes either a finite [`Ray`](#ray) object or an [`InfiniteRay`](#infiniteray) object and performs a ray casting query, returning the first hit shape by the ray, if any. The hit is represented by a [`RaycastHit`](#raycasthit) object, describing the first hit entity and shape. The ray is cast against all shapes in the registry that match the specified mask bits until the first hit is found. If no shapes were hit, an empty optional is returned.

```cpp
// Cast a ray from (0, 0) to (1, 1) against all shapes that can be hit by the ray
c2d::Ray ray{
    .start = c2d::Vec2{0.0f, 0.0f},
    .end = c2d::Vec2{1.0f, 1.0f}
};

// Perform a ray casting query to get all shapes hit by the ray
const auto hits = registry.rayCast(ray);
for (const auto& hit : hits)
{
    const auto [entityId, shapeId] = hit.id;
    std::println("Hit entityId={}, shapeId={}", entityId, shapeId);
    std::println("HitPoint=({}, {})", hit.entry.x, hit.entry.y);
    std::println("ExitPoint=({}, {})", hit.exit.x, hit.exit.y);
}

// Cast an infinite ray from (0, 0) along the negative Y axis
c2d::InfiniteRay infiniteRay{
    .start = c2d::Vec2{0.0f, 0.0f},
    .direction = c2d::Vec2{0.0f, -1.0f}
};

// Perform a ray casting query to get the first shape hit by the ray
const auto firstHit = registry.firstHitRayCast(infiniteRay);
if (firstHit)
{
    const auto [entityId, shapeId] = firstHit->id;
    std::println("First hit entityId={}, shapeId={}", entityId, shapeId);
    std::println("HitPoint=({}, {})", firstHit->entry.x, firstHit->entry.y);
    std::println("ExitPoint=({}, {})", firstHit->exit.x, firstHit->exit.y);
}
else
{
    std::println("No hit");
}
```

#### Serialization

The registry provides methods to serialize and deserialize its state to and from a binary stream. This allows you, e.g., to save the current state of the registry to a file and load it back later, preserving all entities, shapes, and their properties.  
  
`void serialize(std::ostream& out)`: serializes the registry to the given output stream.  

`static Registry deserialize(std::istream& in)`: deserializes a registry from the given input stream and returns the reconstructed registry. Note that this method assumes that the input stream contains a valid serialized registry. Providing an invalid or corrupted stream will lead to undefined behavior. The format is the memory layout of the machine: load the data on the same platform, with the same version of the library. The maximum thread count is not saved.  

```cpp  
std::ofstream outFile("registry.bin", std::ios::binary);
if (outFile)
    registry.serialize(outFile);

// ...

std::ifstream inFile("registry.bin", std::ios::binary);
if (inFile)
{
    // Use the same template arguments as the serialized registry
    auto loadedRegistry = c2d::Registry<uint32_t, c2d::PartitioningMethod::Grid>::deserialize(inFile);
    // Use the deserialized registry
}
```

In addition, Colli2De supports serialization through the [Cereal](https://uscilab.github.io/cereal/) library, which provides a flexible and efficient way to serialize C++ data structures, also supporting various formats and cross-platform compatibility.  
To use cereal serialization, compile with `-DC2D_USE_CEREAL=ON` or manually change the CMake option `C2D_USE_CEREAL` to `ON` when building the library.

```cpp
#include <cereal/archives/binary.hpp>

std::ofstream outFile("registry.cereal", std::ios::binary);
if (outFile)
{
    cereal::BinaryOutputArchive archive(outFile);
    archive(registry);
}

// ...

std::ifstream inFile("registry.cereal", std::ios::binary);
if (inFile)
{
    cereal::BinaryInputArchive archive(inFile);
    archive(registry);
}
```

#### Utility methods

`Transform getEntityTransform(id)`: returns the current position and rotation of the entity.  

`size_t size()`: returns the number of entities in the registry.  

`void clear()`: removes all entities and shapes from the registry.  

`void setMaxThreadCount(threadCount)`:
- `threadCount`: most threads `getCollidingPairs` runs on, the calling thread included. Must be at least 1, otherwise `std::invalid_argument` is thrown.

With more than 9,000 shapes, `getCollidingPairs` splits the pair search and the narrow phase among threads, using every hardware thread by default. The pairs and their order do not depend on the thread count. Set it to 1 to keep every query on the calling thread, for example when your program schedules its own work.

```cpp
registry.setMaxThreadCount(1); // Never start threads
```

`size_t getMaxThreadCount()`: returns the current maximum thread count.  


### Shapes

Shapes are the fundamental geometric objects used in Colli2De for collision detection. They can be added to entities and are used to compute collisions and ray casting queries. The library provides several shape types, each with its own characteristics.

#### Circle

A circle is defined by its center and radius. It is represented by the `Circle` struct in the `c2d` namespace.

```cpp
// Circle centered at (0, 0) with radius 1.0f
c2d::Circle circle{c2d::Vec2{0.0f, 0.0f}, 1.0f};
```

#### Capsule

A capsule is defined by the centers of its two semicircles and their radius. It can be thought as a combination of a rectangle and two semicircles. It is represented by the `Capsule` struct in the `c2d` namespace.

```cpp
// Capsule with semicircles centered at (0, 0) and (1, 0) with radius 0.5f
c2d::Capsule capsule{c2d::Vec2{0.0f, 0.0f}, c2d::Vec2{1.0f, 0.0f}, 0.5f};
```

#### Segment

A segment is defined by its two endpoints. It is represented by the `Segment` struct in the `c2d` namespace.

```cpp
// Segment with endpoints at (0, 0) and (1, 0)
c2d::Segment segment{c2d::Vec2{0.0f, 0.0f}, c2d::Vec2{1.0f, 0.0f}};
```

#### Polygon

A polygon is defined by its vertices. Colli2De supports only convex polygons with a maximum of 8 vertices. It is represented by the `Polygon` struct in the `c2d` namespace.  

The library provides several utility functions to create polygons:
- `makeRegularPolygon(n, center, radius, rotation = 0.0f)`: creates a regular polygon with `n` vertices, from 3 to 8, centered at the specified position, with the given radius and rotation in radians.
- `makePolygon(vertices)`: creates the convex hull of a list of 3 to 8 points, given in any order. Points inside the hull, duplicates and points along its edges are dropped, and the vertices run counter-clockwise. Points that already form a convex counter-clockwise polygon keep their order.
- `makeTriangle(v0, v1, v2)`: creates a triangle from three vertices that are not aligned, given in any order.
- `makeRectangle(center, halfWidth, halfHeight, rotation = 0.0f)`: creates a rectangle with the specified center, half-width, half-height and rotation in radians.

```cpp
// Create a regular pentagon centered at (0, 0) with radius 2.0f and rotated by PI/3 radians
c2d::Polygon polygon = c2d::makeRegularPolygon(5, c2d::Vec2{0.0f, 0.0f}, 2.0f, c2d::PI / 3);

// Create a polygon from a list of vertices
c2d::Polygon polygonFromVertices = c2d::makePolygon({
    c2d::Vec2{0.0f, 0.0f},
    c2d::Vec2{1.0f, 0.0f},
    c2d::Vec2{1.0f, 1.0f},
    c2d::Vec2{0.0f, 1.0f}
});

// Create a triangle from three vertices
c2d::Polygon triangle = c2d::makeTriangle(c2d::Vec2{0.0f, 0.0f}, c2d::Vec2{1.0f, 0.0f}, c2d::Vec2{0.5f, 1.0f});

// Create a rectangle centered at (0, 0) with half-width 1.0f, half-height 0.5f and rotated by PI/4 radians
c2d::Polygon rectangle = c2d::makeRectangle(c2d::Vec2{0.0f, 0.0f}, 1.0f, 0.5f, c2d::PI / 4);
```

### EntityCollision

The `EntityCollision` structure contains information about the entities and shapes involved in a collision, as well as the collision manifold. An `EntityCollision` object is returned by the collision queries methods and is defined as follows:

```cpp
struct EntityCollision
{
    EntityId entityA;
    EntityId entityB;
    ShapeId shapeA;
    ShapeId shapeB;
    Manifold manifold;
};
```

The `Manifold` structure describes the collision between the two shapes, including the contact points and the normal vector of the collision. It is defined as follows:

```cpp
struct Manifold
{
    Vec2 normal;              // Direction of collision, from shape A to shape B
    ManifoldPoint points[2];  // Up to 2 contact points
    uint8_t pointCount{0};    // Actual number of contact points (0, 1, or 2)
};
```

The `ManifoldPoint` structure describes a single contact point in the collision, including the position of the contact point, the same point in the local coordinates of each entity, and the separation distance. It is defined as follows:

```cpp
struct ManifoldPoint
{
    Vec2 point;       // Contact point in absolute coordinates
    Vec2 anchorA;     // Contact point in the local coordinates of entity A
    Vec2 anchorB;     // Contact point in the local coordinates of entity B
    float separation; // Negative if overlapping, positive if separated
};
```

### ShapeOverlap

The `ShapeOverlap` structure describes a shape found by `overlapShape`:

```cpp
struct ShapeOverlap
{
    EntityId entity;
    ShapeId shape;
    Manifold manifold; // From the queried shape to the overlapped one
};
```

### RaycastHit

The `RaycastHit` structure contains information about a ray casting hit, including the entity and shape that was hit, the entry and exit points of the ray, and the times at which the ray reaches them. It is defined as follows:

```cpp
template <typename IdType>
struct RaycastHit
{
    IdType id;
    Vec2 entry;
    Vec2 exit;
    float entryTime;
    float exitTime;
};
```

The `Registry` class returns a `RaycastHit` object for each hit shape in the ray casting queries. The `IdType` is defined as `std::pair<EntityId, ShapeId>`, which allows you to identify the entity and shape that was hit by the ray. The `entry` and `exit` points are the points on the perimeter of the shape where the ray enters and exits the shape, respectively. If the ray starts or ends inside the shape, they are the start or end point of the ray. The `entryTime` and `exitTime` values are the normalized times of entry and exit along the ray's path:
- If the ray is finite (`Ray` class), `entryTime` and `exitTime` are in the range [0, 1], where 0 is the start point of the ray and 1 is its end point.
- If the ray is infinite (`InfiniteRay` class), `entryTime` and `exitTime` are in the range [0, +∞), where 0 is the start point of the ray and 1 is one length of `direction` away from it. They are distances if `direction` has length 1.

### Narrow phase functions

The functions the registry uses to test pairs of shapes are public too, for shapes you keep outside a registry: include `<colli2de/Collision.hpp>` and `<colli2de/Raycast.hpp>`. Every function takes each shape with its own world transform, and works on any pair of `Circle`, `Capsule`, `Segment` and `Polygon`.

- `Manifold collide(shapeA, transformA, shapeB, transformB)`: the contact manifold, whose normal points from shape A to shape B. `manifold.isColliding()` is false when the shapes do not touch.
- `bool areColliding(shapeA, transformA, shapeB, transformB)`: whether the shapes touch, faster than computing the manifold.
- `std::optional<SweepManifold> sweep(movingShape, startTransform, endTransform, targetShape, targetTransform)`: moves the first shape from its start to its end transform and returns the first fraction of the motion at which it touches the target, with the manifold at that point. An overload moves both shapes, each with its own start and end transforms, and another sweeps a shape against a `Ray` or an `InfiniteRay`.
- `bool sweepAreColliding(...)`: the same overloads as `sweep`, returning only whether the shapes touch during the motion.
- `std::optional<std::pair<float, float>> raycast(shape, transform, ray)`: the entry and exit times of a `Ray` or an `InfiniteRay` through the shape, measured as for `RaycastHit`.

```cpp
const c2d::Circle ball{c2d::Vec2{0.0f, 0.0f}, 0.5f};
const c2d::Polygon box = c2d::makeRectangle(c2d::Vec2{0.0f, 0.0f}, 1.0f, 1.0f);

const c2d::Manifold manifold = c2d::collide(ball, c2d::Transform(c2d::Vec2{1.2f, 0.0f}), box, c2d::Transform{});
if (manifold.isColliding())
    std::println("Push the ball by {} along {}", -manifold.points[0].separation, -manifold.normal);
```

### Basic types

#### Vec2

The `Vec2` class represents a 2D vector and provides methods for common vector operations such as addition, subtraction, dot product, cross product, normalization, and interpolation. It is defined as follows:

```cpp
class Vec2
{
public:
    float x{0};
    float y{0};

    constexpr Vec2() : Vec2(0, 0) {}
    constexpr Vec2(float x, float y) : x(x), y(y) {}

    std::string toString() const;

    constexpr float length() const;
    constexpr float inverseLength() const;
    constexpr float lengthSqr() const;

    constexpr Vec2 interpolate(Vec2 other, float percentage) const;
    constexpr float dot(Vec2 other) const;
    constexpr float cross(Vec2 other) const;

    constexpr Vec2 normalize() const;
    static constexpr Vec2 normalized(float x, float y);

    constexpr float getBigger() const;
    constexpr Vec2 abs() const;
};
```

#### Rotation

The `Rotation` class represents a rotation in radians and provides methods to rotate a vector, compute the inverse rotation, and rotate a vector by the inverse rotation. Positive angles are counter-clockwise when the Y axis points up. It is defined as follows:

```cpp
struct Rotation
{
    float angleRadians = 0.0f;
    float sin = 0.0f;
    float cos = 1.0f;

    constexpr Rotation() = default;
    constexpr Rotation(float angleRadians);
    constexpr Rotation(float sin, float cos);

    // Rotate a vector
    constexpr Vec2 apply(Vec2 vec) const;

    constexpr Rotation inverse() const;
    constexpr Vec2 inverse(Vec2 vec) const;
};
```

#### Transform

The `Transform` class represents a transformation in 2D space, consisting of a translation (position) and a rotation. It provides methods to apply the transformation to a vector, convert a vector to local coordinates, and construct transformations from various parameters. It is defined as follows:

```cpp
using Translation = Vec2; // Alias for translation, which is a 2D vector

struct Transform
{
    Translation translation{};
    Rotation rotation{};

    constexpr Transform() = default;
    constexpr Transform(Translation translation);
    constexpr Transform(Translation translation, float angleRadians);
    constexpr Transform(Translation translation, Rotation rotation);

    // Transform a vector (rotate then translate)
    constexpr Vec2 apply(Vec2 vec) const;

    constexpr Vec2 toLocal(Vec2 vec) const;
};
```

#### Ray

The `Ray` class represents a finite ray in 2D space, defined by its start and end points. It is used for ray casting queries and is defined as follows:

```cpp
struct Ray
{
    Vec2 start;
    Vec2 end;
};
```

#### InfiniteRay

The `InfiniteRay` class represents an infinite ray in 2D space, defined by its start point and direction. It is used for ray casting queries and is defined as follows:

```cpp
struct InfiniteRay
{
    Vec2 start;
    Vec2 direction;
};
```

#### BodyType

The `BodyType` enum defines the types of bodies that can be created in the registry. It is used to specify how an entity responds to collisions and is defined as follows:

```cpp
enum class BodyType : uint8_t
{
    Static = 0,
    Dynamic,
    Bullet
};
```

See the [Body Types](#body-types) section for more details on each BodyType.


## Collision Filtering

Colli2De supports collision filtering through the use of category and mask bits. Each shape can be assigned a category bitmask and a mask bitmask when added to an entity. This allows you to control which shapes can collide with each other.

### Category Bits

Category bits are used to define the type of a shape. For example, you might have categories for player, enemy, and environment shapes. Each shape can belong to one or more categories.  
Colli2De defines `BitMaskType` as `uint64_t`, allowing you to use up to 64 different categories. You can define your own categories using bitwise operations, such as:

```cpp
constexpr c2d::BitMaskType PLAYER_CATEGORY      = 1 << 0; // 00001
constexpr c2d::BitMaskType ENEMY_CATEGORY       = 1 << 1; // 00010
constexpr c2d::BitMaskType ENVIRONMENT_CATEGORY = 1 << 2; // 00100
constexpr c2d::BitMaskType WEAPON_CATEGORY      = 1 << 3; // 01000
constexpr c2d::BitMaskType SHIELD_CATEGORY      = 1 << 4; // 10000
```

A shape can belong to multiple categories by combining the category bits using bitwise OR:

```cpp
constexpr c2d::BitMaskType WEAPON_AND_SHIELD_CATEGORY = WEAPON_CATEGORY | SHIELD_CATEGORY; // 11000
```

By default, the category bits are set to `1ull` if not specified.

### Mask Bits

Mask bits are used to define which categories a shape can collide with. For example, an enemy shape might only collide with player shapes and environment shapes, but not with other enemy shapes.
The mask bits are also defined as `BitMaskType`, and you can use bitwise operations to define them, such as:

```cpp
constexpr c2d::BitMaskType PLAYER_MASK = ~0ull; // Collides with all categories
constexpr c2d::BitMaskType ENEMY_MASK  = PLAYER_CATEGORY | ENVIRONMENT_CATEGORY; // Collides with player and environment categories
```

It's enough for one shape's mask bits to have one bit set in common with the other shape's category bits for a collision to occur, even if according to the other shape's mask bits the collision is not allowed.  
Mask bits are set to `~0ull` (all bits set) by default, meaning that the shape can collide with all categories unless specified otherwise.  
Ray casting and overlap queries take mask bits too: only the shapes whose category bits match them can be found. The masks of the shapes themselves are ignored.  

```cpp
c2d::Ray ray{
    .start = c2d::Vec2{0.0f, 0.0f},
    .end = c2d::Vec2{1.0f, 1.0f}
};

// Cast a ray against all shapes that can be hit by the ray and belong to the ENEMY category
const auto hits = registry.rayCast(ray, ENEMY_CATEGORY);
```


## Behind the Scenes

Colli2De uses a broad-phase collision detection algorithm to quickly eliminate pairs of entities that are not colliding, followed by a narrow-phase collision detection algorithm to compute the actual collisions.  

The trees described in this section live in the `c2d::detail` namespace, under `include/colli2de/internal`: they are installed because the `Registry` templates need them, but they are not part of the public API and may change in any release. The narrow phase functions are public, see [Narrow phase functions](#narrow-phase-functions).  

### Collision Detection Flow (Partitioned Registry)

1. **Entity creation**:
    - The entity is stored in a hash map, using the entity ID as the key.
2. **Shape addition**:
    - The shape is stored in a list shared by the whole registry, together with its AABB (Axis-Aligned Bounding Box). The entity only keeps the IDs of its shapes.
    - The AABB is added to the `BroadPhaseTree` of the entity's BodyType: there is one for static, one for dynamic and one for bullet entities.
3. **Entity movement**:
    - The entity's position and rotation are updated in the registry.
    - The AABB of each shape is updated, and moved inside its `BroadPhaseTree`.
    - For bullet entities, the AABB covers the entire movement path of the shape, allowing for swept collision detection.
4. **Collision detection**:
    - The broad phase searches the trees for pairs of shapes whose AABBs overlap: dynamic shapes against static and dynamic ones, and bullet shapes against static, dynamic and bullet ones.
    - For each pair, the narrow phase:
        - Skips shapes of the same entity, inactive shapes and pairs excluded by the category and mask bits.
        - Checks if the shapes actually touch and, if so, computes the collision manifold and stores it in an `EntityCollision` structure.
        - For bullet entities, checks for collisions at multiple positions along the movement path (swept collision detection).

### Collision Detection Flow (Non-Partitioned Registry)

The collision detection flow for a non-partitioned registry is exactly the same as for a partitioned registry, but each BodyType has a single `DynamicBVH` instance instead of a `BroadPhaseTree` containing multiple `DynamicBVH` instances.

### DynamicBVH

The `DynamicBVH` class is a dynamic bounding volume hierarchy (BVH) that efficiently manages AABBs and allows for very fast collision queries. The BVH is used for broad-phase collision detection, allowing the registry to quickly eliminate pairs of entities that are not colliding based on their AABBs.
This structure is designed to be automatically rebalanced, and to support fattening and displacement of the bounding boxes to allow for fast movement of entities without causing excessive updates to the BVH.  
[Read more](https://box2d.org/files/ErinCatto_DynamicBVH_Full.pdf) about the dynamic BVH structure described by Erin Catto, the creator of Box2D.

### Broad phase tree

The `BroadPhaseTree` class wraps many DynamicBVH instances, partitioning the scene into smaller regions for more efficient collision detection. Like the `DynamicBVH`, it manages AABBs, it allows for fast collision queries and is used for broad-phase collision detection.  
It can be constructed specifying the `cellSize`, which defines the size of each cell in the grid for spatial partitioning. The `BroadPhaseTree` automatically partitions the scene into cells, allowing for fast collision queries within each cell. The default `cellSize` is 120 (pixels).

### Narrow phase

The narrow-phase collision detection is performed only for pairs of entities that are potentially colliding, i.e., shapes whose AABBs overlap. The collision manifold is computed from the closest points of the shapes, or using the separating axis theorem (SAT) when polygons overlap. Responding to the collision is left to your application, based on the manifold.


## License

Colli2De is distributed under the terms of the MIT license. See the [LICENSE](LICENSE) file for details.
