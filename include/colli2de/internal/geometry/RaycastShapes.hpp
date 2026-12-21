#pragma once

#include <colli2de/Ray.hpp>
#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>

#include <optional>
#include <utility>

namespace c2d::detail
{

std::optional<std::pair<float, float>> raycast(const Circle& circle, Transform transform, Ray ray);

std::optional<std::pair<float, float>> raycast(const Circle& circle, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> raycast(const Capsule& capsule, Transform transform, Ray ray);

std::optional<std::pair<float, float>> raycast(const Capsule& capsule, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> raycast(const Segment& segment, Transform transform, Ray ray);

std::optional<std::pair<float, float>> raycast(const Segment& segment, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> raycast(const Polygon& polygon, Transform transform, Ray ray);

std::optional<std::pair<float, float>> raycast(const Polygon& polygon, Transform transform, InfiniteRay ray);



std::optional<std::pair<float, float>> sweepRaycast(const Circle& circle, Transform transform, Ray ray);

std::optional<std::pair<float, float>> sweepRaycast(const Circle& circle, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> sweepRaycast(const Capsule& capsule, Transform transform, Ray ray);

std::optional<std::pair<float, float>> sweepRaycast(const Capsule& capsule, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> sweepRaycast(const Segment& segment, Transform transform, Ray ray);

std::optional<std::pair<float, float>> sweepRaycast(const Segment& segment, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> sweepRaycast(const Polygon& polygon, Transform transform, Ray ray);

std::optional<std::pair<float, float>> sweepRaycast(const Polygon& polygon, Transform transform, InfiniteRay ray);

} // namespace c2d::detail
