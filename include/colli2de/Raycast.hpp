#pragma once

#include <colli2de/Ray.hpp>
#include <colli2de/Shapes.hpp>
#include <colli2de/Transform.hpp>

#include <optional>
#include <utility>

namespace c2d
{

// Each raycast returns the entry and exit times of the ray through the shape, or nothing when the ray misses it. A
// time is a fraction of the way from the start to the end of a Ray, or a multiple of the direction of an InfiniteRay

std::optional<std::pair<float, float>> raycast(const Circle& circle, Transform transform, Ray ray);

std::optional<std::pair<float, float>> raycast(const Circle& circle, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> raycast(const Capsule& capsule, Transform transform, Ray ray);

std::optional<std::pair<float, float>> raycast(const Capsule& capsule, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> raycast(const Segment& segment, Transform transform, Ray ray);

std::optional<std::pair<float, float>> raycast(const Segment& segment, Transform transform, InfiniteRay ray);

std::optional<std::pair<float, float>> raycast(const Polygon& polygon, Transform transform, Ray ray);

std::optional<std::pair<float, float>> raycast(const Polygon& polygon, Transform transform, InfiniteRay ray);

} // namespace c2d
