#include <colli2de/Registry.hpp>

int main()
{
    c2d::Registry<int, c2d::PartitioningMethod::Grid> registry;
    registry.createEntity(1, c2d::BodyType::Static);
    registry.addShape(1, c2d::makeRectangle(c2d::Vec2{0.0f, 0.0f}, 1.0f, 1.0f));
    registry.createEntity(2, c2d::BodyType::Dynamic);
    registry.addShape(2, c2d::Circle{c2d::Vec2{0.0f, 0.0f}, 1.0f});
    return registry.getCollidingPairs().size() == 1 ? 0 : 1;
}
