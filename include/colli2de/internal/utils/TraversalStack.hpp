#pragma once

#include <algorithm>
#include <cstddef>
#include <memory>
#include <utility>

namespace c2d::detail
{

// LIFO stack for tree traversals: lives on the call stack for typical tree depths and only
// falls back to the heap for degenerate (very deep) trees.
template <typename T, std::size_t InlineCapacity = 128>
class TraversalStack
{
  public:
    TraversalStack() = default;
    TraversalStack(const TraversalStack&) = delete;
    TraversalStack& operator=(const TraversalStack&) = delete;

    void push(T value)
    {
        if (mSize == mCapacity) [[unlikely]]
            grow();
        mData[mSize++] = value;
    }

    T pop()
    {
        return mData[--mSize];
    }

    bool empty() const
    {
        return mSize == 0;
    }

  private:
    T mInlineStorage[InlineCapacity];
    std::unique_ptr<T[]> mHeapStorage;
    T* mData = mInlineStorage;
    std::size_t mSize = 0;
    std::size_t mCapacity = InlineCapacity;

    void grow()
    {
        const std::size_t newCapacity = mCapacity * 2;
        auto newStorage = std::make_unique_for_overwrite<T[]>(newCapacity);
        std::copy(mData, mData + mSize, newStorage.get());
        mHeapStorage = std::move(newStorage);
        mData = mHeapStorage.get();
        mCapacity = newCapacity;
    }
};

} // namespace c2d::detail
