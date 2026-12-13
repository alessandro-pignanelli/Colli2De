# Optional Box2D reference benchmarks: runs the Colli2De benchmark scenarios against Box2D v3
# so both libraries can be compared on the same data and machine.

include(FetchContent)

set(BOX2D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX2D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX2D_DOCS OFF CACHE BOOL "" FORCE)
set(BOX2D_VALIDATE OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    box2d
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG        v3.1.1
)
FetchContent_MakeAvailable(box2d)

add_executable(Box2DReferenceBenchmarks Box2DReferenceBenchmarks.cpp)

set_target_properties(Box2DReferenceBenchmarks PROPERTIES
    CXX_STANDARD 23
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)

target_link_libraries(Box2DReferenceBenchmarks PRIVATE box2d)
target_include_directories(Box2DReferenceBenchmarks PRIVATE ${CMAKE_SOURCE_DIR}/tests)
