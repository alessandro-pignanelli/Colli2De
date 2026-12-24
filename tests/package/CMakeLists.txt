# Uses the library as another project would, without setting a C++ standard: from an installed package, or from its
# sources when COLLI2DE_SOURCES is set
cmake_minimum_required(VERSION 3.22)
project(colli2dePackageTest LANGUAGES CXX)

if (COLLI2DE_SOURCES)
    add_subdirectory(${COLLI2DE_SOURCES} colli2de)
    add_library(colli2de::colli2de ALIAS colli2de)
else()
    find_package(colli2de 0.2 REQUIRED)
endif()

add_executable(PackageTest main.cpp)
target_link_libraries(PackageTest PRIVATE colli2de::colli2de)

enable_testing()
add_test(NAME PackageTest COMMAND PackageTest)
