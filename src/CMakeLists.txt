include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(IncludePackageWithFallback)

find_package(Threads REQUIRED)

# Include required packages
include_package_with_fallback(
    tsl-robin-map
    robin-map
    "https://github.com/Tessil/robin-map.git"
    1.4.0
    USE_LOCAL_ROBIN_MAP
)
if (USE_LOCAL_ROBIN_MAP)
    get_target_property(ROBIN_MAP_INCLUDE_DIRECTORIES tsl::robin_map INTERFACE_INCLUDE_DIRECTORIES)
else()
    set(ROBIN_MAP_INCLUDE_DIRECTORIES ${tsl-robin-map_SOURCE_DIR}/include)
endif()

if (C2D_USE_CEREAL)
    message(STATUS "Cereal serialization support enabled")

    include_package_with_fallback(
        cereal
        cereal
        "https://github.com/USCiLab/cereal.git"
        1.3.2
        USE_LOCAL_CEREAL
        JUST_INSTALL_CEREAL ON
    )
    if (NOT USE_LOCAL_CEREAL)
        set(CEREAL_TARGET cereal)
    endif()
endif()

# ---- Gather source files (.cpp) ----
file(GLOB_RECURSE SOURCES ${PROJECT_SOURCE_DIR}/src/*.cpp)

# ---- Gather header files ----
file(GLOB_RECURSE HEADERS ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/*.hpp)

# ---- Add library ----
if(APPLE)
    add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})
else()
    add_library(${PROJECT_NAME} STATIC ${SOURCES} ${HEADERS})
endif()
set(CMAKE_DEBUG_POSTFIX "d")

if (C2D_USE_CEREAL)
    target_compile_definitions(${PROJECT_NAME} PUBLIC C2D_USE_CEREAL)
    target_link_libraries(${PROJECT_NAME}
        PUBLIC
        cereal::cereal
    )
endif()

# The headers of robin-map are installed next to the ones of the library, so the installed package does not need it
target_link_libraries(${PROJECT_NAME}
    PUBLIC
    $<BUILD_INTERFACE:tsl::robin_map>
    Threads::Threads
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_23)

# The registry is a template: its assertions are compiled by the code that uses it
target_compile_definitions(${PROJECT_NAME} PUBLIC $<$<CONFIG:Debug>:C2D_ENABLE_ASSERTS>)

set_target_properties(${PROJECT_NAME} PROPERTIES DEBUG_POSTFIX ${CMAKE_DEBUG_POSTFIX})
set_target_properties(${PROJECT_NAME} PROPERTIES
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
)

if(C2D_ENABLE_LTO)
    message(STATUS "IPO / LTO enabled")
    set_property(TARGET ${PROJECT_NAME} PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
endif()

# ---- Include directories ----
target_include_directories(${PROJECT_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>     # during build
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>     # after install
    PRIVATE
        ${PROJECT_SOURCE_DIR}/src
)

if (MSVC)
	if (BUILD_SHARED_LIBS)
		# this is needed by DLL users to import Colli2De symbols
		target_compile_definitions(${PROJECT_NAME} INTERFACE ${PROJECT_NAME}_DLL)
	endif()

	# Warnings
    target_compile_options(${PROJECT_NAME} PRIVATE /W4)

	if (${CMAKE_CXX_COMPILER_ID} STREQUAL "Clang")
		target_compile_options(${PROJECT_NAME} PRIVATE -Wmissing-prototypes)
	endif()
else()
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

if (C2D_WARNINGS_AS_ERRORS)
    target_compile_options(${PROJECT_NAME} PRIVATE $<IF:$<CXX_COMPILER_ID:MSVC>,/WX,-Werror>)
endif()

# ---- Installation ----

# Install the headers to include/colli2de, internal ones included: the public headers include them
install(
    DIRECTORY ${PROJECT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    FILES_MATCHING PATTERN "*.hpp"
)

# Install robin-map headers (dependency of colli2de)
foreach(ROBIN_MAP_INCLUDE_DIRECTORY ${ROBIN_MAP_INCLUDE_DIRECTORIES})
    install(
        DIRECTORY ${ROBIN_MAP_INCLUDE_DIRECTORY}/tsl
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
        FILES_MATCHING PATTERN "robin_*.h"
    )
endforeach()

# Install cereal headers when it is exported with the library
if (CEREAL_TARGET)
    install(
        DIRECTORY ${cereal_SOURCE_DIR}/include/cereal
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    )
endif()

# Install library
install(
    TARGETS ${PROJECT_NAME} ${CEREAL_TARGET}
    EXPORT ${PROJECT_NAME}Targets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

# Install CMake config
set(COLLI2DE_CMAKE_DIRECTORY "${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}")
install(
    EXPORT ${PROJECT_NAME}Targets
    NAMESPACE ${PROJECT_NAME}::
    DESTINATION "${COLLI2DE_CMAKE_DIRECTORY}"
)

configure_package_config_file(
    "${PROJECT_SOURCE_DIR}/cmake/colli2deConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake"
    INSTALL_DESTINATION "${COLLI2DE_CMAKE_DIRECTORY}"
)
# Before 1.0, a new minor version can break the API
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMinorVersion
)
install(
    FILES
        "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake"
    DESTINATION "${COLLI2DE_CMAKE_DIRECTORY}"
)
