cmake_minimum_required(VERSION 3.16)
project(bvh_broadphase LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

add_library(bvh_core STATIC
    src/scene.cpp
    src/brute_force.cpp
    src/pointer_bvh.cpp
    src/flat_bvh.cpp
    src/narrowphase.cpp
    src/sphere_physics.cpp
)

target_include_directories(bvh_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(MSVC)
    target_compile_options(bvh_core PUBLIC /W4 /permissive-)
else()
    target_compile_options(bvh_core PUBLIC -Wall -Wextra -Wpedantic)
endif()

add_executable(bvh_bench src/main_bench.cpp)
target_link_libraries(bvh_bench PRIVATE bvh_core)

add_executable(bvh_tests tests/test_bvh.cpp)
target_link_libraries(bvh_tests PRIVATE bvh_core)

add_executable(narrowphase_tests tests/test_narrowphase.cpp)
target_link_libraries(narrowphase_tests PRIVATE bvh_core)

add_executable(sphere_physics_tests tests/test_sphere_physics.cpp)
target_link_libraries(sphere_physics_tests PRIVATE bvh_core)

add_library(bvh_broadphase SHARED src/c_api.cpp)
target_compile_definitions(bvh_broadphase PRIVATE BVH_BUILD_DLL)
target_link_libraries(bvh_broadphase PRIVATE bvh_core)

enable_testing()
add_test(NAME bvh_unit_tests COMMAND bvh_tests)
