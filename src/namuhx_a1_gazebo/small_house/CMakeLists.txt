cmake_minimum_required(VERSION 3.16)
project(a1_small_house LANGUAGES CXX)

set(A1_PACKAGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../namuhx_a1_gazebo" CACHE PATH "namuhx_a1_gazebo package")

find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_library(a1_drive_guard SHARED "${A1_PACKAGE_DIR}/simulation/small_house/plugins/drive_guard.cc")
target_compile_features(a1_drive_guard PRIVATE cxx_std_17)
target_link_libraries(a1_drive_guard PRIVATE gz-sim8::gz-sim8 gz-transport13::core)

add_library(pedestrian SHARED "${A1_PACKAGE_DIR}/simulation/small_house/pedestrian.cc")
target_compile_features(pedestrian PRIVATE cxx_std_17)
