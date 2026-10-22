# SPDX-FileCopyrightText: 2026 Smart Robotics Lab, Imperial College London, Technical University of Munich
# SPDX-License-Identifier: CC0-1.0

cmake_minimum_required(VERSION 3.10...3.31)

add_executable(octree-iterator-unittest octree_iterator_unittest.cpp)
target_compile_options(octree-iterator-unittest PRIVATE ${SE_PRIVATE_CXX_FLAGS})
target_link_libraries(octree-iterator-unittest PRIVATE SRL::Supereight2 gtest_main)
add_test(NAME octree-iterator-unittest COMMAND octree-iterator-unittest)
