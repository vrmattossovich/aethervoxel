cmake_minimum_required(VERSION 3.16)
project(AVVoxelTests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(av_voxel_tests main.cpp)
target_include_directories(av_voxel_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/../Source/AVVoxel/Public
	${CMAKE_CURRENT_SOURCE_DIR}/../../AVCore/Source/AVCore/Public)

# Same strictness as the AVCore pure layer: it must compile cleanly under every UE toolchain.
if(MSVC)
	target_compile_options(av_voxel_tests PRIVATE /W4 /WX /fp:precise /bigobj)
else()
	target_compile_options(av_voxel_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror -ffp-contract=off)
endif()

enable_testing()
add_test(NAME av_voxel_tests COMMAND av_voxel_tests)
