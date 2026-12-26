cmake_minimum_required(VERSION 3.16)
project(AVPlanetGenTests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(AV_INCLUDES
	${CMAKE_CURRENT_SOURCE_DIR}/../../Plugins/AVCore/Source/AVCore/Public
	${CMAKE_CURRENT_SOURCE_DIR}/../../Plugins/AVPlanetGen/Source/AVPlanetGen/Public)

add_executable(av_planetgen_tests main.cpp)
add_executable(av_planetgen_preview preview.cpp)
# Sphere-traced views of ruin sites (not a test; a look at what AVVoxel will mesh).
add_executable(av_planetgen_ruins ruins_preview.cpp)
find_package(Threads REQUIRED)
target_link_libraries(av_planetgen_ruins PRIVATE Threads::Threads)
# Same tests with the SIMD paths compiled out: the golden hashes must not change.
add_executable(av_planetgen_tests_scalar main.cpp)
target_compile_definitions(av_planetgen_tests_scalar PRIVATE AV_PG_NO_SIMD=1)

# The home planet's terrain map, tested where it lies.
foreach(T av_planetgen_tests av_planetgen_tests_scalar)
	target_compile_definitions(${T} PRIVATE AV_HOME_MAP="${CMAKE_CURRENT_SOURCE_DIR}/../../Content/AVPlanets/Aster.avmap" $<$<CXX_COMPILER_ID:MSVC>:_CRT_SECURE_NO_WARNINGS>)
endforeach()
# Packs a map for the game: Tools/PlanetMap/README.md.
add_executable(av_map_bake ../PlanetMap/av_map_bake.cpp)

foreach(T av_map_bake av_planetgen_tests av_planetgen_tests_scalar av_planetgen_preview av_planetgen_ruins)
	target_include_directories(${T} PRIVATE ${AV_INCLUDES})
	# Determinism: no FMA contraction, no fast-math. Golden hashes depend on it.
	if(MSVC)
		target_compile_options(${T} PRIVATE /W4 /WX /fp:precise)
		# The preview tool writes files with fopen; the CRT's *_s variants are not portable.
		target_compile_definitions(${T} PRIVATE _CRT_SECURE_NO_WARNINGS)
	else()
		target_compile_options(${T} PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror -ffp-contract=off)
	endif()
endforeach()

enable_testing()
add_test(NAME av_planetgen_tests COMMAND av_planetgen_tests)
add_test(NAME av_planetgen_tests_scalar COMMAND av_planetgen_tests_scalar)
