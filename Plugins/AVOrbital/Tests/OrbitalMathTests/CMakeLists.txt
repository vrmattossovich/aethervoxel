cmake_minimum_required(VERSION 3.16)
project(AVOrbitalMathTests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(av_orbital_math_tests main.cpp)
target_include_directories(av_orbital_math_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/../../Source/AVOrbital/Public
	${CMAKE_CURRENT_SOURCE_DIR}/../../../AVCore/Source/AVCore/Public)

# Same strict flags as Tools/CoreMathTests: the pure layer must compile cleanly everywhere.
if(MSVC)
	target_compile_options(av_orbital_math_tests PRIVATE /W4 /WX /fp:precise)
else()
	target_compile_options(av_orbital_math_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror -ffp-contract=off)
endif()

enable_testing()
add_test(NAME av_orbital_math_tests COMMAND av_orbital_math_tests)
