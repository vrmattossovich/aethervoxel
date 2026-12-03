cmake_minimum_required(VERSION 3.16)
project(AVCoreMathTests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(av_core_math_tests main.cpp)
target_include_directories(av_core_math_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/../../Plugins/AVCore/Source/AVCore/Public)

# Strict warnings: the pure layer must compile cleanly under every UE toolchain.
if(MSVC)
	target_compile_options(av_core_math_tests PRIVATE /W4 /WX /fp:precise)
else()
	target_compile_options(av_core_math_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror -ffp-contract=off)
endif()

enable_testing()
add_test(NAME av_core_math_tests COMMAND av_core_math_tests)
