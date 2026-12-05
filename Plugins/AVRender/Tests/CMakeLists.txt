cmake_minimum_required(VERSION 3.16)
project(AVRenderTests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(av_render_tests main.cpp)
target_include_directories(av_render_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/../Source/AVRender/Public
	${CMAKE_CURRENT_SOURCE_DIR}/../../AVCore/Source/AVCore/Public)

if(MSVC)
	target_compile_options(av_render_tests PRIVATE /W4 /WX /fp:precise)
else()
	target_compile_options(av_render_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror -ffp-contract=off)
endif()

enable_testing()
add_test(NAME av_render_tests COMMAND av_render_tests)
