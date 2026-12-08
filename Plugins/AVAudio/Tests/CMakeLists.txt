cmake_minimum_required(VERSION 3.16)
project(AVAudioTests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(av_audio_tests main.cpp)
target_include_directories(av_audio_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/../Source/AVAudio/Public
	${CMAKE_CURRENT_SOURCE_DIR}/../../AVCore/Source/AVCore/Public)

if(MSVC)
	target_compile_options(av_audio_tests PRIVATE /W4 /WX /fp:precise /bigobj)
else()
	target_compile_options(av_audio_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror -ffp-contract=off)
endif()

enable_testing()
add_test(NAME av_audio_tests COMMAND av_audio_tests)
