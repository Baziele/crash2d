cmake_minimum_required(VERSION 3.22)
project(crash2d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# --- SFML 3, built from source per-platform (no vendored binaries needed) ---
include(FetchContent)
FetchContent_Declare(
  SFML
  GIT_REPOSITORY https://github.com/SFML/SFML.git
  GIT_TAG 3.0.2
  GIT_SHALLOW TRUE
)
# crash2d only uses Graphics/Window/System. Skipping Audio avoids needing
# OpenAL/Vorbis/FLAC dev packages on Linux; Network is unused too.
set(SFML_BUILD_AUDIO OFF)
set(SFML_BUILD_NETWORK OFF)
FetchContent_MakeAvailable(SFML)

# --- crash2d static library ---
file(GLOB_RECURSE CRASH2D_SOURCES CONFIGURE_DEPENDS src/*.cpp)
add_library(crash2d STATIC ${CRASH2D_SOURCES})
target_include_directories(crash2d PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(crash2d PUBLIC SFML::Graphics SFML::Window SFML::System)
if(MSVC)
  target_compile_options(crash2d PRIVATE /W4)
else()
  target_compile_options(crash2d PRIVATE -Wall -Wextra)
endif()

# --- examples (one executable per examples/<name>/main.cpp) ---
option(CRASH2D_BUILD_EXAMPLES "Build the example applications" ON)
if(CRASH2D_BUILD_EXAMPLES)
  file(GLOB EXAMPLE_MAINS CONFIGURE_DEPENDS examples/*/main.cpp)
  foreach(main_cpp ${EXAMPLE_MAINS})
    get_filename_component(example_dir ${main_cpp} DIRECTORY)
    get_filename_component(example_name ${example_dir} NAME)
    add_executable(${example_name} ${main_cpp})
    target_link_libraries(${example_name} PRIVATE crash2d)
  endforeach()
endif()
