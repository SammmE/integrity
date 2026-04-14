cmake_minimum_required(VERSION 3.21)

project(integrity VERSION 0.1.0 LANGUAGES CXX)

# Require C++20
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_CXX_EXTENSIONS OFF)

# --- Dependencies ---
find_package(fmt CONFIG REQUIRED)
find_package(raylib CONFIG REQUIRED)
find_package(glfw3 CONFIG REQUIRED)

# --- Executable ---
add_executable(${PROJECT_NAME} 
    src/artemis2.cpp
    src/gui.cpp
    src/main.cpp
    src/mission.cpp
    src/simulation.cpp
)

# --- Includes ---
target_include_directories(${PROJECT_NAME} PUBLIC 
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

# --- Linking ---
target_link_libraries(${PROJECT_NAME} PRIVATE 
    fmt::fmt
    raylib
    glfw
)
