
#*****************************************************************************
# Pickle2D
#*****************************************************************************

cmake_minimum_required(VERSION 3.20)

project(Pickle2D LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ========================================================================================
# Dependencies
# ========================================================================================

find_package(OpenGL REQUIRED)

add_subdirectory(thirdparty/glfw)
add_subdirectory(thirdparty/glm)

# ----------------------------------------------------------------------------------------
# GLAD
# ----------------------------------------------------------------------------------------

add_library(glad STATIC
    thirdparty/glad/build/src/gl.c
)

target_include_directories(glad PUBLIC
    thirdparty/glad/build/include
)

# ----------------------------------------------------------------------------------------
# STB Image
# ----------------------------------------------------------------------------------------

add_library(stb_image INTERFACE)

target_include_directories(stb_image INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/stb
)

target_compile_definitions(stb_image INTERFACE
    STB_IMAGE_IMPLEMENTATION
)

# ========================================================================================
# Project Targets
# ========================================================================================

add_subdirectory(src)
add_subdirectory(demo)
