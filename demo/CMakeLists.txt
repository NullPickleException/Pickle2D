
#*****************************************************************************
# Pickle2D Demo
#*****************************************************************************

add_executable(Pickle2D_Demo
    main.cpp
    Application.cpp

    # Graphics
    Graphics/Shader.cpp
    Graphics/Mesh.cpp
    Graphics/Renderer.cpp
)

target_include_directories(Pickle2D_Demo PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(Pickle2D_Demo PRIVATE
    Pickle2D::Pickle2D
    glfw
    glad
    glm::glm
    OpenGL::GL
    stb_image
)

# ========================================================================================
# Runtime Assets
# ========================================================================================

add_custom_command(TARGET Pickle2D_Demo POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        ${PROJECT_SOURCE_DIR}/assets
        $<TARGET_FILE_DIR:Pickle2D_Demo>/assets
)
