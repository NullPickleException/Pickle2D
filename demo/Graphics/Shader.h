#pragma once

//****************************************************************************************
// Shader.h
//****************************************************************************************


#include <glad/gl.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <string>

class Shader
{
public:
    //========================================================================================
    // Constructor / Destructor
    //========================================================================================
    Shader(const char *vertexPath, const char *fragmentPath);
    ~Shader();

    //========================================================================================
    // Use/Activate the Shader
    //========================================================================================
    void use();

    //========================================================================================
    // Utility uniform functions
    //========================================================================================
    void SetBool(const std::string &name, bool value);
    void SetInt(const std::string &name, int value);
    void SetFloat(const std::string &name, float value);
    void SetVec2(const std::string &name, const glm::vec2 &value);
    void SetVec3(const std::string &name, const glm::vec3 &value);
    void SetVec4(const std::string &name, const glm::vec4 &value);
    void SetMat4(const std::string &name, const glm::mat4 &value);

public:
    //========================================================================================
    // the shader program ID
    //========================================================================================
    unsigned int ID = 0;
};
