#pragma once

#include <glad/glad.h>

#include <string>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>

class Shader
{
public:
    unsigned int ID;

    Shader() : ID(0) {}
    Shader(const char* vertexPath, const char* fragmentPath) : ID(0)
    {
        Load(vertexPath, fragmentPath);
    }

    void Load(const char* vertexPath, const char* fragmentPath)
    {
        const std::string vertexCode = ReadShaderFile(vertexPath, "VERTEX_SHADER");
        const std::string fragmentCode = ReadShaderFile(fragmentPath, "FRAGMENT_SHADER");
        const char* vShaderCode = vertexCode.c_str();
        const char* fShaderCode = fragmentCode.c_str();

        unsigned int vertex = 0;
        unsigned int fragment = 0;
        unsigned int program = 0;

        try {
            vertex = CompileShader(GL_VERTEX_SHADER, vShaderCode, "VERTEX");
            fragment = CompileShader(GL_FRAGMENT_SHADER, fShaderCode, "FRAGMENT");
            program = LinkProgram(vertex, fragment);
        } catch (...) {
            if (vertex != 0) {
                glDeleteShader(vertex);
            }
            if (fragment != 0) {
                glDeleteShader(fragment);
            }
            if (program != 0) {
                glDeleteProgram(program);
            }
            throw;
        }

        glDeleteShader(vertex);
        glDeleteShader(fragment);
        ReplaceProgram(program);
    }

    void LoadCompute(const char* computePath)
    {
#if defined(GL_VERSION_4_3)
        if (!GLAD_GL_VERSION_4_3) {
            throw std::runtime_error("Compute shaders are unavailable: OpenGL 4.3 or newer is required.");
        }
#else
        throw std::runtime_error("Compute shaders are unavailable: GLAD was generated without OpenGL 4.3 support.");
#endif

        const std::string computeCode = ReadShaderFile(computePath, "COMPUTE_SHADER");
        const char* cShaderCode = computeCode.c_str();
        unsigned int compute = 0;
        unsigned int program = 0;

        try {
            compute = CompileShader(GL_COMPUTE_SHADER, cShaderCode, "COMPUTE");
            program = LinkProgram(compute);
        } catch (...) {
            if (compute != 0) {
                glDeleteShader(compute);
            }
            if (program != 0) {
                glDeleteProgram(program);
            }
            throw;
        }

        glDeleteShader(compute);
        ReplaceProgram(program);
    }

    void use() const
    {
        glUseProgram(ID);
    }

    // Uniforms
    void setBool(const std::string &name, bool value) const
    {
        glUniform1i(glGetUniformLocation(ID, name.c_str()), (int)value);
    }

    void setInt(const std::string &name, int value) const
    {
        glUniform1i(glGetUniformLocation(ID, name.c_str()), value);
    }

    void setFloat(const std::string &name, float value) const
    {
        glUniform1f(glGetUniformLocation(ID, name.c_str()), value);
    }

    void setVec2(const std::string &name, const glm::vec2 &value) const
    {
        glUniform2fv(glGetUniformLocation(ID, name.c_str()), 1, &value[0]);
    }

    void setVec2(const std::string &name, float x, float y) const
    {
        glUniform2f(glGetUniformLocation(ID, name.c_str()), x, y);
    }

    void setIVec2(const std::string &name, int x, int y) const
    {
        glUniform2i(glGetUniformLocation(ID, name.c_str()), x, y);
    }

    void setIVec3(const std::string &name, int x, int y, int z) const
    {
        glUniform3i(glGetUniformLocation(ID, name.c_str()), x, y, z);
    }

    void setVec3(const std::string &name, const glm::vec3 &value) const
    {
        glUniform3fv(glGetUniformLocation(ID, name.c_str()), 1, &value[0]);
    }

    void setVec3(const std::string &name, float x, float y, float z) const
    {
        glUniform3f(glGetUniformLocation(ID, name.c_str()), x, y, z);
    }

    void setVec4(const std::string &name, const glm::vec4 &value) const
    {
        glUniform4fv(glGetUniformLocation(ID, name.c_str()), 1, &value[0]);
    }

    void setVec4(const std::string &name, float x, float y, float z, float w) const
    {
        glUniform4f(glGetUniformLocation(ID, name.c_str()), x, y, z, w);
    }

    void setMat2(const std::string &name, const glm::mat2 &mat) const
    {
        glUniformMatrix2fv(glGetUniformLocation(ID, name.c_str()), 1, GL_FALSE, &mat[0][0]);
    }

    void setMat3(const std::string &name, const glm::mat3 &mat) const
    {
        glUniformMatrix3fv(glGetUniformLocation(ID, name.c_str()), 1, GL_FALSE, &mat[0][0]);
    }

    void setMat4(const std::string &name, const glm::mat4 &mat) const
    {
        glUniformMatrix4fv(glGetUniformLocation(ID, name.c_str()), 1, GL_FALSE, &mat[0][0]);
    }

private:
    std::string ReadShaderFile(const char* path, const char* shaderType) const
    {
        std::ifstream shaderFile;
        shaderFile.exceptions(std::ifstream::failbit | std::ifstream::badbit);

        try {
            shaderFile.open(path);
            std::stringstream shaderStream;
            shaderStream << shaderFile.rdbuf();
            return shaderStream.str();
        } catch (const std::ifstream::failure& e) {
            throw std::runtime_error(std::string("ERROR::") + shaderType + "::FILE_NOT_SUCCESSFULLY_READ: " + path + " (" + e.what() + ")");
        }
    }

    unsigned int CompileShader(unsigned int shaderType, const char* shaderCode, const std::string& label) const
    {
        const unsigned int shader = glCreateShader(shaderType);
        if (shader == 0) {
            throw std::runtime_error("ERROR::SHADER_CREATION_FAILED of type: " + label);
        }

        glShaderSource(shader, 1, &shaderCode, NULL);
        glCompileShader(shader);

        int success;
        char infoLog[1024];
        glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
        if (!success) {
            glGetShaderInfoLog(shader, 1024, NULL, infoLog);
            glDeleteShader(shader);
            throw std::runtime_error("ERROR::SHADER_COMPILATION_ERROR of type: " + label + "\n" + infoLog);
        }

        return shader;
    }

    unsigned int LinkProgram(unsigned int shader) const
    {
        const unsigned int program = glCreateProgram();
        if (program == 0) {
            throw std::runtime_error("ERROR::PROGRAM_CREATION_FAILED");
        }

        glAttachShader(program, shader);
        glLinkProgram(program);
        CheckProgramLink(program);
        return program;
    }

    unsigned int LinkProgram(unsigned int firstShader, unsigned int secondShader) const
    {
        const unsigned int program = glCreateProgram();
        if (program == 0) {
            throw std::runtime_error("ERROR::PROGRAM_CREATION_FAILED");
        }

        glAttachShader(program, firstShader);
        glAttachShader(program, secondShader);
        glLinkProgram(program);
        CheckProgramLink(program);
        return program;
    }

    void CheckProgramLink(unsigned int program) const
    {
        int success;
        char infoLog[1024];
        glGetProgramiv(program, GL_LINK_STATUS, &success);
        if (!success) {
            glGetProgramInfoLog(program, 1024, NULL, infoLog);
            glDeleteProgram(program);
            throw std::runtime_error(std::string("ERROR::PROGRAM_LINKING_ERROR\n") + infoLog);
        }
    }

    void ReplaceProgram(unsigned int program)
    {
        if (ID != 0) {
            glDeleteProgram(ID);
        }
        ID = program;
    }
};
