#pragma once

#include "Shader.h"

#include <glad/glad.h>

class GpuFluidSolver3D;

class Renderer3D {
public:
    enum class DisplayMode {
        Dye = 0,
        Pressure = 1
    };

    Renderer3D();
    ~Renderer3D();

    Renderer3D(const Renderer3D&) = delete;
    Renderer3D& operator=(const Renderer3D&) = delete;

    void DrawSlice(const GpuFluidSolver3D& solver);

    DisplayMode m_DisplayMode = DisplayMode::Dye;
    int m_SliceAxis = 2;
    float m_SliceOffset = 0.5f;
    float m_Intensity = 3.0f;

private:
    void InitRenderData();
    void CreateShaders();

private:
    GLuint m_QuadVAO = 0;
    GLuint m_QuadVBO = 0;
    Shader m_SliceShader;
};
