#pragma once

#include "FluidGrid3D.h"
#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

class GpuFluidSolver3D {
public:
    enum class ResolutionPreset {
        Low,
        Default,
        High
    };

    explicit GpuFluidSolver3D(ResolutionPreset preset = ResolutionPreset::Default);
    ~GpuFluidSolver3D();

    GpuFluidSolver3D(const GpuFluidSolver3D&) = delete;
    GpuFluidSolver3D& operator=(const GpuFluidSolver3D&) = delete;

    void Step(float deltaTime);
    void ResetPrimitiveObstacle();

    int GetWidth() const { return m_Grid.width; }
    int GetHeight() const { return m_Grid.height; }
    int GetDepth() const { return m_Grid.depth; }
    float GetCellSizeX() const { return m_Grid.dx; }
    float GetCellSizeY() const { return m_Grid.dy; }
    float GetCellSizeZ() const { return m_Grid.dz; }

    GLuint GetVelocityTexture() const { return m_Velocity[0]; }
    GLuint GetPressureTexture() const { return m_Pressure[0]; }
    GLuint GetDyeTexture() const { return m_Dye[0]; }
    GLuint GetSolidMaskTexture() const { return m_SolidMask; }

    float m_Viscosity = 0.000133f;
    float m_Diffusion = 0.0f;
    float m_InflowVelocity = 1.6f;
    float m_DyeDecay = 0.01f;
    int m_Iterations = 30;

private:
    enum class TextureFormat {
        Scalar,
        Vec4
    };

    static FluidGrid3D GridForPreset(ResolutionPreset preset);

    void LoadShaders();
    void InitTextures();
    void DestroyResources();
    GLuint CreateTexture(TextureFormat format, GLint filter = GL_LINEAR) const;
    void ClearScalar(GLuint texture, float value);
    void ClearVelocity(GLuint texture, const glm::vec3& value);
    void ApplySources(float deltaTime);
    void ApplyVelocityBoundaries();
    void ApplyScalarBoundaries(GLuint (&textures)[2]);
    void AdvectVelocity(float deltaTime);
    void AdvectDye(float deltaTime);
    void ComputeDivergence();
    void SolvePressure();
    void SubtractPressureGradient();
    void ProjectVelocity();
    void DispatchForVolume(const Shader& shader) const;
    void Swap(GLuint (&textures)[2]);

private:
    FluidGrid3D m_Grid;
    DispatchSize m_Dispatch;

    GLuint m_Velocity[2] = { 0, 0 };
    GLuint m_Pressure[2] = { 0, 0 };
    GLuint m_Dye[2] = { 0, 0 };
    GLuint m_Divergence = 0;
    GLuint m_SolidMask = 0;

    Shader m_ClearScalarShader;
    Shader m_ClearVelocityShader;
    Shader m_PrimitiveSphereMaskShader;
    Shader m_ApplySourcesShader;
    Shader m_ApplyVelocityBoundariesShader;
    Shader m_ApplyScalarBoundariesShader;
    Shader m_AdvectVelocityShader;
    Shader m_AdvectScalarShader;
    Shader m_DivergenceShader;
    Shader m_PressureJacobiShader;
    Shader m_SubtractGradientShader;
};
