#pragma once

#include "Shader.h"
#include "SimulationMetrics.h"

#include <glad/glad.h>

#include <array>
#include <vector>

class GpuFluidSolver {
public:
    using Diagnostics = FlowDiagnostics;

    GpuFluidSolver(int width, int height);
    ~GpuFluidSolver();

    GpuFluidSolver(const GpuFluidSolver&) = delete;
    GpuFluidSolver& operator=(const GpuFluidSolver&) = delete;

    void Step(float deltaTime);
    void InitObstacle();
    void SetObstacleMask(const std::vector<float>& mask);

    int GetWidth() const { return m_Width; }
    int GetHeight() const { return m_Height; }
    float GetCellSizeX() const { return m_CellSizeX; }
    float GetCellSizeY() const { return m_CellSizeY; }
    const Diagnostics& GetDiagnostics() const { return m_Diagnostics; }
    const ForceDiagnostics& GetForceDiagnostics() const { return m_ForceDiagnostics; }

    GLuint GetVelocityTexture() const { return m_Velocity[0]; }
    GLuint GetPressureTexture() const { return m_Pressure[0]; }
    GLuint GetDyeTexture() const { return m_Dye[0]; }
    GLuint GetSolidMaskTexture() const { return m_SolidMaskTexture; }

    float m_Viscosity = 0.000133f;
    float m_Diffusion = 0.0f;
    float m_InflowVelocity = 1.6f;
    float m_DyeDecay = 0.01f;
    float m_ReferenceDensity = 1.0f;
    float m_ReferenceLength = 0.25f;
    int m_DiagnosticsUpdateInterval = 10;
    bool m_FrontalSource = false;
    int m_Iterations = 40;

private:
    enum class TextureFormat {
        Scalar,
        Velocity,
        Vec4
    };

    void InitRenderData();
    void InitTextures();
    void InitFramebuffers();
    void LoadShaders();
    void DestroyResources();
    GLuint CreateTexture(TextureFormat format, GLint filter = GL_LINEAR) const;
    GLuint CreateSizedTexture(TextureFormat format, int width, int height, GLint filter = GL_LINEAR) const;
    void ClearScalar(GLuint texture, float value);
    void ClearVelocity(GLuint texture, float x, float y);
    void RenderToTexture(GLuint texture, Shader& shader);
    void InitReductionTextures();
    void ApplyVelocityBoundaries();
    void ApplyScalarBoundaries(GLuint (&textures)[2]);
    void ApplyPressureBoundaries();
    void ComputeForceEstimates();
    void ComputeDiagnostics(float deltaTime);
    void RenderReduction(GLuint source, GLuint destination, int sourceWidth, int sourceHeight, int destinationWidth, int destinationHeight);
    void CopyVelocity(GLuint sourceTexture, GLuint targetTexture);
    void CopyScalar(GLuint sourceTexture, GLuint targetTexture);
    void DrawFullscreenQuad() const;
    void Swap(GLuint (&textures)[2]);
    void BindCommonUniforms(Shader& shader, float deltaTime);
    void BindTexture(Shader& shader, const char* name, GLuint texture, GLint unit);
    void DiffuseVelocity(float deltaTime);
    void ProjectVelocity(float deltaTime);
    void AdvectVelocity(float deltaTime);
    void ApplySources(float deltaTime);
    void DiffuseDye(float deltaTime);
    void AdvectDye(float deltaTime);
    void ComputeDivergence();
    void SolvePressure();
    void SubtractPressureGradient(float deltaTime);
    void UpdateReducedMetricsIfNeeded(float deltaTime);

private:
    int m_Width = 0;
    int m_Height = 0;
    int m_Size = 0;
    int m_FluidCellCount = 1;
    float m_DomainWidth = 1.0f;
    float m_DomainHeight = 1.0f;
    float m_CellSizeX = 1.0f;
    float m_CellSizeY = 1.0f;
    int m_FrameIndex = 0;

    Diagnostics m_Diagnostics;
    ForceDiagnostics m_ForceDiagnostics;

    GLuint m_QuadVAO = 0;
    GLuint m_QuadVBO = 0;
    GLuint m_FBO = 0;

    GLuint m_Velocity[2] = { 0, 0 };
    GLuint m_Pressure[2] = { 0, 0 };
    GLuint m_Dye[2] = { 0, 0 };
    GLuint m_VelocitySourceTexture = 0;
    GLuint m_DyeSourceTexture = 0;
    GLuint m_DivergenceTexture = 0;
    GLuint m_SolidMaskTexture = 0;
    GLuint m_ForceTexture = 0;
    GLuint m_ReductionTextures[2] = { 0, 0 };
    GLuint m_DiagnosticsTexture = 0;
    GLuint m_DiagnosticsReductionTextures[2] = { 0, 0 };
    int m_ReductionWidth = 1;
    int m_ReductionHeight = 1;

    Shader m_ClearScalarShader;
    Shader m_ClearVelocityShader;
    Shader m_ApplyVelocityBoundariesShader;
    Shader m_ApplyScalarBoundariesShader;
    Shader m_ApplyPressureBoundariesShader;
    Shader m_CopyVelocityShader;
    Shader m_CopyScalarShader;
    Shader m_DiffuseVelocityShader;
    Shader m_DiffuseScalarShader;
    Shader m_DivergenceShader;
    Shader m_PressureJacobiShader;
    Shader m_SubtractGradientShader;
    Shader m_AdvectVelocityShader;
    Shader m_AdvectScalarShader;
    Shader m_ApplySourcesShader;
    Shader m_ForceShader;
    Shader m_ReduceSumShader;
    Shader m_DiagnosticsShader;
    Shader m_ReduceDiagnosticsShader;
};
