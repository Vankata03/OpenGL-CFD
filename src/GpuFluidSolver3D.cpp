#include "GpuFluidSolver3D.h"

#include <utility>

namespace {
constexpr int WorkGroupX = 8;
constexpr int WorkGroupY = 8;
constexpr int WorkGroupZ = 4;
}

GpuFluidSolver3D::GpuFluidSolver3D(ResolutionPreset preset)
    : m_Grid(GridForPreset(preset)),
      m_Dispatch(CalculateDispatchSize(m_Grid.width, m_Grid.height, m_Grid.depth,
                                        WorkGroupX, WorkGroupY, WorkGroupZ))
{
    try {
        LoadShaders();
        InitTextures();

        ClearVelocity(m_Velocity[0], glm::vec3(0.0f));
        ClearVelocity(m_Velocity[1], glm::vec3(0.0f));
        ClearScalar(m_Pressure[0], 0.0f);
        ClearScalar(m_Pressure[1], 0.0f);
        ClearScalar(m_Dye[0], 0.0f);
        ClearScalar(m_Dye[1], 0.0f);
        ClearScalar(m_Divergence, 0.0f);
        ClearScalar(m_SolidMask, 0.0f);
        ResetPrimitiveObstacle();
    } catch (...) {
        DestroyResources();
        throw;
    }
}

GpuFluidSolver3D::~GpuFluidSolver3D()
{
    DestroyResources();
}

void GpuFluidSolver3D::Step(float deltaTime)
{
    AdvectVelocity(deltaTime);
    ApplySources(deltaTime);
    ProjectVelocity();
    AdvectDye(deltaTime);
    ApplyScalarBoundaries(m_Dye);
}

void GpuFluidSolver3D::ResetPrimitiveObstacle()
{
    m_PrimitiveSphereMaskShader.use();
    m_PrimitiveSphereMaskShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_PrimitiveSphereMaskShader.setVec3("center", 0.33f, 0.5f, 0.5f);
    m_PrimitiveSphereMaskShader.setFloat("radius", 0.12f);
    glBindImageTexture(0, m_SolidMask, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    DispatchForVolume(m_PrimitiveSphereMaskShader);
    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
}

FluidGrid3D GpuFluidSolver3D::GridForPreset(ResolutionPreset preset)
{
    constexpr float DomainWidth = 1.0f;
    constexpr float DomainHeight = 0.5f;
    constexpr float DomainDepth = 0.5f;

    switch (preset) {
    case ResolutionPreset::Low:
        return FluidGrid3D(64, 32, 32, DomainWidth, DomainHeight, DomainDepth);
    case ResolutionPreset::High:
        return FluidGrid3D(128, 64, 64, DomainWidth, DomainHeight, DomainDepth);
    case ResolutionPreset::Default:
    default:
        return FluidGrid3D(96, 48, 48, DomainWidth, DomainHeight, DomainDepth);
    }
}

void GpuFluidSolver3D::LoadShaders()
{
    m_ClearScalarShader.LoadCompute("src/Shaders/FluidSim3D/clear_scalar.comp");
    m_ClearVelocityShader.LoadCompute("src/Shaders/FluidSim3D/clear_velocity.comp");
    m_PrimitiveSphereMaskShader.LoadCompute("src/Shaders/FluidSim3D/primitive_sphere_mask.comp");
    m_ApplySourcesShader.LoadCompute("src/Shaders/FluidSim3D/apply_sources.comp");
    m_ApplyVelocityBoundariesShader.LoadCompute("src/Shaders/FluidSim3D/apply_velocity_boundaries.comp");
    m_ApplyScalarBoundariesShader.LoadCompute("src/Shaders/FluidSim3D/apply_scalar_boundaries.comp");
    m_AdvectVelocityShader.LoadCompute("src/Shaders/FluidSim3D/advect_velocity.comp");
    m_AdvectScalarShader.LoadCompute("src/Shaders/FluidSim3D/advect_scalar.comp");
    m_DivergenceShader.LoadCompute("src/Shaders/FluidSim3D/divergence.comp");
    m_PressureJacobiShader.LoadCompute("src/Shaders/FluidSim3D/pressure_jacobi.comp");
    m_SubtractGradientShader.LoadCompute("src/Shaders/FluidSim3D/subtract_gradient.comp");
}

void GpuFluidSolver3D::InitTextures()
{
    m_Velocity[0] = CreateTexture(TextureFormat::Vec4);
    m_Velocity[1] = CreateTexture(TextureFormat::Vec4);
    m_Pressure[0] = CreateTexture(TextureFormat::Scalar);
    m_Pressure[1] = CreateTexture(TextureFormat::Scalar);
    m_Dye[0] = CreateTexture(TextureFormat::Scalar);
    m_Dye[1] = CreateTexture(TextureFormat::Scalar);
    m_Divergence = CreateTexture(TextureFormat::Scalar);
    m_SolidMask = CreateTexture(TextureFormat::Scalar, GL_NEAREST);
}

void GpuFluidSolver3D::DestroyResources()
{
    glDeleteTextures(2, m_Velocity);
    glDeleteTextures(2, m_Pressure);
    glDeleteTextures(2, m_Dye);
    glDeleteTextures(1, &m_Divergence);
    glDeleteTextures(1, &m_SolidMask);

    m_Velocity[0] = 0;
    m_Velocity[1] = 0;
    m_Pressure[0] = 0;
    m_Pressure[1] = 0;
    m_Dye[0] = 0;
    m_Dye[1] = 0;
    m_Divergence = 0;
    m_SolidMask = 0;

    glDeleteProgram(m_ClearScalarShader.ID);
    glDeleteProgram(m_ClearVelocityShader.ID);
    glDeleteProgram(m_PrimitiveSphereMaskShader.ID);
    glDeleteProgram(m_ApplySourcesShader.ID);
    glDeleteProgram(m_ApplyVelocityBoundariesShader.ID);
    glDeleteProgram(m_ApplyScalarBoundariesShader.ID);
    glDeleteProgram(m_AdvectVelocityShader.ID);
    glDeleteProgram(m_AdvectScalarShader.ID);
    glDeleteProgram(m_DivergenceShader.ID);
    glDeleteProgram(m_PressureJacobiShader.ID);
    glDeleteProgram(m_SubtractGradientShader.ID);
    m_ClearScalarShader.ID = 0;
    m_ClearVelocityShader.ID = 0;
    m_PrimitiveSphereMaskShader.ID = 0;
    m_ApplySourcesShader.ID = 0;
    m_ApplyVelocityBoundariesShader.ID = 0;
    m_ApplyScalarBoundariesShader.ID = 0;
    m_AdvectVelocityShader.ID = 0;
    m_AdvectScalarShader.ID = 0;
    m_DivergenceShader.ID = 0;
    m_PressureJacobiShader.ID = 0;
    m_SubtractGradientShader.ID = 0;
}

GLuint GpuFluidSolver3D::CreateTexture(TextureFormat format, GLint filter) const
{
    GLuint texture = 0;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_3D, texture);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, filter);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, filter);

    const GLenum internalFormat = (format == TextureFormat::Vec4) ? GL_RGBA32F : GL_R32F;
    glTexStorage3D(GL_TEXTURE_3D, 1, internalFormat, m_Grid.width, m_Grid.height, m_Grid.depth);
    glBindTexture(GL_TEXTURE_3D, 0);

    return texture;
}

void GpuFluidSolver3D::ClearScalar(GLuint texture, float value)
{
    m_ClearScalarShader.use();
    m_ClearScalarShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_ClearScalarShader.setFloat("clearValue", value);
    glBindImageTexture(0, texture, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    DispatchForVolume(m_ClearScalarShader);
    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
}

void GpuFluidSolver3D::ClearVelocity(GLuint texture, const glm::vec3& value)
{
    m_ClearVelocityShader.use();
    m_ClearVelocityShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_ClearVelocityShader.setVec3("clearValue", value);
    glBindImageTexture(0, texture, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    DispatchForVolume(m_ClearVelocityShader);
    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
}

void GpuFluidSolver3D::ApplySources(float deltaTime)
{
    m_ApplySourcesShader.use();
    m_ApplySourcesShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_ApplySourcesShader.setFloat("inflowVelocity", m_InflowVelocity);
    m_ApplySourcesShader.setFloat("dyeDecay", m_DyeDecay);
    m_ApplySourcesShader.setFloat("deltaTime", deltaTime);

    glBindImageTexture(0, m_Velocity[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, m_Velocity[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    glBindImageTexture(2, m_Dye[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
    glBindImageTexture(3, m_Dye[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    glBindImageTexture(4, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    DispatchForVolume(m_ApplySourcesShader);

    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    glBindImageTexture(2, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
    glBindImageTexture(3, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    glBindImageTexture(4, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    Swap(m_Velocity);
    Swap(m_Dye);
}

void GpuFluidSolver3D::ApplyVelocityBoundaries()
{
    m_ApplyVelocityBoundariesShader.use();
    m_ApplyVelocityBoundariesShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_ApplyVelocityBoundariesShader.setFloat("inflowVelocity", m_InflowVelocity);

    glBindImageTexture(0, m_Velocity[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, m_Velocity[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    glBindImageTexture(2, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    DispatchForVolume(m_ApplyVelocityBoundariesShader);

    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    glBindImageTexture(2, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    Swap(m_Velocity);
}

void GpuFluidSolver3D::ApplyScalarBoundaries(GLuint (&textures)[2])
{
    m_ApplyScalarBoundariesShader.use();
    m_ApplyScalarBoundariesShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);

    glBindImageTexture(0, textures[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
    glBindImageTexture(1, textures[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    glBindImageTexture(2, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    DispatchForVolume(m_ApplyScalarBoundariesShader);

    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
    glBindImageTexture(1, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    glBindImageTexture(2, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    Swap(textures);
}

void GpuFluidSolver3D::AdvectVelocity(float deltaTime)
{
    m_AdvectVelocityShader.use();
    m_AdvectVelocityShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_AdvectVelocityShader.setVec3("cellSize", m_Grid.dx, m_Grid.dy, m_Grid.dz);
    m_AdvectVelocityShader.setFloat("deltaTime", deltaTime);

    glBindImageTexture(0, m_Velocity[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, m_Velocity[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    glBindImageTexture(2, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    DispatchForVolume(m_AdvectVelocityShader);

    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    glBindImageTexture(2, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    Swap(m_Velocity);
    ApplyVelocityBoundaries();
}

void GpuFluidSolver3D::AdvectDye(float deltaTime)
{
    m_AdvectScalarShader.use();
    m_AdvectScalarShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_AdvectScalarShader.setVec3("cellSize", m_Grid.dx, m_Grid.dy, m_Grid.dz);
    m_AdvectScalarShader.setFloat("deltaTime", deltaTime);

    glBindImageTexture(0, m_Dye[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
    glBindImageTexture(1, m_Dye[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    glBindImageTexture(2, m_Velocity[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(3, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    DispatchForVolume(m_AdvectScalarShader);

    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
    glBindImageTexture(1, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    glBindImageTexture(2, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(3, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    Swap(m_Dye);
}

void GpuFluidSolver3D::ComputeDivergence()
{
    m_DivergenceShader.use();
    m_DivergenceShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_DivergenceShader.setVec3("cellSize", m_Grid.dx, m_Grid.dy, m_Grid.dz);

    glBindImageTexture(0, m_Velocity[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, m_Divergence, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    glBindImageTexture(2, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    DispatchForVolume(m_DivergenceShader);

    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    glBindImageTexture(2, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
}

void GpuFluidSolver3D::SolvePressure()
{
    for (int i = 0; i < m_Iterations; i++) {
        m_PressureJacobiShader.use();
        m_PressureJacobiShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
        m_PressureJacobiShader.setVec3("cellSize", m_Grid.dx, m_Grid.dy, m_Grid.dz);

        glBindImageTexture(0, m_Pressure[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
        glBindImageTexture(1, m_Pressure[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
        glBindImageTexture(2, m_Divergence, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
        glBindImageTexture(3, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

        DispatchForVolume(m_PressureJacobiShader);

        glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
        glBindImageTexture(1, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
        glBindImageTexture(2, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
        glBindImageTexture(3, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

        Swap(m_Pressure);
    }
}

void GpuFluidSolver3D::SubtractPressureGradient()
{
    m_SubtractGradientShader.use();
    m_SubtractGradientShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_SubtractGradientShader.setVec3("cellSize", m_Grid.dx, m_Grid.dy, m_Grid.dz);

    glBindImageTexture(0, m_Velocity[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, m_Velocity[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    glBindImageTexture(2, m_Pressure[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
    glBindImageTexture(3, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    DispatchForVolume(m_SubtractGradientShader);

    glBindImageTexture(0, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_RGBA32F);
    glBindImageTexture(1, 0, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    glBindImageTexture(2, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
    glBindImageTexture(3, 0, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);

    Swap(m_Velocity);
    ApplyVelocityBoundaries();
}

void GpuFluidSolver3D::ProjectVelocity()
{
    ComputeDivergence();
    ClearScalar(m_Pressure[0], 0.0f);
    ClearScalar(m_Pressure[1], 0.0f);
    SolvePressure();
    SubtractPressureGradient();
}

void GpuFluidSolver3D::DispatchForVolume(const Shader&) const
{
    glDispatchCompute(m_Dispatch.groupsX, m_Dispatch.groupsY, m_Dispatch.groupsZ);
    glMemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_TEXTURE_FETCH_BARRIER_BIT);
}

void GpuFluidSolver3D::Swap(GLuint (&textures)[2])
{
    std::swap(textures[0], textures[1]);
}
