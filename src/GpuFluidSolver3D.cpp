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

void GpuFluidSolver3D::Step(float)
{
}

void GpuFluidSolver3D::ResetPrimitiveObstacle()
{
    ClearScalar(m_SolidMask, 0.0f);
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
    m_ClearScalarShader.ID = 0;
    m_ClearVelocityShader.ID = 0;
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

void GpuFluidSolver3D::DispatchForVolume(const Shader&) const
{
    glDispatchCompute(m_Dispatch.groupsX, m_Dispatch.groupsY, m_Dispatch.groupsZ);
    glMemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_TEXTURE_FETCH_BARRIER_BIT);
}

void GpuFluidSolver3D::Swap(GLuint (&textures)[2])
{
    std::swap(textures[0], textures[1]);
}
