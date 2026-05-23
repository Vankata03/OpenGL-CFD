#include "GpuFluidSolver.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

GpuFluidSolver::GpuFluidSolver(int width, int height)
    : m_Width(width), m_Height(height), m_Size(width * height),
      m_DomainWidth((height > 0) ? static_cast<float>(width) / static_cast<float>(height) : 1.0f),
      m_DomainHeight(1.0f),
      m_CellSizeX(m_DomainWidth / static_cast<float>(std::max(1, width - 2))),
      m_CellSizeY(m_DomainHeight / static_cast<float>(std::max(1, height - 2)))
{
    if (width < 3 || height < 3) {
        throw std::invalid_argument("GpuFluidSolver dimensions must be at least 3x3");
    }

    InitRenderData();
    InitTextures();
    InitFramebuffers();
    LoadShaders();
    ClearVelocity(m_Velocity[0], 0.0f, 0.0f);
    ClearVelocity(m_Velocity[1], 0.0f, 0.0f);
    ClearScalar(m_Pressure[0], 0.0f);
    ClearScalar(m_Pressure[1], 0.0f);
    ClearScalar(m_Dye[0], 0.0f);
    ClearScalar(m_Dye[1], 0.0f);
    ClearScalar(m_DivergenceTexture, 0.0f);
    InitObstacle();
}

GpuFluidSolver::~GpuFluidSolver()
{
    DestroyResources();
}

void GpuFluidSolver::Step(float deltaTime)
{
    UpdateReducedMetricsIfNeeded(deltaTime);
    m_FrameIndex++;
}

void GpuFluidSolver::InitObstacle()
{
    std::vector<float> mask(m_Size, 0.0f);
    const int centerX = m_Width / 3;
    const int centerY = m_Height / 2;
    const int chordLength = m_Width / 4;
    const float thickness = 0.15f;

    for (int y = 0; y < m_Height; y++) {
        for (int x = 0; x < m_Width; x++) {
            const float localX = static_cast<float>(x - centerX) / static_cast<float>(chordLength);
            const float localY = static_cast<float>(y - centerY) / static_cast<float>(chordLength);
            if (localX >= 0.0f && localX <= 1.0f) {
                const float yt = 5.0f * thickness *
                    (0.2969f * std::sqrt(localX) -
                     0.1260f * localX -
                     0.3516f * localX * localX +
                     0.2843f * localX * localX * localX -
                     0.1015f * localX * localX * localX * localX);
                if (std::abs(localY) <= yt) {
                    mask[x + y * m_Width] = 1.0f;
                }
            }
        }
    }

    SetObstacleMask(mask);
}

void GpuFluidSolver::SetObstacleMask(const std::vector<float>& mask)
{
    if (static_cast<int>(mask.size()) != m_Size) {
        return;
    }

    glBindTexture(GL_TEXTURE_2D, m_SolidMaskTexture);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, m_Width, m_Height, GL_RED, GL_FLOAT, mask.data());
}

void GpuFluidSolver::InitRenderData()
{
    const float quadVertices[] = {
        0.0f, 1.0f, 0.0f, 1.0f,
        0.0f, 0.0f, 0.0f, 0.0f,
        1.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 1.0f,
        1.0f, 0.0f, 1.0f, 0.0f,
        1.0f, 1.0f, 1.0f, 1.0f
    };

    glGenVertexArrays(1, &m_QuadVAO);
    glGenBuffers(1, &m_QuadVBO);
    glBindVertexArray(m_QuadVAO);
    glBindBuffer(GL_ARRAY_BUFFER, m_QuadVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVertices), quadVertices, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), reinterpret_cast<void*>(2 * sizeof(float)));
    glBindVertexArray(0);
}

void GpuFluidSolver::InitTextures()
{
    m_Velocity[0] = CreateTexture(TextureFormat::Velocity);
    m_Velocity[1] = CreateTexture(TextureFormat::Velocity);
    m_Pressure[0] = CreateTexture(TextureFormat::Scalar);
    m_Pressure[1] = CreateTexture(TextureFormat::Scalar);
    m_Dye[0] = CreateTexture(TextureFormat::Scalar);
    m_Dye[1] = CreateTexture(TextureFormat::Scalar);
    m_DivergenceTexture = CreateTexture(TextureFormat::Scalar);
    m_SolidMaskTexture = CreateTexture(TextureFormat::Scalar);
}

void GpuFluidSolver::InitFramebuffers()
{
    glGenFramebuffers(1, &m_FBO);
}

void GpuFluidSolver::LoadShaders()
{
    m_ClearScalarShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/clear_scalar.frag");
    m_ClearVelocityShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/clear_velocity.frag");
}

void GpuFluidSolver::DestroyResources()
{
    glDeleteVertexArrays(1, &m_QuadVAO);
    glDeleteBuffers(1, &m_QuadVBO);
    glDeleteFramebuffers(1, &m_FBO);
    glDeleteTextures(2, m_Velocity);
    glDeleteTextures(2, m_Pressure);
    glDeleteTextures(2, m_Dye);
    glDeleteTextures(1, &m_DivergenceTexture);
    glDeleteTextures(1, &m_SolidMaskTexture);
    glDeleteProgram(m_ClearScalarShader.ID);
    glDeleteProgram(m_ClearVelocityShader.ID);
}

GLuint GpuFluidSolver::CreateTexture(TextureFormat format) const
{
    GLuint texture = 0;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

    if (format == TextureFormat::Velocity) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, m_Width, m_Height, 0, GL_RG, GL_FLOAT, nullptr);
    } else {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, m_Width, m_Height, 0, GL_RED, GL_FLOAT, nullptr);
    }

    return texture;
}

void GpuFluidSolver::ClearScalar(GLuint texture, float value)
{
    m_ClearScalarShader.use();
    m_ClearScalarShader.setFloat("clearValue", value);
    RenderToTexture(texture, m_ClearScalarShader);
}

void GpuFluidSolver::ClearVelocity(GLuint texture, float x, float y)
{
    m_ClearVelocityShader.use();
    m_ClearVelocityShader.setVec2("clearValue", x, y);
    RenderToTexture(texture, m_ClearVelocityShader);
}

void GpuFluidSolver::RenderToTexture(GLuint texture, Shader& shader)
{
    GLint previousFramebuffer = 0;
    GLint previousViewport[4] = { 0, 0, 0, 0 };
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &previousFramebuffer);
    glGetIntegerv(GL_VIEWPORT, previousViewport);

    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texture, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "GPU solver framebuffer is incomplete\n";
    }
    glViewport(0, 0, m_Width, m_Height);
    shader.use();
    DrawFullscreenQuad();
    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(previousFramebuffer));
    glViewport(previousViewport[0], previousViewport[1], previousViewport[2], previousViewport[3]);
}

void GpuFluidSolver::DrawFullscreenQuad() const
{
    glBindVertexArray(m_QuadVAO);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
}

void GpuFluidSolver::Swap(GLuint (&textures)[2])
{
    std::swap(textures[0], textures[1]);
}

void GpuFluidSolver::BindCommonUniforms(Shader& shader, float deltaTime)
{
    shader.setVec2("cellSize", m_CellSizeX, m_CellSizeY);
    shader.setVec2("gridSize", static_cast<float>(m_Width), static_cast<float>(m_Height));
    shader.setFloat("deltaTime", deltaTime);
    shader.setFloat("viscosity", m_Viscosity);
    shader.setFloat("diffusion", m_Diffusion);
    shader.setFloat("inflowVelocity", m_InflowVelocity);
    shader.setFloat("dyeDecay", m_DyeDecay);
    shader.setInt("frontalSource", m_FrontalSource ? 1 : 0);
}

void GpuFluidSolver::UpdateReducedMetricsIfNeeded(float)
{
    if (m_DiagnosticsUpdateInterval <= 0) {
        return;
    }
    if ((m_FrameIndex % m_DiagnosticsUpdateInterval) != 0) {
        return;
    }

    m_Diagnostics.cfl = 0.0f;
    m_Diagnostics.maxDivergence = 0.0f;
    m_Diagnostics.averageDivergence = 0.0f;
    m_Diagnostics.pressureResidual = 0.0f;
    m_ForceDiagnostics = BuildForceDiagnostics(0.0f, 0.0f, m_ReferenceDensity, m_InflowVelocity, m_ReferenceLength);
}
