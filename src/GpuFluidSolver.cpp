#include "GpuFluidSolver.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

GpuFluidSolver::GpuFluidSolver(int width, int height)
    : m_Width(width), m_Height(height), m_Size(width * height),
      m_FluidCellCount(std::max(1, width * height)),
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
    ClearVelocity(m_VelocitySourceTexture, 0.0f, 0.0f);
    ClearScalar(m_DyeSourceTexture, 0.0f);
    ClearScalar(m_DivergenceTexture, 0.0f);
    InitObstacle();
}

GpuFluidSolver::~GpuFluidSolver()
{
    DestroyResources();
}

void GpuFluidSolver::Step(float deltaTime)
{
    DiffuseVelocity(deltaTime);
    ProjectVelocity(deltaTime);
    AdvectVelocity(deltaTime);
    ApplySources(deltaTime);
    ProjectVelocity(deltaTime);
    DiffuseDye(deltaTime);
    AdvectDye(deltaTime);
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

    int fluidCellCount = 0;
    for (float value : mask) {
        if (value <= 0.5f) {
            fluidCellCount++;
        }
    }
    m_FluidCellCount = std::max(1, fluidCellCount);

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
    m_VelocitySourceTexture = CreateTexture(TextureFormat::Velocity);
    m_DyeSourceTexture = CreateTexture(TextureFormat::Scalar);
    m_DivergenceTexture = CreateTexture(TextureFormat::Scalar);
    m_SolidMaskTexture = CreateTexture(TextureFormat::Scalar);
    m_ForceTexture = CreateTexture(TextureFormat::Velocity);
    m_DiagnosticsTexture = CreateTexture(TextureFormat::Vec4);
    InitReductionTextures();
}

void GpuFluidSolver::InitFramebuffers()
{
    glGenFramebuffers(1, &m_FBO);
}

void GpuFluidSolver::LoadShaders()
{
    m_ClearScalarShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/clear_scalar.frag");
    m_ClearVelocityShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/clear_velocity.frag");
    m_ApplyVelocityBoundariesShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/apply_velocity_boundaries.frag");
    m_ApplyScalarBoundariesShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/apply_scalar_boundaries.frag");
    m_ApplyPressureBoundariesShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/apply_pressure_boundaries.frag");
    m_CopyVelocityShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/copy_velocity.frag");
    m_CopyScalarShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/copy_scalar.frag");
    m_DiffuseVelocityShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/diffuse_velocity.frag");
    m_DiffuseScalarShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/diffuse_scalar.frag");
    m_DivergenceShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/divergence.frag");
    m_PressureJacobiShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/pressure_jacobi.frag");
    m_SubtractGradientShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/subtract_gradient.frag");
    m_AdvectVelocityShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/advect_velocity.frag");
    m_AdvectScalarShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/advect_scalar.frag");
    m_ApplySourcesShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/apply_sources.frag");
    m_ForceShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/force.frag");
    m_ReduceSumShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/reduce_sum.frag");
    m_DiagnosticsShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/diagnostics.frag");
    m_ReduceDiagnosticsShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/reduce_diagnostics.frag");
}

void GpuFluidSolver::DestroyResources()
{
    glDeleteVertexArrays(1, &m_QuadVAO);
    glDeleteBuffers(1, &m_QuadVBO);
    glDeleteFramebuffers(1, &m_FBO);
    glDeleteTextures(2, m_Velocity);
    glDeleteTextures(2, m_Pressure);
    glDeleteTextures(2, m_Dye);
    glDeleteTextures(1, &m_VelocitySourceTexture);
    glDeleteTextures(1, &m_DyeSourceTexture);
    glDeleteTextures(1, &m_DivergenceTexture);
    glDeleteTextures(1, &m_SolidMaskTexture);
    glDeleteTextures(1, &m_ForceTexture);
    glDeleteTextures(2, m_ReductionTextures);
    glDeleteTextures(1, &m_DiagnosticsTexture);
    glDeleteTextures(2, m_DiagnosticsReductionTextures);
    glDeleteProgram(m_ClearScalarShader.ID);
    glDeleteProgram(m_ClearVelocityShader.ID);
    glDeleteProgram(m_ApplyVelocityBoundariesShader.ID);
    glDeleteProgram(m_ApplyScalarBoundariesShader.ID);
    glDeleteProgram(m_ApplyPressureBoundariesShader.ID);
    glDeleteProgram(m_CopyVelocityShader.ID);
    glDeleteProgram(m_CopyScalarShader.ID);
    glDeleteProgram(m_DiffuseVelocityShader.ID);
    glDeleteProgram(m_DiffuseScalarShader.ID);
    glDeleteProgram(m_DivergenceShader.ID);
    glDeleteProgram(m_PressureJacobiShader.ID);
    glDeleteProgram(m_SubtractGradientShader.ID);
    glDeleteProgram(m_AdvectVelocityShader.ID);
    glDeleteProgram(m_AdvectScalarShader.ID);
    glDeleteProgram(m_ApplySourcesShader.ID);
    glDeleteProgram(m_ForceShader.ID);
    glDeleteProgram(m_ReduceSumShader.ID);
    glDeleteProgram(m_DiagnosticsShader.ID);
    glDeleteProgram(m_ReduceDiagnosticsShader.ID);
}

GLuint GpuFluidSolver::CreateTexture(TextureFormat format, GLint filter) const
{
    return CreateSizedTexture(format, m_Width, m_Height, filter);
}

GLuint GpuFluidSolver::CreateSizedTexture(TextureFormat format, int width, int height, GLint filter) const
{
    GLuint texture = 0;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);

    if (format == TextureFormat::Vec4) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, width, height, 0, GL_RGBA, GL_FLOAT, nullptr);
    } else if (format == TextureFormat::Velocity) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, width, height, 0, GL_RG, GL_FLOAT, nullptr);
    } else {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, width, height, 0, GL_RED, GL_FLOAT, nullptr);
    }

    return texture;
}

void GpuFluidSolver::InitReductionTextures()
{
    m_ReductionWidth = m_Width;
    m_ReductionHeight = m_Height;
    m_ReductionTextures[0] = CreateSizedTexture(TextureFormat::Velocity, m_ReductionWidth, m_ReductionHeight, GL_NEAREST);
    m_ReductionTextures[1] = CreateSizedTexture(TextureFormat::Velocity, m_ReductionWidth, m_ReductionHeight, GL_NEAREST);
    m_DiagnosticsReductionTextures[0] = CreateSizedTexture(TextureFormat::Vec4, m_ReductionWidth, m_ReductionHeight, GL_NEAREST);
    m_DiagnosticsReductionTextures[1] = CreateSizedTexture(TextureFormat::Vec4, m_ReductionWidth, m_ReductionHeight, GL_NEAREST);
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

    const GLenum singleAttachment = GL_COLOR_ATTACHMENT0;
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texture, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, 0, 0);
    glDrawBuffers(1, &singleAttachment);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "GPU solver framebuffer is incomplete\n";
    }
    glViewport(0, 0, m_Width, m_Height);
    shader.use();
    DrawFullscreenQuad();
    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(previousFramebuffer));
    glViewport(previousViewport[0], previousViewport[1], previousViewport[2], previousViewport[3]);
}

void GpuFluidSolver::RenderReduction(GLuint source, GLuint destination, int sourceWidth, int sourceHeight, int destinationWidth, int destinationHeight)
{
    GLint previousFramebuffer = 0;
    GLint previousViewport[4] = { 0, 0, 0, 0 };
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &previousFramebuffer);
    glGetIntegerv(GL_VIEWPORT, previousViewport);

    const GLenum singleAttachment = GL_COLOR_ATTACHMENT0;
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, destination, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, 0, 0);
    glDrawBuffers(1, &singleAttachment);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "GPU solver reduction framebuffer is incomplete\n";
    }
    glViewport(0, 0, destinationWidth, destinationHeight);

    m_ReduceSumShader.use();
    BindTexture(m_ReduceSumShader, "sourceTexture", source, 0);
    m_ReduceSumShader.setIVec2("sourceSize", sourceWidth, sourceHeight);
    DrawFullscreenQuad();

    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(previousFramebuffer));
    glViewport(previousViewport[0], previousViewport[1], previousViewport[2], previousViewport[3]);
}

void GpuFluidSolver::ComputeForceEstimates()
{
    m_ForceShader.use();
    BindCommonUniforms(m_ForceShader, 0.0f);
    BindTexture(m_ForceShader, "velocityTexture", m_Velocity[0], 0);
    BindTexture(m_ForceShader, "pressureTexture", m_Pressure[0], 1);
    BindTexture(m_ForceShader, "solidMaskTexture", m_SolidMaskTexture, 2);
    RenderToTexture(m_ForceTexture, m_ForceShader);

    GLuint source = m_ForceTexture;
    int sourceWidth = m_Width;
    int sourceHeight = m_Height;
    int ping = 0;

    while (sourceWidth > 1 || sourceHeight > 1) {
        const int destinationWidth = std::max(1, (sourceWidth + 1) / 2);
        const int destinationHeight = std::max(1, (sourceHeight + 1) / 2);
        const GLuint destination = m_ReductionTextures[ping];

        RenderReduction(source, destination, sourceWidth, sourceHeight, destinationWidth, destinationHeight);

        source = destination;
        sourceWidth = destinationWidth;
        sourceHeight = destinationHeight;
        ping = 1 - ping;
    }

    GLint previousFramebuffer = 0;
    GLint previousViewport[4] = { 0, 0, 0, 0 };
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &previousFramebuffer);
    glGetIntegerv(GL_VIEWPORT, previousViewport);

    const GLenum singleAttachment = GL_COLOR_ATTACHMENT0;
    float force[2] = { 0.0f, 0.0f };
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, source, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, 0, 0);
    glDrawBuffers(1, &singleAttachment);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    glReadBuffer(GL_COLOR_ATTACHMENT0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "GPU solver force readback framebuffer is incomplete\n";
    }
    glViewport(0, 0, 1, 1);
    glReadPixels(0, 0, 1, 1, GL_RG, GL_FLOAT, force);
    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(previousFramebuffer));
    glViewport(previousViewport[0], previousViewport[1], previousViewport[2], previousViewport[3]);

    m_ForceDiagnostics = BuildForceDiagnostics(force[0], force[1], m_ReferenceDensity, m_InflowVelocity, m_ReferenceLength);
}

void GpuFluidSolver::ComputeDiagnostics(float deltaTime)
{
    m_DiagnosticsShader.use();
    BindCommonUniforms(m_DiagnosticsShader, deltaTime);
    BindTexture(m_DiagnosticsShader, "velocityTexture", m_Velocity[0], 0);
    BindTexture(m_DiagnosticsShader, "pressureTexture", m_Pressure[0], 1);
    BindTexture(m_DiagnosticsShader, "divergenceTexture", m_DivergenceTexture, 2);
    BindTexture(m_DiagnosticsShader, "solidMaskTexture", m_SolidMaskTexture, 3);
    RenderToTexture(m_DiagnosticsTexture, m_DiagnosticsShader);

    GLuint source = m_DiagnosticsTexture;
    int sourceWidth = m_Width;
    int sourceHeight = m_Height;
    int ping = 0;

    GLint previousFramebuffer = 0;
    GLint previousViewport[4] = { 0, 0, 0, 0 };
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &previousFramebuffer);
    glGetIntegerv(GL_VIEWPORT, previousViewport);

    const GLenum singleAttachment = GL_COLOR_ATTACHMENT0;
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, 0, 0);
    glDrawBuffers(1, &singleAttachment);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);

    while (sourceWidth > 1 || sourceHeight > 1) {
        const int destinationWidth = std::max(1, (sourceWidth + 1) / 2);
        const int destinationHeight = std::max(1, (sourceHeight + 1) / 2);
        const GLuint destination = m_DiagnosticsReductionTextures[ping];

        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, destination, 0);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
            std::cerr << "GPU solver diagnostics reduction framebuffer is incomplete\n";
        }
        glViewport(0, 0, destinationWidth, destinationHeight);

        m_ReduceDiagnosticsShader.use();
        BindTexture(m_ReduceDiagnosticsShader, "sourceTexture", source, 0);
        m_ReduceDiagnosticsShader.setIVec2("sourceSize", sourceWidth, sourceHeight);
        DrawFullscreenQuad();

        source = destination;
        sourceWidth = destinationWidth;
        sourceHeight = destinationHeight;
        ping = 1 - ping;
    }

    float values[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, source, 0);
    glReadBuffer(GL_COLOR_ATTACHMENT0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "GPU solver diagnostics readback framebuffer is incomplete\n";
    }
    glViewport(0, 0, 1, 1);
    glReadPixels(0, 0, 1, 1, GL_RGBA, GL_FLOAT, values);

    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(previousFramebuffer));
    glViewport(previousViewport[0], previousViewport[1], previousViewport[2], previousViewport[3]);

    const float fluidCellCount = static_cast<float>(m_FluidCellCount);
    m_Diagnostics.maxDivergence = values[0];
    m_Diagnostics.averageDivergence = values[1] / fluidCellCount;
    m_Diagnostics.cfl = values[2];
    m_Diagnostics.pressureResidual = values[3];
}

void GpuFluidSolver::CopyVelocity(GLuint sourceTexture, GLuint targetTexture)
{
    m_CopyVelocityShader.use();
    BindTexture(m_CopyVelocityShader, "sourceTexture", sourceTexture, 0);
    RenderToTexture(targetTexture, m_CopyVelocityShader);
}

void GpuFluidSolver::CopyScalar(GLuint sourceTexture, GLuint targetTexture)
{
    m_CopyScalarShader.use();
    BindTexture(m_CopyScalarShader, "sourceTexture", sourceTexture, 0);
    RenderToTexture(targetTexture, m_CopyScalarShader);
}

void GpuFluidSolver::ApplyVelocityBoundaries()
{
    m_ApplyVelocityBoundariesShader.use();
    BindCommonUniforms(m_ApplyVelocityBoundariesShader, 0.0f);
    BindTexture(m_ApplyVelocityBoundariesShader, "sourceTexture", m_Velocity[0], 0);
    RenderToTexture(m_Velocity[1], m_ApplyVelocityBoundariesShader);
    Swap(m_Velocity);
}

void GpuFluidSolver::ApplyScalarBoundaries(GLuint (&textures)[2])
{
    m_ApplyScalarBoundariesShader.use();
    BindTexture(m_ApplyScalarBoundariesShader, "sourceTexture", textures[0], 0);
    RenderToTexture(textures[1], m_ApplyScalarBoundariesShader);
    Swap(textures);
}

void GpuFluidSolver::ApplyPressureBoundaries()
{
    m_ApplyPressureBoundariesShader.use();
    BindTexture(m_ApplyPressureBoundariesShader, "sourceTexture", m_Pressure[0], 0);
    RenderToTexture(m_Pressure[1], m_ApplyPressureBoundariesShader);
    Swap(m_Pressure);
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

void GpuFluidSolver::BindTexture(Shader& shader, const char* name, GLuint texture, GLint unit)
{
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_2D, texture);
    shader.setInt(name, unit);
}

void GpuFluidSolver::DiffuseVelocity(float deltaTime)
{
    if (m_Viscosity <= 0.0f) {
        return;
    }
    CopyVelocity(m_Velocity[0], m_VelocitySourceTexture);
    for (int i = 0; i < m_Iterations; i++) {
        m_DiffuseVelocityShader.use();
        BindCommonUniforms(m_DiffuseVelocityShader, deltaTime);
        BindTexture(m_DiffuseVelocityShader, "sourceTexture", m_VelocitySourceTexture, 0);
        BindTexture(m_DiffuseVelocityShader, "currentTexture", m_Velocity[0], 1);
        BindTexture(m_DiffuseVelocityShader, "solidMaskTexture", m_SolidMaskTexture, 2);
        RenderToTexture(m_Velocity[1], m_DiffuseVelocityShader);
        Swap(m_Velocity);
        ApplyVelocityBoundaries();
    }
}

void GpuFluidSolver::ProjectVelocity(float deltaTime)
{
    (void)deltaTime;
    ComputeDivergence();
    ClearScalar(m_Pressure[0], 0.0f);
    ClearScalar(m_Pressure[1], 0.0f);
    SolvePressure();
    SubtractPressureGradient(deltaTime);
}

void GpuFluidSolver::AdvectVelocity(float deltaTime)
{
    m_AdvectVelocityShader.use();
    BindCommonUniforms(m_AdvectVelocityShader, deltaTime);
    BindTexture(m_AdvectVelocityShader, "sourceTexture", m_Velocity[0], 0);
    BindTexture(m_AdvectVelocityShader, "velocityTexture", m_Velocity[0], 1);
    BindTexture(m_AdvectVelocityShader, "solidMaskTexture", m_SolidMaskTexture, 2);
    RenderToTexture(m_Velocity[1], m_AdvectVelocityShader);
    Swap(m_Velocity);
    ApplyVelocityBoundaries();
}

void GpuFluidSolver::ApplySources(float deltaTime)
{
    GLint previousFramebuffer = 0;
    GLint previousViewport[4] = { 0, 0, 0, 0 };
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &previousFramebuffer);
    glGetIntegerv(GL_VIEWPORT, previousViewport);

    const GLenum attachments[2] = { GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1 };
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_Velocity[1], 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, m_Dye[1], 0);
    glDrawBuffers(2, attachments);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "GPU solver MRT framebuffer is incomplete\n";
    }
    glViewport(0, 0, m_Width, m_Height);

    m_ApplySourcesShader.use();
    BindCommonUniforms(m_ApplySourcesShader, deltaTime);
    BindTexture(m_ApplySourcesShader, "velocityTexture", m_Velocity[0], 0);
    BindTexture(m_ApplySourcesShader, "dyeTexture", m_Dye[0], 1);
    BindTexture(m_ApplySourcesShader, "solidMaskTexture", m_SolidMaskTexture, 2);
    DrawFullscreenQuad();

    const GLenum singleAttachment = GL_COLOR_ATTACHMENT0;
    glDrawBuffers(1, &singleAttachment);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, 0, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(previousFramebuffer));
    glViewport(previousViewport[0], previousViewport[1], previousViewport[2], previousViewport[3]);
    Swap(m_Velocity);
    Swap(m_Dye);
    ApplyVelocityBoundaries();
    ApplyScalarBoundaries(m_Dye);
}

void GpuFluidSolver::DiffuseDye(float deltaTime)
{
    if (m_Diffusion <= 0.0f) {
        return;
    }
    CopyScalar(m_Dye[0], m_DyeSourceTexture);
    for (int i = 0; i < m_Iterations; i++) {
        m_DiffuseScalarShader.use();
        BindCommonUniforms(m_DiffuseScalarShader, deltaTime);
        BindTexture(m_DiffuseScalarShader, "sourceTexture", m_DyeSourceTexture, 0);
        BindTexture(m_DiffuseScalarShader, "currentTexture", m_Dye[0], 1);
        BindTexture(m_DiffuseScalarShader, "solidMaskTexture", m_SolidMaskTexture, 2);
        RenderToTexture(m_Dye[1], m_DiffuseScalarShader);
        Swap(m_Dye);
        ApplyScalarBoundaries(m_Dye);
    }
}

void GpuFluidSolver::AdvectDye(float deltaTime)
{
    m_AdvectScalarShader.use();
    BindCommonUniforms(m_AdvectScalarShader, deltaTime);
    BindTexture(m_AdvectScalarShader, "sourceTexture", m_Dye[0], 0);
    BindTexture(m_AdvectScalarShader, "velocityTexture", m_Velocity[0], 1);
    BindTexture(m_AdvectScalarShader, "solidMaskTexture", m_SolidMaskTexture, 2);
    RenderToTexture(m_Dye[1], m_AdvectScalarShader);
    Swap(m_Dye);
    ApplyScalarBoundaries(m_Dye);
}

void GpuFluidSolver::ComputeDivergence()
{
    m_DivergenceShader.use();
    BindCommonUniforms(m_DivergenceShader, 0.0f);
    BindTexture(m_DivergenceShader, "velocityTexture", m_Velocity[0], 0);
    BindTexture(m_DivergenceShader, "solidMaskTexture", m_SolidMaskTexture, 1);
    RenderToTexture(m_DivergenceTexture, m_DivergenceShader);
    GLuint divergenceTextures[2] = { m_DivergenceTexture, m_DyeSourceTexture };
    ApplyScalarBoundaries(divergenceTextures);
    m_DivergenceTexture = divergenceTextures[0];
    m_DyeSourceTexture = divergenceTextures[1];
}

void GpuFluidSolver::SolvePressure()
{
    for (int i = 0; i < m_Iterations; i++) {
        m_PressureJacobiShader.use();
        BindCommonUniforms(m_PressureJacobiShader, 0.0f);
        BindTexture(m_PressureJacobiShader, "pressureTexture", m_Pressure[0], 0);
        BindTexture(m_PressureJacobiShader, "divergenceTexture", m_DivergenceTexture, 1);
        BindTexture(m_PressureJacobiShader, "solidMaskTexture", m_SolidMaskTexture, 2);
        RenderToTexture(m_Pressure[1], m_PressureJacobiShader);
        Swap(m_Pressure);
        ApplyPressureBoundaries();
    }
}

void GpuFluidSolver::SubtractPressureGradient(float deltaTime)
{
    m_SubtractGradientShader.use();
    BindCommonUniforms(m_SubtractGradientShader, deltaTime);
    BindTexture(m_SubtractGradientShader, "velocityTexture", m_Velocity[0], 0);
    BindTexture(m_SubtractGradientShader, "pressureTexture", m_Pressure[0], 1);
    BindTexture(m_SubtractGradientShader, "solidMaskTexture", m_SolidMaskTexture, 2);
    RenderToTexture(m_Velocity[1], m_SubtractGradientShader);
    Swap(m_Velocity);
    ApplyVelocityBoundaries();
}

void GpuFluidSolver::UpdateReducedMetricsIfNeeded(float deltaTime)
{
    if (m_DiagnosticsUpdateInterval <= 0) {
        return;
    }
    if ((m_FrameIndex % m_DiagnosticsUpdateInterval) != 0) {
        return;
    }

    ComputeDiagnostics(deltaTime);
    ComputeForceEstimates();
}
