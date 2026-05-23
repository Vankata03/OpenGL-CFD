# GPU Fluid Solver Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Move the interactive OpenGL-CFD simulation path to an OpenGL 3.3 GPU solver, draw directly from GPU textures, and add throttled drag/lift and diagnostics readback.

**Architecture:** Keep the existing CPU `FluidSolver` as a reference and test target. Add a `GpuFluidSolver` that owns floating-point textures, ping-pong framebuffer passes, shader programs, and small CPU snapshots for UI metrics. Extend `Renderer` with a packed-velocity GPU texture draw path, then switch `Application` to the GPU solver.

**Tech Stack:** C++17, CMake, OpenGL 3.3, GLSL 330 fragment-shader fullscreen passes, GLFW, GLAD, GLM, Dear ImGui.

---

## File Structure

- Create `src/SimulationMetrics.h`: shared `FlowDiagnostics`, `ForceDiagnostics`, and coefficient math used by CPU and GPU paths.
- Modify `src/FluidSolver.h`: alias `FluidSolver::Diagnostics` to `FlowDiagnostics` without changing existing callers.
- Create `tests/SimulationMetricsTest.cpp`: CPU-only unit test for coefficient math and finite defaults.
- Modify `CMakeLists.txt`: add `SimulationMetricsTest` to CTest.
- Create `src/GpuFluidSolver.h`: public API matching the app needs, plus texture getters for rendering.
- Create `src/GpuFluidSolver.cpp`: OpenGL texture/FBO ownership, pass orchestration, obstacle upload, reduced readback.
- Modify `src/Renderer.h` and `src/Renderer.cpp`: add direct GPU texture drawing overload.
- Modify `src/Shaders/fluid.frag`: support packed velocity textures while preserving CPU rendering.
- Create `src/Shaders/FluidSim/fullscreen.vert`: fullscreen triangle/quad vertex shader for solver passes.
- Create `src/Shaders/FluidSim/clear_scalar.frag`: clear scalar targets.
- Create `src/Shaders/FluidSim/clear_velocity.frag`: clear velocity target.
- Create `src/Shaders/FluidSim/diffuse_velocity.frag`: Jacobi velocity diffusion.
- Create `src/Shaders/FluidSim/diffuse_scalar.frag`: Jacobi scalar diffusion.
- Create `src/Shaders/FluidSim/divergence.frag`: divergence computation.
- Create `src/Shaders/FluidSim/pressure_jacobi.frag`: pressure solve iteration.
- Create `src/Shaders/FluidSim/subtract_gradient.frag`: projection gradient subtraction.
- Create `src/Shaders/FluidSim/advect_velocity.frag`: semi-Lagrangian velocity advection.
- Create `src/Shaders/FluidSim/advect_scalar.frag`: semi-Lagrangian dye advection.
- Create `src/Shaders/FluidSim/apply_sources.frag`: inflow, dye source, decay, and solid-cell clearing.
- Create `src/Shaders/FluidSim/force.frag`: per-cell force contributions.
- Create `src/Shaders/FluidSim/diagnostics.frag`: per-cell diagnostic contributions.
- Create `src/Shaders/FluidSim/reduce_sum.frag`: 2x2 sum reduction pass for force textures.
- Create `src/Shaders/FluidSim/reduce_diagnostics.frag`: 2x2 max/sum reduction pass for diagnostics.
- Modify `src/Application.h` and `src/Application.cpp`: replace interactive CPU solver ownership with `GpuFluidSolver`, keep slicer mask upload, and add force UI.
- Modify `README.md`: document the GPU solver, OpenGL 3.3 pass strategy, and force estimate limitations.

## Task 1: Shared Metrics And CPU Test

**Files:**
- Create: `src/SimulationMetrics.h`
- Create: `tests/SimulationMetricsTest.cpp`
- Modify: `src/FluidSolver.h:1-20`
- Modify: `CMakeLists.txt:97-102`
- Test: `tests/SimulationMetricsTest.cpp`

- [ ] **Step 1: Write the failing metrics test**

Create `tests/SimulationMetricsTest.cpp`:

```cpp
#include "SimulationMetrics.h"

#include <cmath>
#include <iostream>

namespace {
bool NearlyEqual(float lhs, float rhs, float tolerance)
{
    return std::abs(lhs - rhs) <= tolerance;
}
}

int main()
{
    FlowDiagnostics diagnostics;
    if (!std::isfinite(diagnostics.maxDivergence) ||
        !std::isfinite(diagnostics.averageDivergence) ||
        !std::isfinite(diagnostics.cfl) ||
        !std::isfinite(diagnostics.pressureResidual)) {
        std::cerr << "Expected finite default flow diagnostics\n";
        return 1;
    }

    ForceDiagnostics forces;
    if (!std::isfinite(forces.drag) ||
        !std::isfinite(forces.lift) ||
        !std::isfinite(forces.dragCoefficient) ||
        !std::isfinite(forces.liftCoefficient)) {
        std::cerr << "Expected finite default force diagnostics\n";
        return 1;
    }

    const float coefficient = CalculateForceCoefficient(4.0f, 1.0f, 2.0f, 0.5f);
    if (!NearlyEqual(coefficient, 4.0f, 0.0001f)) {
        std::cerr << "Expected coefficient 4.0, got " << coefficient << "\n";
        return 1;
    }

    if (!NearlyEqual(CalculateForceCoefficient(4.0f, 1.0f, 0.0f, 0.5f), 0.0f, 0.0001f)) {
        std::cerr << "Expected zero coefficient when inflow velocity is zero\n";
        return 1;
    }

    if (!NearlyEqual(CalculateForceCoefficient(4.0f, 1.0f, 2.0f, 0.0f), 0.0f, 0.0001f)) {
        std::cerr << "Expected zero coefficient when reference length is zero\n";
        return 1;
    }

    return 0;
}
```

- [ ] **Step 2: Register the failing test**

Append this block after the existing `FluidSolverDiagnosticsTest` registration in `CMakeLists.txt`:

```cmake
add_executable(SimulationMetricsTest
    tests/SimulationMetricsTest.cpp
)
target_include_directories(SimulationMetricsTest PRIVATE src)
add_test(NAME SimulationMetricsTest COMMAND SimulationMetricsTest)
```

- [ ] **Step 3: Run the test to verify the missing header failure**

Run:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build --target SimulationMetricsTest -j 8
```

Expected: build fails because `SimulationMetrics.h` does not exist.

- [ ] **Step 4: Create the shared metrics header**

Create `src/SimulationMetrics.h`:

```cpp
#pragma once

#include <algorithm>
#include <cmath>

struct FlowDiagnostics {
    float maxDivergence = 0.0f;
    float averageDivergence = 0.0f;
    float cfl = 0.0f;
    float pressureResidual = 0.0f;
};

struct ForceDiagnostics {
    float drag = 0.0f;
    float lift = 0.0f;
    float dragCoefficient = 0.0f;
    float liftCoefficient = 0.0f;
};

inline float CalculateForceCoefficient(float force, float density, float inflowVelocity, float referenceLength)
{
    const float dynamicPressureLength = 0.5f * density * inflowVelocity * inflowVelocity * referenceLength;
    if (dynamicPressureLength <= 0.0f || !std::isfinite(dynamicPressureLength)) {
        return 0.0f;
    }
    return force / dynamicPressureLength;
}

inline ForceDiagnostics BuildForceDiagnostics(float drag, float lift, float density, float inflowVelocity, float referenceLength)
{
    ForceDiagnostics diagnostics;
    diagnostics.drag = drag;
    diagnostics.lift = lift;
    diagnostics.dragCoefficient = CalculateForceCoefficient(drag, density, inflowVelocity, referenceLength);
    diagnostics.liftCoefficient = CalculateForceCoefficient(lift, density, inflowVelocity, referenceLength);
    return diagnostics;
}
```

- [ ] **Step 5: Alias CPU diagnostics to the shared type**

In `src/FluidSolver.h`, add the include and replace the nested diagnostics struct:

```cpp
#pragma once

#include "SimulationMetrics.h"

#include <vector>

class FluidSolver {
public:
    using Diagnostics = FlowDiagnostics;
```

Remove the old nested `struct Diagnostics` block. Keep all existing `Diagnostics` uses unchanged.

- [ ] **Step 6: Run the focused metrics test**

Run:

```bash
cmake --build build --target SimulationMetricsTest -j 8
ctest --test-dir build -R SimulationMetricsTest --output-on-failure
```

Expected: `SimulationMetricsTest` passes.

- [ ] **Step 7: Run the existing CPU diagnostics test**

Run:

```bash
cmake --build build --target FluidSolverDiagnosticsTest -j 8
ctest --test-dir build -R FluidSolverDiagnosticsTest --output-on-failure
```

Expected: `FluidSolverDiagnosticsTest` still passes.

- [ ] **Step 8: Commit**

```bash
git add CMakeLists.txt src/SimulationMetrics.h src/FluidSolver.h tests/SimulationMetricsTest.cpp
git commit -m "test: add shared simulation metrics"
```

## Task 2: GPU Solver Resource Skeleton

**Files:**
- Create: `src/GpuFluidSolver.h`
- Create: `src/GpuFluidSolver.cpp`
- Create: `src/Shaders/FluidSim/fullscreen.vert`
- Create: `src/Shaders/FluidSim/clear_scalar.frag`
- Create: `src/Shaders/FluidSim/clear_velocity.frag`
- Test: app build target `OpenGL-CFD`

- [ ] **Step 1: Create the fullscreen solver vertex shader**

Create `src/Shaders/FluidSim/fullscreen.vert`:

```glsl
#version 330 core
layout (location = 0) in vec2 aPos;
layout (location = 1) in vec2 aTexCoords;

out vec2 TexCoords;

void main()
{
    TexCoords = aTexCoords;
    gl_Position = vec4(aPos * 2.0 - 1.0, 0.0, 1.0);
}
```

- [ ] **Step 2: Create clear shaders**

Create `src/Shaders/FluidSim/clear_scalar.frag`:

```glsl
#version 330 core
out float FragColor;

uniform float clearValue;

void main()
{
    FragColor = clearValue;
}
```

Create `src/Shaders/FluidSim/clear_velocity.frag`:

```glsl
#version 330 core
out vec2 FragColor;

uniform vec2 clearValue;

void main()
{
    FragColor = clearValue;
}
```

- [ ] **Step 3: Add the GPU solver public API**

Create `src/GpuFluidSolver.h`:

```cpp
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
        Velocity
    };

    void InitRenderData();
    void InitTextures();
    void InitFramebuffers();
    void LoadShaders();
    void DestroyResources();
    GLuint CreateTexture(TextureFormat format) const;
    void ClearScalar(GLuint texture, float value);
    void ClearVelocity(GLuint texture, float x, float y);
    void RenderToTexture(GLuint texture, Shader& shader);
    void DrawFullscreenQuad() const;
    void Swap(GLuint (&textures)[2]);
    void BindCommonUniforms(Shader& shader, float deltaTime);
    void UpdateReducedMetricsIfNeeded(float deltaTime);

private:
    int m_Width = 0;
    int m_Height = 0;
    int m_Size = 0;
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
    GLuint m_DivergenceTexture = 0;
    GLuint m_SolidMaskTexture = 0;

    Shader m_ClearScalarShader;
    Shader m_ClearVelocityShader;
};
```

- [ ] **Step 4: Add the GPU solver resource implementation**

Create `src/GpuFluidSolver.cpp` with this resource skeleton:

```cpp
#include "GpuFluidSolver.h"

#include <algorithm>
#include <cmath>
#include <iostream>

GpuFluidSolver::GpuFluidSolver(int width, int height)
    : m_Width(width), m_Height(height), m_Size(width * height),
      m_DomainWidth((height > 0) ? static_cast<float>(width) / static_cast<float>(height) : 1.0f),
      m_DomainHeight(1.0f),
      m_CellSizeX(m_DomainWidth / static_cast<float>(std::max(1, width - 2))),
      m_CellSizeY(m_DomainHeight / static_cast<float>(std::max(1, height - 2)))
{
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
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texture, 0);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "GPU solver framebuffer is incomplete\n";
    }
    glViewport(0, 0, m_Width, m_Height);
    shader.use();
    DrawFullscreenQuad();
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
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
```

- [ ] **Step 5: Build the app target**

Run:

```bash
cmake --build build --target OpenGL-CFD -j 8
```

Expected: app builds, shader files are copied to the build output by the existing post-build command.

- [ ] **Step 6: Commit**

```bash
git add src/GpuFluidSolver.h src/GpuFluidSolver.cpp src/Shaders/FluidSim/fullscreen.vert src/Shaders/FluidSim/clear_scalar.frag src/Shaders/FluidSim/clear_velocity.frag
git commit -m "feat: add gpu solver resource skeleton"
```

## Task 3: Renderer Direct GPU Texture Path

**Files:**
- Modify: `src/Renderer.h:8-36`
- Modify: `src/Renderer.cpp:136-180`
- Modify: `src/Shaders/fluid.frag:1-44`
- Test: app build target `OpenGL-CFD`

- [ ] **Step 1: Extend the renderer header**

In `src/Renderer.h`, forward-declare `GpuFluidSolver` and add the overload:

```cpp
class FluidSolver;
class GpuFluidSolver;
class Mesh;
```

Add this public method after the CPU `Draw` declaration:

```cpp
void Draw(const GpuFluidSolver& solver, int displayWidth, int displayHeight, const glm::mat4& viewProjection);
```

- [ ] **Step 2: Update the visualization shader for packed GPU velocity**

Replace the sampler section and velocity reads in `src/Shaders/fluid.frag` with:

```glsl
uniform sampler2D velocityXTexture;
uniform sampler2D velocityYTexture;
uniform sampler2D velocityTexture;
uniform sampler2D pressureTexture;
uniform sampler2D dyeDensityTexture;
uniform sampler2D solidMaskTexture;

uniform int displayMode; // 0=Dye, 1=Velocity, 2=Pressure
uniform int velocityPacked;
```

Inside `main`, replace the separate velocity reads with:

```glsl
    vec2 velocity = (velocityPacked == 1)
        ? texture(velocityTexture, TexCoords).rg
        : vec2(texture(velocityXTexture, TexCoords).r, texture(velocityYTexture, TexCoords).r);
    float velocityX = velocity.x;
    float velocityY = velocity.y;
```

- [ ] **Step 3: Set `velocityPacked` in the existing CPU draw path**

In `Renderer::Draw(const FluidSolver& ...)`, after `m_ShaderProgram.use();`, add:

```cpp
    m_ShaderProgram.setInt("velocityPacked", 0);
```

- [ ] **Step 4: Implement the GPU draw overload**

Add `#include "GpuFluidSolver.h"` to `src/Renderer.cpp`, then add this overload after the CPU draw function:

```cpp
void Renderer::Draw(const GpuFluidSolver& solver, int, int, const glm::mat4& viewProjection)
{
    const int width = solver.GetWidth();
    const int height = solver.GetHeight();

    m_ShaderProgram.use();
    m_ShaderProgram.setInt("velocityPacked", 1);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, solver.GetVelocityTexture());
    m_ShaderProgram.setInt("velocityTexture", 0);

    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, solver.GetVelocityTexture());
    m_ShaderProgram.setInt("velocityXTexture", 1);

    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, solver.GetPressureTexture());
    m_ShaderProgram.setInt("pressureTexture", 2);

    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, solver.GetDyeTexture());
    m_ShaderProgram.setInt("dyeDensityTexture", 3);

    glActiveTexture(GL_TEXTURE4);
    glBindTexture(GL_TEXTURE_2D, solver.GetSolidMaskTexture());
    m_ShaderProgram.setInt("solidMaskTexture", 4);

    glActiveTexture(GL_TEXTURE5);
    glBindTexture(GL_TEXTURE_2D, solver.GetVelocityTexture());
    m_ShaderProgram.setInt("velocityYTexture", 5);

    m_ShaderProgram.setInt("displayMode", static_cast<int>(m_CurrentMode));
    m_ShaderProgram.setMat4("viewProjection", viewProjection);
    m_ShaderProgram.setVec2("gridSize", static_cast<float>(width), static_cast<float>(height));

    glBindVertexArray(m_QuadVAO);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
}
```

- [ ] **Step 5: Build the app target**

Run:

```bash
cmake --build build --target OpenGL-CFD -j 8
```

Expected: app builds with both renderer overloads.

- [ ] **Step 6: Commit**

```bash
git add src/Renderer.h src/Renderer.cpp src/Shaders/fluid.frag
git commit -m "feat: render gpu solver textures directly"
```

## Task 4: Core GPU Simulation Passes

**Files:**
- Modify: `src/GpuFluidSolver.h`
- Modify: `src/GpuFluidSolver.cpp`
- Create: `src/Shaders/FluidSim/diffuse_velocity.frag`
- Create: `src/Shaders/FluidSim/diffuse_scalar.frag`
- Create: `src/Shaders/FluidSim/divergence.frag`
- Create: `src/Shaders/FluidSim/pressure_jacobi.frag`
- Create: `src/Shaders/FluidSim/subtract_gradient.frag`
- Create: `src/Shaders/FluidSim/advect_velocity.frag`
- Create: `src/Shaders/FluidSim/advect_scalar.frag`
- Create: `src/Shaders/FluidSim/apply_sources.frag`
- Test: app build target `OpenGL-CFD`

- [ ] **Step 1: Add shader members and pass methods**

In `src/GpuFluidSolver.h`, add these private methods:

```cpp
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
```

Add these shader members:

```cpp
Shader m_DiffuseVelocityShader;
Shader m_DiffuseScalarShader;
Shader m_DivergenceShader;
Shader m_PressureJacobiShader;
Shader m_SubtractGradientShader;
Shader m_AdvectVelocityShader;
Shader m_AdvectScalarShader;
Shader m_ApplySourcesShader;
```

- [ ] **Step 2: Create the velocity diffusion shader**

Create `src/Shaders/FluidSim/diffuse_velocity.frag`:

```glsl
#version 330 core
out vec2 FragColor;

uniform sampler2D sourceTexture;
uniform sampler2D currentTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;
uniform float viscosity;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(currentTexture, 0);
    return clamp(cell, ivec2(0), gridSize - ivec2(1));
}

float Solid(ivec2 cell)
{
    return texelFetch(solidMaskTexture, ClampCell(cell), 0).r;
}

vec2 VelocityOrZero(ivec2 cell)
{
    if (Solid(cell) > 0.5) {
        return vec2(0.0);
    }
    return texelFetch(currentTexture, ClampCell(cell), 0).rg;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = vec2(0.0);
        return;
    }

    float ax = deltaTime * viscosity / (cellSize.x * cellSize.x);
    float ay = deltaTime * viscosity / (cellSize.y * cellSize.y);
    float denominator = 1.0 + 2.0 * ax + 2.0 * ay;

    vec2 source = texelFetch(sourceTexture, cell, 0).rg;
    vec2 left = VelocityOrZero(cell + ivec2(-1, 0));
    vec2 right = VelocityOrZero(cell + ivec2(1, 0));
    vec2 bottom = VelocityOrZero(cell + ivec2(0, -1));
    vec2 top = VelocityOrZero(cell + ivec2(0, 1));

    FragColor = (source + ax * (left + right) + ay * (bottom + top)) / denominator;
}
```

- [ ] **Step 3: Create the scalar diffusion shader**

Create `src/Shaders/FluidSim/diffuse_scalar.frag`:

```glsl
#version 330 core
out float FragColor;

uniform sampler2D sourceTexture;
uniform sampler2D currentTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;
uniform float diffusion;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(currentTexture, 0);
    return clamp(cell, ivec2(0), gridSize - ivec2(1));
}

float Solid(ivec2 cell)
{
    return texelFetch(solidMaskTexture, ClampCell(cell), 0).r;
}

float ScalarNoFlux(ivec2 neighbor, ivec2 center)
{
    if (Solid(neighbor) > 0.5) {
        return texelFetch(currentTexture, center, 0).r;
    }
    return texelFetch(currentTexture, ClampCell(neighbor), 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = 0.0;
        return;
    }

    float ax = deltaTime * diffusion / (cellSize.x * cellSize.x);
    float ay = deltaTime * diffusion / (cellSize.y * cellSize.y);
    float denominator = 1.0 + 2.0 * ax + 2.0 * ay;

    float source = texelFetch(sourceTexture, cell, 0).r;
    float left = ScalarNoFlux(cell + ivec2(-1, 0), cell);
    float right = ScalarNoFlux(cell + ivec2(1, 0), cell);
    float bottom = ScalarNoFlux(cell + ivec2(0, -1), cell);
    float top = ScalarNoFlux(cell + ivec2(0, 1), cell);

    FragColor = (source + ax * (left + right) + ay * (bottom + top)) / denominator;
}
```

- [ ] **Step 4: Create projection shaders**

Create `src/Shaders/FluidSim/divergence.frag`:

```glsl
#version 330 core
out float FragColor;

uniform sampler2D velocityTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(velocityTexture, 0);
    return clamp(cell, ivec2(0), gridSize - ivec2(1));
}

float Solid(ivec2 cell)
{
    return texelFetch(solidMaskTexture, ClampCell(cell), 0).r;
}

vec2 Velocity(ivec2 cell)
{
    if (Solid(cell) > 0.5) {
        return vec2(0.0);
    }
    return texelFetch(velocityTexture, ClampCell(cell), 0).rg;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = 0.0;
        return;
    }

    vec2 left = Velocity(cell + ivec2(-1, 0));
    vec2 right = Velocity(cell + ivec2(1, 0));
    vec2 bottom = Velocity(cell + ivec2(0, -1));
    vec2 top = Velocity(cell + ivec2(0, 1));
    FragColor = 0.5 * (right.x - left.x) / cellSize.x + 0.5 * (top.y - bottom.y) / cellSize.y;
}
```

Create `src/Shaders/FluidSim/pressure_jacobi.frag`:

```glsl
#version 330 core
out float FragColor;

uniform sampler2D pressureTexture;
uniform sampler2D divergenceTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(pressureTexture, 0);
    return clamp(cell, ivec2(0), gridSize - ivec2(1));
}

float Solid(ivec2 cell)
{
    return texelFetch(solidMaskTexture, ClampCell(cell), 0).r;
}

float PressureNeumann(ivec2 neighbor, ivec2 center)
{
    float centerPressure = texelFetch(pressureTexture, center, 0).r;
    if (Solid(neighbor) > 0.5) {
        return centerPressure;
    }
    return texelFetch(pressureTexture, ClampCell(neighbor), 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = 0.0;
        return;
    }

    float invDx = 1.0 / cellSize.x;
    float invDy = 1.0 / cellSize.y;
    float invDx2 = invDx * invDx;
    float invDy2 = invDy * invDy;
    float denominator = 2.0 * (invDx2 + invDy2);

    float left = PressureNeumann(cell + ivec2(-1, 0), cell);
    float right = PressureNeumann(cell + ivec2(1, 0), cell);
    float bottom = PressureNeumann(cell + ivec2(0, -1), cell);
    float top = PressureNeumann(cell + ivec2(0, 1), cell);
    float divergence = texelFetch(divergenceTexture, cell, 0).r;

    FragColor = ((left + right) * invDx2 + (bottom + top) * invDy2 - divergence) / denominator;
}
```

Create `src/Shaders/FluidSim/subtract_gradient.frag`:

```glsl
#version 330 core
out vec2 FragColor;

uniform sampler2D velocityTexture;
uniform sampler2D pressureTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(velocityTexture, 0);
    return clamp(cell, ivec2(0), gridSize - ivec2(1));
}

float Solid(ivec2 cell)
{
    return texelFetch(solidMaskTexture, ClampCell(cell), 0).r;
}

float PressureNeumann(ivec2 neighbor, ivec2 center)
{
    float centerPressure = texelFetch(pressureTexture, center, 0).r;
    if (Solid(neighbor) > 0.5) {
        return centerPressure;
    }
    return texelFetch(pressureTexture, ClampCell(neighbor), 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = vec2(0.0);
        return;
    }

    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    float left = PressureNeumann(cell + ivec2(-1, 0), cell);
    float right = PressureNeumann(cell + ivec2(1, 0), cell);
    float bottom = PressureNeumann(cell + ivec2(0, -1), cell);
    float top = PressureNeumann(cell + ivec2(0, 1), cell);

    velocity.x -= 0.5 * (right - left) / cellSize.x;
    velocity.y -= 0.5 * (top - bottom) / cellSize.y;
    FragColor = velocity;
}
```

- [ ] **Step 5: Create advection and source shaders**

Create `src/Shaders/FluidSim/advect_velocity.frag`:

```glsl
#version 330 core
out vec2 FragColor;

uniform sampler2D sourceTexture;
uniform sampler2D velocityTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;

vec2 ClampUv(vec2 uv)
{
    vec2 gridSize = vec2(textureSize(sourceTexture, 0));
    vec2 halfTexel = 0.5 / gridSize;
    return clamp(uv, halfTexel, vec2(1.0) - halfTexel);
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (texelFetch(solidMaskTexture, cell, 0).r > 0.5) {
        FragColor = vec2(0.0);
        return;
    }

    vec2 gridSize = vec2(textureSize(sourceTexture, 0));
    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    vec2 cellPosition = vec2(cell) + vec2(0.5);
    vec2 backPosition = cellPosition - deltaTime * velocity / cellSize;
    vec2 uv = ClampUv(backPosition / gridSize);
    FragColor = texture(sourceTexture, uv).rg;
}
```

Create `src/Shaders/FluidSim/advect_scalar.frag`:

```glsl
#version 330 core
out float FragColor;

uniform sampler2D sourceTexture;
uniform sampler2D velocityTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;

vec2 ClampUv(vec2 uv)
{
    vec2 gridSize = vec2(textureSize(sourceTexture, 0));
    vec2 halfTexel = 0.5 / gridSize;
    return clamp(uv, halfTexel, vec2(1.0) - halfTexel);
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (texelFetch(solidMaskTexture, cell, 0).r > 0.5) {
        FragColor = 0.0;
        return;
    }

    vec2 gridSize = vec2(textureSize(sourceTexture, 0));
    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    vec2 cellPosition = vec2(cell) + vec2(0.5);
    vec2 backPosition = cellPosition - deltaTime * velocity / cellSize;
    vec2 uv = ClampUv(backPosition / gridSize);
    FragColor = texture(sourceTexture, uv).r;
}
```

Create `src/Shaders/FluidSim/apply_sources.frag`:

```glsl
#version 330 core
layout (location = 0) out vec2 OutVelocity;
layout (location = 1) out float OutDye;

uniform sampler2D velocityTexture;
uniform sampler2D dyeTexture;
uniform sampler2D solidMaskTexture;
uniform float deltaTime;
uniform float inflowVelocity;
uniform float dyeDecay;
uniform int frontalSource;

float Solid(ivec2 cell)
{
    ivec2 gridSize = textureSize(solidMaskTexture, 0);
    ivec2 clampedCell = clamp(cell, ivec2(0), gridSize - ivec2(1));
    return texelFetch(solidMaskTexture, clampedCell, 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    ivec2 gridSize = textureSize(velocityTexture, 0);

    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    float dye = max(texelFetch(dyeTexture, cell, 0).r - dyeDecay * deltaTime, 0.0);

    if (Solid(cell) > 0.5) {
        OutVelocity = vec2(0.0);
        OutDye = 0.0;
        return;
    }

    if (frontalSource == 0 && cell.x == 0) {
        velocity = vec2(inflowVelocity, 0.0);
        float y = float(cell.y) / max(float(gridSize.y - 1), 1.0);
        dye = (y > 0.45 && y < 0.55) ? 1.0 : 0.0;
    }

    if (frontalSource == 0 && cell.x == gridSize.x - 1) {
        velocity = texelFetch(velocityTexture, ivec2(gridSize.x - 2, cell.y), 0).rg;
    }

    if (cell.y == 0 || cell.y == gridSize.y - 1) {
        velocity.y = -velocity.y;
    }

    if (frontalSource == 1) {
        vec2 normal = vec2(0.0);
        bool boundary = false;
        if (Solid(cell + ivec2(-1, 0)) > 0.5) { normal.x += 1.0; boundary = true; }
        if (Solid(cell + ivec2(1, 0)) > 0.5) { normal.x -= 1.0; boundary = true; }
        if (Solid(cell + ivec2(0, -1)) > 0.5) { normal.y += 1.0; boundary = true; }
        if (Solid(cell + ivec2(0, 1)) > 0.5) { normal.y -= 1.0; boundary = true; }
        if (boundary && length(normal) > 0.0) {
            velocity = normalize(normal) * 2.0;
            dye = 1.0;
        }
    }

    OutVelocity = velocity;
    OutDye = dye;
}
```

- [ ] **Step 6: Load the new shaders**

In `GpuFluidSolver::LoadShaders`, append:

```cpp
    m_DiffuseVelocityShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/diffuse_velocity.frag");
    m_DiffuseScalarShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/diffuse_scalar.frag");
    m_DivergenceShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/divergence.frag");
    m_PressureJacobiShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/pressure_jacobi.frag");
    m_SubtractGradientShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/subtract_gradient.frag");
    m_AdvectVelocityShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/advect_velocity.frag");
    m_AdvectScalarShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/advect_scalar.frag");
    m_ApplySourcesShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/apply_sources.frag");
```

In `DestroyResources`, delete the added programs:

```cpp
    glDeleteProgram(m_DiffuseVelocityShader.ID);
    glDeleteProgram(m_DiffuseScalarShader.ID);
    glDeleteProgram(m_DivergenceShader.ID);
    glDeleteProgram(m_PressureJacobiShader.ID);
    glDeleteProgram(m_SubtractGradientShader.ID);
    glDeleteProgram(m_AdvectVelocityShader.ID);
    glDeleteProgram(m_AdvectScalarShader.ID);
    glDeleteProgram(m_ApplySourcesShader.ID);
```

- [ ] **Step 7: Implement single-target pass helpers**

Add this helper in `src/GpuFluidSolver.cpp`:

```cpp
void GpuFluidSolver::BindTexture(Shader& shader, const char* name, GLuint texture, GLint unit)
{
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_2D, texture);
    shader.setInt(name, unit);
}
```

- [ ] **Step 8: Implement pass orchestration**

Replace `GpuFluidSolver::Step` with:

```cpp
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
```

Add these methods:

```cpp
void GpuFluidSolver::DiffuseVelocity(float deltaTime)
{
    if (m_Viscosity <= 0.0f) {
        return;
    }
    for (int i = 0; i < m_Iterations; i++) {
        m_DiffuseVelocityShader.use();
        BindCommonUniforms(m_DiffuseVelocityShader, deltaTime);
        BindTexture(m_DiffuseVelocityShader, "sourceTexture", m_Velocity[0], 0);
        BindTexture(m_DiffuseVelocityShader, "currentTexture", m_Velocity[1], 1);
        BindTexture(m_DiffuseVelocityShader, "solidMaskTexture", m_SolidMaskTexture, 2);
        RenderToTexture(m_Velocity[1], m_DiffuseVelocityShader);
        Swap(m_Velocity);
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
}

void GpuFluidSolver::ApplySources(float deltaTime)
{
    GLuint attachments[2] = { GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1 };
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_Velocity[1], 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, m_Dye[1], 0);
    glDrawBuffers(2, attachments);
    glViewport(0, 0, m_Width, m_Height);

    m_ApplySourcesShader.use();
    BindCommonUniforms(m_ApplySourcesShader, deltaTime);
    BindTexture(m_ApplySourcesShader, "velocityTexture", m_Velocity[0], 0);
    BindTexture(m_ApplySourcesShader, "dyeTexture", m_Dye[0], 1);
    BindTexture(m_ApplySourcesShader, "solidMaskTexture", m_SolidMaskTexture, 2);
    DrawFullscreenQuad();

    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    Swap(m_Velocity);
    Swap(m_Dye);
}

void GpuFluidSolver::DiffuseDye(float deltaTime)
{
    if (m_Diffusion <= 0.0f) {
        return;
    }
    for (int i = 0; i < m_Iterations; i++) {
        m_DiffuseScalarShader.use();
        BindCommonUniforms(m_DiffuseScalarShader, deltaTime);
        BindTexture(m_DiffuseScalarShader, "sourceTexture", m_Dye[0], 0);
        BindTexture(m_DiffuseScalarShader, "currentTexture", m_Dye[1], 1);
        BindTexture(m_DiffuseScalarShader, "solidMaskTexture", m_SolidMaskTexture, 2);
        RenderToTexture(m_Dye[1], m_DiffuseScalarShader);
        Swap(m_Dye);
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
}

void GpuFluidSolver::ComputeDivergence()
{
    m_DivergenceShader.use();
    BindCommonUniforms(m_DivergenceShader, 0.0f);
    BindTexture(m_DivergenceShader, "velocityTexture", m_Velocity[0], 0);
    BindTexture(m_DivergenceShader, "solidMaskTexture", m_SolidMaskTexture, 1);
    RenderToTexture(m_DivergenceTexture, m_DivergenceShader);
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
}
```

- [ ] **Step 9: Build the app target**

Run:

```bash
cmake --build build --target OpenGL-CFD -j 8
```

Expected: app builds and all GLSL files are copied into `build/src/Shaders/FluidSim`.

- [ ] **Step 10: Commit**

```bash
git add src/GpuFluidSolver.h src/GpuFluidSolver.cpp src/Shaders/FluidSim
git commit -m "feat: run fluid passes on gpu"
```

## Task 5: Application GPU Solver Integration

**Files:**
- Modify: `src/Application.h:9-39`
- Modify: `src/Application.cpp:1-300`
- Test: app build target `OpenGL-CFD`

- [ ] **Step 1: Replace the app solver type**

In `src/Application.h`, replace the CPU solver forward declaration and member:

```cpp
class GpuFluidSolver;
class Renderer;
class Mesh;
class Slicer;
```

Replace:

```cpp
std::unique_ptr<FluidSolver> m_Solver;
```

with:

```cpp
std::unique_ptr<GpuFluidSolver> m_Solver;
```

- [ ] **Step 2: Include the GPU solver in the app implementation**

In `src/Application.cpp`, replace:

```cpp
#include "FluidSolver.h"
```

with:

```cpp
#include "GpuFluidSolver.h"
```

- [ ] **Step 3: Instantiate the GPU solver**

In the constructor, keep the grid size unchanged:

```cpp
    m_Solver = std::make_unique<GpuFluidSolver>(256, 128);
    m_Renderer = std::make_unique<Renderer>();
    m_Slicer = std::make_unique<Slicer>(256, 128);
```

- [ ] **Step 4: Keep rendering calls unchanged**

Do not change this render call shape:

```cpp
m_Renderer->Draw(*m_Solver, display_w, display_h, viewProjection);
```

The overload from Task 3 should route it to GPU texture rendering.

- [ ] **Step 5: Update diagnostics type in the UI**

Replace:

```cpp
const FluidSolver::Diagnostics& diagnostics = m_Solver->GetDiagnostics();
```

with:

```cpp
const GpuFluidSolver::Diagnostics& diagnostics = m_Solver->GetDiagnostics();
```

- [ ] **Step 6: Add force estimate UI**

After pressure residual display, add:

```cpp
                const ForceDiagnostics& forces = m_Solver->GetForceDiagnostics();
                ImGui::SeparatorText("Force Estimates");
                ImGui::SliderFloat("Reference Density", &m_Solver->m_ReferenceDensity, 0.1f, 5.0f, "%.3f");
                ImGui::SliderFloat("Reference Length", &m_Solver->m_ReferenceLength, 0.01f, 2.0f, "%.3f");
                ImGui::SliderInt("Metrics Interval", &m_Solver->m_DiagnosticsUpdateInterval, 1, 60);
                ImGui::Text("Drag estimate %.6f", forces.drag);
                ImGui::Text("Lift estimate %.6f", forces.lift);
                ImGui::Text("Cd estimate %.6f", forces.dragCoefficient);
                ImGui::Text("Cl estimate %.6f", forces.liftCoefficient);
```

- [ ] **Step 7: Build the app target**

Run:

```bash
cmake --build build --target OpenGL-CFD -j 8
```

Expected: app builds with GPU solver ownership.

- [ ] **Step 8: Run CPU tests**

Run:

```bash
ctest --test-dir build --output-on-failure
```

Expected: `FluidSolverDiagnosticsTest` and `SimulationMetricsTest` pass.

- [ ] **Step 9: Commit**

```bash
git add src/Application.h src/Application.cpp
git commit -m "feat: use gpu solver in application"
```

## Task 6: GPU Drag And Lift Reduction

**Files:**
- Modify: `src/GpuFluidSolver.h`
- Modify: `src/GpuFluidSolver.cpp`
- Modify: `src/Shader.h`
- Create: `src/Shaders/FluidSim/force.frag`
- Create: `src/Shaders/FluidSim/reduce_sum.frag`
- Test: app build target `OpenGL-CFD`

- [ ] **Step 1: Add force textures and methods**

In `src/GpuFluidSolver.h`, add:

```cpp
GLuint m_ForceTexture = 0;
GLuint m_ReductionTextures[2] = { 0, 0 };
int m_ReductionWidth = 1;
int m_ReductionHeight = 1;
Shader m_ForceShader;
Shader m_ReduceSumShader;
```

Add private methods:

```cpp
void InitReductionTextures();
void ComputeForceEstimates();
GLuint CreateSizedTexture(TextureFormat format, int width, int height) const;
void RenderReduction(GLuint source, GLuint destination, int sourceWidth, int sourceHeight, int destinationWidth, int destinationHeight);
```

- [ ] **Step 2: Create the force shader**

Create `src/Shaders/FluidSim/force.frag`:

```glsl
#version 330 core
out vec2 FragColor;

uniform sampler2D velocityTexture;
uniform sampler2D pressureTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float viscosity;

float Solid(ivec2 cell)
{
    ivec2 gridSize = textureSize(solidMaskTexture, 0);
    ivec2 clampedCell = clamp(cell, ivec2(0), gridSize - ivec2(1));
    return texelFetch(solidMaskTexture, clampedCell, 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = vec2(0.0);
        return;
    }

    vec2 normal = vec2(0.0);
    bool boundary = false;
    if (Solid(cell + ivec2(-1, 0)) > 0.5) { normal.x += 1.0; boundary = true; }
    if (Solid(cell + ivec2(1, 0)) > 0.5) { normal.x -= 1.0; boundary = true; }
    if (Solid(cell + ivec2(0, -1)) > 0.5) { normal.y += 1.0; boundary = true; }
    if (Solid(cell + ivec2(0, 1)) > 0.5) { normal.y -= 1.0; boundary = true; }

    if (!boundary || length(normal) == 0.0) {
        FragColor = vec2(0.0);
        return;
    }

    normal = normalize(normal);
    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    vec2 pressureForce = texelFetch(pressureTexture, cell, 0).r * normal;
    vec2 shearEstimate = -viscosity * velocity / max(max(cellSize.x, cellSize.y), 0.000001);
    FragColor = pressureForce + shearEstimate;
}
```

- [ ] **Step 3: Create the reduction shader**

Create `src/Shaders/FluidSim/reduce_sum.frag`:

```glsl
#version 330 core
out vec2 FragColor;

uniform sampler2D sourceTexture;
uniform ivec2 sourceSize;

void main()
{
    ivec2 outCell = ivec2(gl_FragCoord.xy);
    ivec2 baseCell = outCell * 2;
    vec2 sumValue = vec2(0.0);

    for (int y = 0; y < 2; y++) {
        for (int x = 0; x < 2; x++) {
            ivec2 sourceCell = baseCell + ivec2(x, y);
            if (sourceCell.x < sourceSize.x && sourceCell.y < sourceSize.y) {
                sumValue += texelFetch(sourceTexture, sourceCell, 0).rg;
            }
        }
    }

    FragColor = sumValue;
}
```

- [ ] **Step 4: Allocate force and reduction textures**

In `InitTextures`, add:

```cpp
    m_ForceTexture = CreateTexture(TextureFormat::Velocity);
    InitReductionTextures();
```

Add these methods:

```cpp
GLuint GpuFluidSolver::CreateSizedTexture(TextureFormat format, int width, int height) const
{
    GLuint texture = 0;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    if (format == TextureFormat::Velocity) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, width, height, 0, GL_RG, GL_FLOAT, nullptr);
    } else {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, width, height, 0, GL_RED, GL_FLOAT, nullptr);
    }
    return texture;
}

void GpuFluidSolver::InitReductionTextures()
{
    m_ReductionWidth = (m_Width + 1) / 2;
    m_ReductionHeight = (m_Height + 1) / 2;
    m_ReductionTextures[0] = CreateSizedTexture(TextureFormat::Velocity, m_ReductionWidth, m_ReductionHeight);
    m_ReductionTextures[1] = CreateSizedTexture(TextureFormat::Velocity, std::max(1, (m_ReductionWidth + 1) / 2), std::max(1, (m_ReductionHeight + 1) / 2));
}
```

In `DestroyResources`, add:

```cpp
    glDeleteTextures(1, &m_ForceTexture);
    glDeleteTextures(2, m_ReductionTextures);
    glDeleteProgram(m_ForceShader.ID);
    glDeleteProgram(m_ReduceSumShader.ID);
```

- [ ] **Step 5: Load force shaders**

In `LoadShaders`, add:

```cpp
    m_ForceShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/force.frag");
    m_ReduceSumShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/reduce_sum.frag");
```

- [ ] **Step 6: Add integer vector uniforms and implement reduction readback**

In `src/Shader.h`, add this method after the existing `setVec2` overloads:

```cpp
void setIVec2(const std::string &name, int x, int y) const
{
    glUniform2i(glGetUniformLocation(ID, name.c_str()), x, y);
}
```

Add:

```cpp
void GpuFluidSolver::RenderReduction(GLuint source, GLuint destination, int sourceWidth, int sourceHeight, int destinationWidth, int destinationHeight)
{
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, destination, 0);
    glViewport(0, 0, destinationWidth, destinationHeight);

    m_ReduceSumShader.use();
    BindTexture(m_ReduceSumShader, "sourceTexture", source, 0);
    m_ReduceSumShader.setIVec2("sourceSize", sourceWidth, sourceHeight);
    DrawFullscreenQuad();

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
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
        int destinationWidth = std::max(1, (sourceWidth + 1) / 2);
        int destinationHeight = std::max(1, (sourceHeight + 1) / 2);
        GLuint destination = m_ReductionTextures[ping];
        RenderReduction(source, destination, sourceWidth, sourceHeight, destinationWidth, destinationHeight);
        source = destination;
        sourceWidth = destinationWidth;
        sourceHeight = destinationHeight;
        ping = 1 - ping;
    }

    float force[2] = { 0.0f, 0.0f };
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, source, 0);
    glReadPixels(0, 0, 1, 1, GL_RG, GL_FLOAT, force);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    m_ForceDiagnostics = BuildForceDiagnostics(force[0], force[1], m_ReferenceDensity, m_InflowVelocity, m_ReferenceLength);
}
```

- [ ] **Step 7: Call force reduction from throttled metrics**

In `UpdateReducedMetricsIfNeeded`, replace the zero-force assignment with:

```cpp
    ComputeForceEstimates();
```

- [ ] **Step 8: Build the app target**

Run:

```bash
cmake --build build --target OpenGL-CFD -j 8
```

Expected: app builds and `sourceSize` is sent through `setIVec2`.

- [ ] **Step 9: Commit**

```bash
git add src/GpuFluidSolver.h src/GpuFluidSolver.cpp src/Shader.h src/Shaders/FluidSim/force.frag src/Shaders/FluidSim/reduce_sum.frag
git commit -m "feat: estimate drag and lift on gpu"
```

## Task 7: GPU Diagnostics Reduction

**Files:**
- Modify: `src/GpuFluidSolver.h`
- Modify: `src/GpuFluidSolver.cpp`
- Create: `src/Shaders/FluidSim/diagnostics.frag`
- Create: `src/Shaders/FluidSim/reduce_diagnostics.frag`
- Test: app build target `OpenGL-CFD`

- [ ] **Step 1: Add diagnostics resources**

In `src/GpuFluidSolver.h`, add:

```cpp
GLuint m_DiagnosticsTexture = 0;
GLuint m_DiagnosticsReductionTextures[2] = { 0, 0 };
Shader m_DiagnosticsShader;
Shader m_ReduceDiagnosticsShader;
```

Add private method:

```cpp
void ComputeDiagnostics(float deltaTime);
```

- [ ] **Step 2: Create the diagnostics shader**

Create `src/Shaders/FluidSim/diagnostics.frag`:

```glsl
#version 330 core
out vec4 FragColor;

uniform sampler2D velocityTexture;
uniform sampler2D pressureTexture;
uniform sampler2D divergenceTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;

float Solid(ivec2 cell)
{
    ivec2 gridSize = textureSize(solidMaskTexture, 0);
    ivec2 clampedCell = clamp(cell, ivec2(0), gridSize - ivec2(1));
    return texelFetch(solidMaskTexture, clampedCell, 0).r;
}

float Pressure(ivec2 cell)
{
    ivec2 gridSize = textureSize(pressureTexture, 0);
    ivec2 clampedCell = clamp(cell, ivec2(0), gridSize - ivec2(1));
    return texelFetch(pressureTexture, clampedCell, 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = vec4(0.0);
        return;
    }

    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    float divergence = abs(texelFetch(divergenceTexture, cell, 0).r);
    float cfl = deltaTime * (abs(velocity.x) / cellSize.x + abs(velocity.y) / cellSize.y);

    float invDx = 1.0 / cellSize.x;
    float invDy = 1.0 / cellSize.y;
    float invDx2 = invDx * invDx;
    float invDy2 = invDy * invDy;
    float pCenter = Pressure(cell);
    float laplacian =
        (Pressure(cell + ivec2(-1, 0)) - 2.0 * pCenter + Pressure(cell + ivec2(1, 0))) * invDx2 +
        (Pressure(cell + ivec2(0, -1)) - 2.0 * pCenter + Pressure(cell + ivec2(0, 1))) * invDy2;
    float residual = abs(laplacian - texelFetch(divergenceTexture, cell, 0).r);

    FragColor = vec4(divergence, divergence, cfl, residual);
}
```

- [ ] **Step 3: Allocate diagnostics textures**

Add a `Vec4` value to `TextureFormat`:

```cpp
Vec4
```

Extend texture creation:

```cpp
if (format == TextureFormat::Vec4) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, width, height, 0, GL_RGBA, GL_FLOAT, nullptr);
} else if (format == TextureFormat::Velocity) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, width, height, 0, GL_RG, GL_FLOAT, nullptr);
} else {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, width, height, 0, GL_RED, GL_FLOAT, nullptr);
}
```

In `InitTextures`, add:

```cpp
    m_DiagnosticsTexture = CreateTexture(TextureFormat::Vec4);
    m_DiagnosticsReductionTextures[0] = CreateSizedTexture(TextureFormat::Vec4, m_ReductionWidth, m_ReductionHeight);
    m_DiagnosticsReductionTextures[1] = CreateSizedTexture(TextureFormat::Vec4, std::max(1, (m_ReductionWidth + 1) / 2), std::max(1, (m_ReductionHeight + 1) / 2));
```

In `DestroyResources`, add:

```cpp
    glDeleteTextures(1, &m_DiagnosticsTexture);
    glDeleteTextures(2, m_DiagnosticsReductionTextures);
    glDeleteProgram(m_DiagnosticsShader.ID);
```

- [ ] **Step 4: Create the diagnostics reduction shader**

Create `src/Shaders/FluidSim/reduce_diagnostics.frag`:

```glsl
#version 330 core
out vec4 FragColor;

uniform sampler2D sourceTexture;
uniform ivec2 sourceSize;

void main()
{
    ivec2 outCell = ivec2(gl_FragCoord.xy);
    ivec2 baseCell = outCell * 2;
    vec4 reduced = vec4(0.0);

    for (int y = 0; y < 2; y++) {
        for (int x = 0; x < 2; x++) {
            ivec2 sourceCell = baseCell + ivec2(x, y);
            if (sourceCell.x < sourceSize.x && sourceCell.y < sourceSize.y) {
                vec4 value = texelFetch(sourceTexture, sourceCell, 0);
                reduced.x = max(reduced.x, value.x);
                reduced.y += value.y;
                reduced.z = max(reduced.z, value.z);
                reduced.w = max(reduced.w, value.w);
            }
        }
    }

    FragColor = reduced;
}
```

- [ ] **Step 5: Load and compute diagnostics**

In `LoadShaders`, add:

```cpp
    m_DiagnosticsShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/diagnostics.frag");
    m_ReduceDiagnosticsShader.Load("src/Shaders/FluidSim/fullscreen.vert", "src/Shaders/FluidSim/reduce_diagnostics.frag");
```

Add:

```cpp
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

    while (sourceWidth > 1 || sourceHeight > 1) {
        int destinationWidth = std::max(1, (sourceWidth + 1) / 2);
        int destinationHeight = std::max(1, (sourceHeight + 1) / 2);
        GLuint destination = m_DiagnosticsReductionTextures[ping];

        glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, destination, 0);
        glViewport(0, 0, destinationWidth, destinationHeight);
        m_ReduceDiagnosticsShader.use();
        BindTexture(m_ReduceDiagnosticsShader, "sourceTexture", source, 0);
        m_ReduceDiagnosticsShader.setIVec2("sourceSize", sourceWidth, sourceHeight);
        DrawFullscreenQuad();
        glBindFramebuffer(GL_FRAMEBUFFER, 0);

        source = destination;
        sourceWidth = destinationWidth;
        sourceHeight = destinationHeight;
        ping = 1 - ping;
    }

    float values[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    glBindFramebuffer(GL_FRAMEBUFFER, m_FBO);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, source, 0);
    glReadPixels(0, 0, 1, 1, GL_RGBA, GL_FLOAT, values);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    const float fluidCellCount = static_cast<float>(std::max(1, m_Size));
    m_Diagnostics.maxDivergence = values[0];
    m_Diagnostics.averageDivergence = values[1] / fluidCellCount;
    m_Diagnostics.cfl = values[2];
    m_Diagnostics.pressureResidual = values[3];
}
```

- [ ] **Step 6: Call diagnostics from throttled metrics**

In `UpdateReducedMetricsIfNeeded`, call both metrics:

```cpp
    ComputeDiagnostics(deltaTime);
    ComputeForceEstimates();
```

- [ ] **Step 7: Build and run CPU tests**

Run:

```bash
cmake --build build --target OpenGL-CFD -j 8
ctest --test-dir build --output-on-failure
```

Expected: app builds and CPU tests pass.

- [ ] **Step 8: Commit**

```bash
git add src/GpuFluidSolver.h src/GpuFluidSolver.cpp src/Shaders/FluidSim/diagnostics.frag src/Shaders/FluidSim/reduce_diagnostics.frag
git commit -m "feat: reduce gpu solver diagnostics"
```

## Task 8: Documentation And Runtime Verification

**Files:**
- Modify: `README.md`
- Optional runtime artifact: `docs/screenshots/main-window.png`
- Test: app runtime manual check

- [ ] **Step 1: Update README feature list**

In `README.md`, change the opening description to say:

```markdown
Interactive 2D incompressible flow visualization around simple obstacles and imported glTF geometry. The app combines an OpenGL 3.3 GPU solver, Dear ImGui controls, and a mesh slicer that turns a 3D model cross-section into a 2D obstacle mask. The CPU solver remains as a reference implementation for tests.
```

In the feature list, replace the CPU solver bullet with:

```markdown
- OpenGL 3.3 fragment-shader fluid simulation using floating-point textures and framebuffer ping-pong passes.
- Throttled GPU readback for diagnostics and educational drag/lift estimates.
```

- [ ] **Step 2: Update limitations**

In `README.md`, replace the limitation about drag and lift not being implemented with:

```markdown
- Drag, lift, Cd, and Cl are educational estimates from the 2D pressure/velocity fields, not validated aerodynamic measurements.
```

Replace the limitation about per-frame uploads with:

```markdown
- The interactive solver keeps simulation fields on the GPU, but diagnostics and force estimates still use small throttled readbacks that can affect frame pacing if updated too frequently.
```

- [ ] **Step 3: Build the app**

Run:

```bash
cmake --build build --target OpenGL-CFD -j 8
```

Expected: app builds successfully.

- [ ] **Step 4: Run automated tests**

Run:

```bash
ctest --test-dir build --output-on-failure
```

Expected: all tests pass.

- [ ] **Step 5: Launch the app for manual verification**

Run:

```bash
cd build
./OpenGL-CFD
```

Expected manual checks:

- Velocity display is nonblank and changes over time.
- Dye display shows inlet dye in wind-tunnel mode.
- Pressure display is nonblank after a few frames.
- Reset Obstacle restores the airfoil mask.
- Loading `assets/car.gltf` updates the obstacle mask.
- Drag and lift values remain finite.
- Changing inflow velocity changes Cd/Cl values.
- Increasing Metrics Interval reduces readback frequency.

- [ ] **Step 6: Commit**

```bash
git add README.md
git commit -m "docs: describe gpu solver and force estimates"
```

## Self-Review Notes

- Spec coverage: GPU fragment-pass backend is covered by Tasks 2-5. Direct renderer sampling is covered by Task 3. Drag/lift estimates and reduced readback are covered by Task 6. Throttled diagnostics are covered by Task 7. README limitation updates are covered by Task 8. CPU solver retention and tests are covered by Task 1 and repeated CTest steps.
- Scope check: The plan avoids OpenGL 4.3 compute shaders, keeps mesh import and slicing unchanged except for mask upload, and keeps the CPU solver as a reference.
- Type consistency: `FlowDiagnostics`, `ForceDiagnostics`, `GpuFluidSolver::Diagnostics`, and renderer overload signatures are consistent across tasks.
- Reduction consistency: Task 6 uses sum reduction for forces. Task 7 uses max/sum reduction for diagnostics so the UI labels remain accurate.
