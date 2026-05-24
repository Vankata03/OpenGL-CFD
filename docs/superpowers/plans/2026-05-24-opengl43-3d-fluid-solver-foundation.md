# OpenGL 4.3 3D Fluid Solver Foundation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the first runnable true-3D fluid mode using OpenGL 4.3 compute shaders, primitive 3D obstacles, and basic 3D visualization.

**Architecture:** Add a separate `GpuFluidSolver3D` and `Renderer3D` beside the existing 2D solver and renderer. Use 3D textures and compute shaders for solver state, with a UI mode selector that keeps the existing 2D path intact.

**Tech Stack:** C++17, CMake, GLFW, GLAD regenerated for OpenGL 4.3 core, OpenGL 4.3 compute shaders, GLM, Dear ImGui.

---

## Scope Check

The design spec covers core 3D simulation, rendering, UI, mesh voxelization, diagnostics, and 3D force estimates. This plan implements the foundation that must exist before voxelization and force estimates are meaningful:

- OpenGL 4.3 context and loader support
- compute shader loading and dispatch helpers
- true 3D simulation textures and passes
- primitive 3D obstacle mask
- basic 3D smoke/slice rendering
- UI mode switching and debug controls

Mesh voxelization and 3D force estimates should be planned as separate implementation documents after this foundation runs, because each can be tested independently against the solver created here.

## File Structure

- Create `src/FluidGrid3D.h`: pure helper types for 3D dimensions, dispatch group math, and cell sizing.
- Create `tests/FluidGrid3DTest.cpp`: unit tests for 3D helper math.
- Create `src/OpenGLCapabilities.h` and `src/OpenGLCapabilities.cpp`: runtime OpenGL version/capability checks and pure version helper functions.
- Create `tests/OpenGLCapabilitiesTest.cpp`: tests for version helper functions without requiring a GL context.
- Modify `src/Shader.h`: add compute shader loading and `setIVec3`.
- Modify `CMakeLists.txt`: add new tests and document/use the regenerated GLAD 4.3 loader.
- Replace `vendor/glad/include/glad/glad.h` and `vendor/glad/src/glad.c`: regenerate for OpenGL 4.3 core.
- Create `src/GpuFluidSolver3D.h` and `src/GpuFluidSolver3D.cpp`: own 3D solver textures, compute programs, dispatch helpers, primitive mask setup, and stepping.
- Create `src/Shaders/FluidSim3D/*.comp`: compute passes for clear, boundaries, sources, advection, divergence, pressure solve, gradient subtraction, and diagnostics texture preparation.
- Create `src/Renderer3D.h` and `src/Renderer3D.cpp`: render smoke volume and debug slices from 3D solver textures.
- Create `src/Shaders/volume.vert`, `src/Shaders/volume.frag`, `src/Shaders/slice3d.vert`, and `src/Shaders/slice3d.frag`: first 3D visualization shaders.
- Modify `src/Application.h` and `src/Application.cpp`: add solver mode selection, OpenGL 4.3 capability gating, 3D solver ownership, 3D renderer ownership, and 3D UI controls.
- Modify `README.md`: document OpenGL 4.3 requirement for 3D mode and VM limitations.

---

### Task 1: Add 3D Grid Helper Math

**Files:**
- Create: `src/FluidGrid3D.h`
- Create: `tests/FluidGrid3DTest.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write the failing test**

Create `tests/FluidGrid3DTest.cpp`:

```cpp
#include "FluidGrid3D.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
bool NearlyEqual(float lhs, float rhs, float tolerance)
{
    return std::abs(lhs - rhs) <= tolerance;
}
}

int main()
{
    const FluidGrid3D grid(96, 48, 48, 1.0f, 0.5f, 0.5f);

    if (grid.width != 96 || grid.height != 48 || grid.depth != 48) {
        std::cerr << "Unexpected grid dimensions\n";
        return 1;
    }

    if (grid.CellCount() != 96 * 48 * 48) {
        std::cerr << "Unexpected cell count\n";
        return 1;
    }

    if (!NearlyEqual(grid.dx, 1.0f / 94.0f, 0.000001f) ||
        !NearlyEqual(grid.dy, 0.5f / 46.0f, 0.000001f) ||
        !NearlyEqual(grid.dz, 0.5f / 46.0f, 0.000001f)) {
        std::cerr << "Unexpected cell sizes\n";
        return 1;
    }

    if (grid.Index(2, 3, 4) != 2 + 3 * 96 + 4 * 96 * 48) {
        std::cerr << "Unexpected flattened index\n";
        return 1;
    }

    const DispatchSize dispatch = CalculateDispatchSize(96, 48, 48, 8, 8, 4);
    if (dispatch.groupsX != 12 || dispatch.groupsY != 6 || dispatch.groupsZ != 12) {
        std::cerr << "Unexpected exact dispatch size\n";
        return 1;
    }

    const DispatchSize rounded = CalculateDispatchSize(97, 49, 50, 8, 8, 4);
    if (rounded.groupsX != 13 || rounded.groupsY != 7 || rounded.groupsZ != 13) {
        std::cerr << "Unexpected rounded dispatch size\n";
        return 1;
    }

    bool threw = false;
    try {
        FluidGrid3D invalid(2, 48, 48, 1.0f, 0.5f, 0.5f);
    } catch (const std::invalid_argument&) {
        threw = true;
    }

    if (!threw) {
        std::cerr << "Expected invalid dimensions to throw\n";
        return 1;
    }

    return 0;
}
```

- [ ] **Step 2: Register the failing test**

Add this block to `CMakeLists.txt` after `SimulationMetricsTest`:

```cmake
add_executable(FluidGrid3DTest
    tests/FluidGrid3DTest.cpp
)
target_include_directories(FluidGrid3DTest PRIVATE src)
add_test(NAME FluidGrid3DTest COMMAND FluidGrid3DTest)
```

- [ ] **Step 3: Run the test to verify it fails**

Run:

```bash
cmake --build build -j 8
```

Expected: compile failure because `FluidGrid3D.h`, `FluidGrid3D`, `DispatchSize`, and `CalculateDispatchSize` do not exist.

- [ ] **Step 4: Add the minimal helper implementation**

Create `src/FluidGrid3D.h`:

```cpp
#pragma once

#include <stdexcept>

struct DispatchSize {
    int groupsX = 1;
    int groupsY = 1;
    int groupsZ = 1;
};

inline int CeilDivide(int value, int divisor)
{
    if (value <= 0 || divisor <= 0) {
        throw std::invalid_argument("CeilDivide expects positive values");
    }
    return (value + divisor - 1) / divisor;
}

inline DispatchSize CalculateDispatchSize(int width, int height, int depth, int groupX, int groupY, int groupZ)
{
    return {
        CeilDivide(width, groupX),
        CeilDivide(height, groupY),
        CeilDivide(depth, groupZ)
    };
}

struct FluidGrid3D {
    int width = 0;
    int height = 0;
    int depth = 0;
    float domainWidth = 1.0f;
    float domainHeight = 0.5f;
    float domainDepth = 0.5f;
    float dx = 1.0f;
    float dy = 1.0f;
    float dz = 1.0f;

    FluidGrid3D(int gridWidth, int gridHeight, int gridDepth,
                float worldWidth, float worldHeight, float worldDepth)
        : width(gridWidth), height(gridHeight), depth(gridDepth),
          domainWidth(worldWidth), domainHeight(worldHeight), domainDepth(worldDepth)
    {
        if (width < 3 || height < 3 || depth < 3) {
            throw std::invalid_argument("FluidGrid3D dimensions must be at least 3x3x3");
        }
        if (domainWidth <= 0.0f || domainHeight <= 0.0f || domainDepth <= 0.0f) {
            throw std::invalid_argument("FluidGrid3D domain dimensions must be positive");
        }

        dx = domainWidth / static_cast<float>(width - 2);
        dy = domainHeight / static_cast<float>(height - 2);
        dz = domainDepth / static_cast<float>(depth - 2);
    }

    int CellCount() const
    {
        return width * height * depth;
    }

    int Index(int x, int y, int z) const
    {
        return x + y * width + z * width * height;
    }
};
```

- [ ] **Step 5: Run the test to verify it passes**

Run:

```bash
cmake --build build -j 8
ctest --test-dir build --output-on-failure -R FluidGrid3DTest
```

Expected: `FluidGrid3DTest` passes.

- [ ] **Step 6: Commit**

```bash
git add CMakeLists.txt src/FluidGrid3D.h tests/FluidGrid3DTest.cpp
git commit -m "test: add 3d grid helper coverage"
```

---

### Task 2: Add OpenGL 4.3 Capability Helpers

**Files:**
- Create: `src/OpenGLCapabilities.h`
- Create: `src/OpenGLCapabilities.cpp`
- Create: `tests/OpenGLCapabilitiesTest.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Write the failing test**

Create `tests/OpenGLCapabilitiesTest.cpp`:

```cpp
#include "OpenGLCapabilities.h"

#include <iostream>

int main()
{
    if (!IsOpenGLVersionAtLeast(4, 3, 4, 3)) {
        std::cerr << "Expected 4.3 to satisfy 4.3\n";
        return 1;
    }

    if (!IsOpenGLVersionAtLeast(4, 6, 4, 3)) {
        std::cerr << "Expected 4.6 to satisfy 4.3\n";
        return 1;
    }

    if (IsOpenGLVersionAtLeast(4, 2, 4, 3)) {
        std::cerr << "Expected 4.2 to fail 4.3\n";
        return 1;
    }

    if (IsOpenGLVersionAtLeast(3, 3, 4, 3)) {
        std::cerr << "Expected 3.3 to fail 4.3\n";
        return 1;
    }

    if (!SupportsComputeShaders(4, 3)) {
        std::cerr << "Expected OpenGL 4.3 to support compute shaders\n";
        return 1;
    }

    if (SupportsComputeShaders(4, 2)) {
        std::cerr << "Expected OpenGL 4.2 to not support core compute shaders\n";
        return 1;
    }

    return 0;
}
```

- [ ] **Step 2: Register the failing test**

Add this block to `CMakeLists.txt`:

```cmake
add_executable(OpenGLCapabilitiesTest
    tests/OpenGLCapabilitiesTest.cpp
    src/OpenGLCapabilities.cpp
)
target_include_directories(OpenGLCapabilitiesTest PRIVATE src vendor/glad/include)
target_link_libraries(OpenGLCapabilitiesTest PRIVATE glad)
add_test(NAME OpenGLCapabilitiesTest COMMAND OpenGLCapabilitiesTest)
```

- [ ] **Step 3: Run the test to verify it fails**

Run:

```bash
cmake --build build -j 8
```

Expected: compile failure because `OpenGLCapabilities.h` does not exist.

- [ ] **Step 4: Add capability helpers**

Create `src/OpenGLCapabilities.h`:

```cpp
#pragma once

struct OpenGLVersion {
    int major = 0;
    int minor = 0;
};

bool IsOpenGLVersionAtLeast(int actualMajor, int actualMinor, int requiredMajor, int requiredMinor);
bool SupportsComputeShaders(int major, int minor);
OpenGLVersion QueryOpenGLVersion();
bool RuntimeSupportsOpenGL43();
```

Create `src/OpenGLCapabilities.cpp`:

```cpp
#include "OpenGLCapabilities.h"

#include <glad/glad.h>

bool IsOpenGLVersionAtLeast(int actualMajor, int actualMinor, int requiredMajor, int requiredMinor)
{
    if (actualMajor > requiredMajor) {
        return true;
    }
    if (actualMajor < requiredMajor) {
        return false;
    }
    return actualMinor >= requiredMinor;
}

bool SupportsComputeShaders(int major, int minor)
{
    return IsOpenGLVersionAtLeast(major, minor, 4, 3);
}

OpenGLVersion QueryOpenGLVersion()
{
    OpenGLVersion version;
    glGetIntegerv(GL_MAJOR_VERSION, &version.major);
    glGetIntegerv(GL_MINOR_VERSION, &version.minor);
    return version;
}

bool RuntimeSupportsOpenGL43()
{
    const OpenGLVersion version = QueryOpenGLVersion();
    return SupportsComputeShaders(version.major, version.minor);
}
```

- [ ] **Step 5: Run the test to verify it passes**

Run:

```bash
cmake --build build -j 8
ctest --test-dir build --output-on-failure -R OpenGLCapabilitiesTest
```

Expected: `OpenGLCapabilitiesTest` passes.

- [ ] **Step 6: Commit**

```bash
git add CMakeLists.txt src/OpenGLCapabilities.h src/OpenGLCapabilities.cpp tests/OpenGLCapabilitiesTest.cpp
git commit -m "test: add opengl capability helpers"
```

---

### Task 3: Upgrade Loader And Shader Support For Compute

**Files:**
- Modify: `vendor/glad/include/glad/glad.h`
- Modify: `vendor/glad/src/glad.c`
- Modify: `src/Shader.h`
- Modify: `src/Application.cpp`
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Regenerate GLAD for OpenGL 4.3 core**

Run:

```bash
python3 -m pip install --user glad2
python3 -m glad --api gl:core=4.3 --out-path vendor/glad --generator c
```

Expected:

- `vendor/glad/include/glad/glad.h` contains `GL_COMPUTE_SHADER`
- `vendor/glad/include/glad/glad.h` contains `glDispatchCompute`
- `vendor/glad/include/glad/glad.h` contains `glBindImageTexture`
- `vendor/glad/src/glad.c` contains loaders for those functions

Verify:

```bash
rg -n "GL_COMPUTE_SHADER|glDispatchCompute|glBindImageTexture|glMemoryBarrier" vendor/glad/include/glad/glad.h vendor/glad/src/glad.c
```

Expected: matches in both generated files.

- [ ] **Step 2: Add compute loading to `Shader`**

In `src/Shader.h`, add this public method after the existing `Load(const char*, const char*)` method:

```cpp
    void LoadCompute(const char* computePath)
    {
        std::string computeCode;
        std::ifstream cShaderFile;

        cShaderFile.exceptions(std::ifstream::failbit | std::ifstream::badbit);
        try
        {
            cShaderFile.open(computePath);
            std::stringstream cShaderStream;
            cShaderStream << cShaderFile.rdbuf();
            cShaderFile.close();
            computeCode = cShaderStream.str();
        }
        catch (std::ifstream::failure& e)
        {
            std::cout << "ERROR::COMPUTE_SHADER::FILE_NOT_SUCCESFULLY_READ: " << e.what() << std::endl;
        }

        const char* cShaderCode = computeCode.c_str();
        unsigned int compute = glCreateShader(GL_COMPUTE_SHADER);
        glShaderSource(compute, 1, &cShaderCode, NULL);
        glCompileShader(compute);
        checkCompileErrors(compute, "COMPUTE");

        ID = glCreateProgram();
        glAttachShader(ID, compute);
        glLinkProgram(ID);
        checkCompileErrors(ID, "PROGRAM");

        glDeleteShader(compute);
    }
```

Add this uniform helper after `setIVec2`:

```cpp
    void setIVec3(const std::string &name, int x, int y, int z) const
    {
        glUniform3i(glGetUniformLocation(ID, name.c_str()), x, y, z);
    }
```

- [ ] **Step 3: Try OpenGL 4.3 first, then fall back to OpenGL 3.3**

In `src/Application.cpp`, replace the existing fixed context hint and `glfwCreateWindow` block:

```cpp
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE); // Enable forward compatibility - MacOS

    m_Window = glfwCreateWindow(m_WindowWidth, m_WindowHeight, m_Title.c_str(), NULL, NULL);
    if (!m_Window) {
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        exit(EXIT_FAILURE);
    }
```

with:

```cpp
    auto CreateWindowWithContext = [&](int major, int minor) -> GLFWwindow* {
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, major);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, minor);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE); // Enable forward compatibility - MacOS
        return glfwCreateWindow(m_WindowWidth, m_WindowHeight, m_Title.c_str(), NULL, NULL);
    };

    m_Window = CreateWindowWithContext(4, 3);
    if (!m_Window) {
        std::cerr << "OpenGL 4.3 context unavailable; falling back to OpenGL 3.3 for 2D mode" << std::endl;
        glfwDefaultWindowHints();
        m_Window = CreateWindowWithContext(3, 3);
    }

    if (!m_Window) {
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        exit(EXIT_FAILURE);
    }
```

- [ ] **Step 4: Build**

Run:

```bash
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```

Expected: build succeeds and existing tests pass.

- [ ] **Step 5: Commit**

```bash
git add vendor/glad/include/glad/glad.h vendor/glad/src/glad.c src/Shader.h src/Application.cpp CMakeLists.txt
git commit -m "feat: add opengl 4.3 compute startup path"
```

---

### Task 4: Add Minimal 3D Solver Resource Allocation

**Files:**
- Create: `src/GpuFluidSolver3D.h`
- Create: `src/GpuFluidSolver3D.cpp`
- Create: `src/Shaders/FluidSim3D/clear_scalar.comp`
- Create: `src/Shaders/FluidSim3D/clear_velocity.comp`

- [ ] **Step 1: Create scalar clear shader**

Create `src/Shaders/FluidSim3D/clear_scalar.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(r32f, binding = 0) uniform writeonly image3D targetTexture;

uniform ivec3 gridSize;
uniform float clearValue;

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }
    imageStore(targetTexture, cell, vec4(clearValue, 0.0, 0.0, 0.0));
}
```

- [ ] **Step 2: Create velocity clear shader**

Create `src/Shaders/FluidSim3D/clear_velocity.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(rgba32f, binding = 0) uniform writeonly image3D targetTexture;

uniform ivec3 gridSize;
uniform vec3 clearValue;

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }
    imageStore(targetTexture, cell, vec4(clearValue, 0.0));
}
```

- [ ] **Step 3: Create solver header**

Create `src/GpuFluidSolver3D.h`:

```cpp
#pragma once

#include "FluidGrid3D.h"
#include "Shader.h"

#include <glad/glad.h>
#include <glm/glm.hpp>

#include <array>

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
};
```

- [ ] **Step 4: Create solver implementation**

Create `src/GpuFluidSolver3D.cpp`:

```cpp
#include "GpuFluidSolver3D.h"

#include <algorithm>
#include <stdexcept>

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
}

GpuFluidSolver3D::~GpuFluidSolver3D()
{
    DestroyResources();
}

FluidGrid3D GpuFluidSolver3D::GridForPreset(ResolutionPreset preset)
{
    if (preset == ResolutionPreset::Low) {
        return FluidGrid3D(64, 32, 32, 1.0f, 0.5f, 0.5f);
    }
    if (preset == ResolutionPreset::High) {
        return FluidGrid3D(128, 64, 64, 1.0f, 0.5f, 0.5f);
    }
    return FluidGrid3D(96, 48, 48, 1.0f, 0.5f, 0.5f);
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
    glDeleteProgram(m_ClearScalarShader.ID);
    glDeleteProgram(m_ClearVelocityShader.ID);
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

    if (format == TextureFormat::Vec4) {
        glTexStorage3D(GL_TEXTURE_3D, 1, GL_RGBA32F, m_Grid.width, m_Grid.height, m_Grid.depth);
    } else {
        glTexStorage3D(GL_TEXTURE_3D, 1, GL_R32F, m_Grid.width, m_Grid.height, m_Grid.depth);
    }

    return texture;
}

void GpuFluidSolver3D::ClearScalar(GLuint texture, float value)
{
    m_ClearScalarShader.use();
    m_ClearScalarShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_ClearScalarShader.setFloat("clearValue", value);
    glBindImageTexture(0, texture, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    DispatchForVolume(m_ClearScalarShader);
}

void GpuFluidSolver3D::ClearVelocity(GLuint texture, const glm::vec3& value)
{
    m_ClearVelocityShader.use();
    m_ClearVelocityShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_ClearVelocityShader.setVec3("clearValue", value);
    glBindImageTexture(0, texture, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_RGBA32F);
    DispatchForVolume(m_ClearVelocityShader);
}

void GpuFluidSolver3D::DispatchForVolume(const Shader&) const
{
    glDispatchCompute(static_cast<GLuint>(m_Dispatch.groupsX),
                      static_cast<GLuint>(m_Dispatch.groupsY),
                      static_cast<GLuint>(m_Dispatch.groupsZ));
    glMemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_TEXTURE_FETCH_BARRIER_BIT);
}

void GpuFluidSolver3D::Swap(GLuint (&textures)[2])
{
    std::swap(textures[0], textures[1]);
}

void GpuFluidSolver3D::Step(float)
{
}

void GpuFluidSolver3D::ResetPrimitiveObstacle()
{
    ClearScalar(m_SolidMask, 0.0f);
}
```

- [ ] **Step 5: Build**

Run:

```bash
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```

Expected: build succeeds and tests pass.

- [ ] **Step 6: Commit**

```bash
git add src/GpuFluidSolver3D.h src/GpuFluidSolver3D.cpp src/Shaders/FluidSim3D/clear_scalar.comp src/Shaders/FluidSim3D/clear_velocity.comp
git commit -m "feat: add 3d solver texture foundation"
```

---

### Task 5: Add Primitive 3D Mask, Sources, And Boundaries

**Files:**
- Modify: `src/GpuFluidSolver3D.h`
- Modify: `src/GpuFluidSolver3D.cpp`
- Create: `src/Shaders/FluidSim3D/primitive_sphere_mask.comp`
- Create: `src/Shaders/FluidSim3D/apply_sources.comp`
- Create: `src/Shaders/FluidSim3D/apply_velocity_boundaries.comp`
- Create: `src/Shaders/FluidSim3D/apply_scalar_boundaries.comp`

- [ ] **Step 1: Create primitive sphere mask shader**

Create `src/Shaders/FluidSim3D/primitive_sphere_mask.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(r32f, binding = 0) uniform writeonly image3D solidMask;

uniform ivec3 gridSize;
uniform vec3 center;
uniform float radius;

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    vec3 uvw = (vec3(cell) + vec3(0.5)) / vec3(gridSize);
    float inside = distance(uvw, center) <= radius ? 1.0 : 0.0;
    imageStore(solidMask, cell, vec4(inside, 0.0, 0.0, 0.0));
}
```

- [ ] **Step 2: Create source shader**

Create `src/Shaders/FluidSim3D/apply_sources.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(rgba32f, binding = 0) uniform readonly image3D velocityIn;
layout(rgba32f, binding = 1) uniform writeonly image3D velocityOut;
layout(r32f, binding = 2) uniform readonly image3D dyeIn;
layout(r32f, binding = 3) uniform writeonly image3D dyeOut;
layout(r32f, binding = 4) uniform readonly image3D solidMask;

uniform ivec3 gridSize;
uniform float inflowVelocity;
uniform float dyeDecay;
uniform float deltaTime;

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    float solid = imageLoad(solidMask, cell).r;
    vec3 velocity = imageLoad(velocityIn, cell).xyz;
    float dye = imageLoad(dyeIn, cell).r * max(0.0, 1.0 - dyeDecay * deltaTime);

    if (solid > 0.5) {
        velocity = vec3(0.0);
        dye = 0.0;
    } else if (cell.x == 0) {
        velocity = vec3(inflowVelocity, 0.0, 0.0);
        vec2 yz = vec2(cell.y, cell.z) / vec2(max(gridSize.y - 1, 1), max(gridSize.z - 1, 1));
        float source = smoothstep(0.22, 0.0, distance(yz, vec2(0.5)));
        dye = max(dye, source);
    }

    imageStore(velocityOut, cell, vec4(velocity, 0.0));
    imageStore(dyeOut, cell, vec4(dye, 0.0, 0.0, 0.0));
}
```

- [ ] **Step 3: Create velocity boundary shader**

Create `src/Shaders/FluidSim3D/apply_velocity_boundaries.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(rgba32f, binding = 0) uniform readonly image3D sourceTexture;
layout(rgba32f, binding = 1) uniform writeonly image3D targetTexture;
layout(r32f, binding = 2) uniform readonly image3D solidMask;

uniform ivec3 gridSize;
uniform float inflowVelocity;

ivec3 clampCell(ivec3 cell)
{
    return clamp(cell, ivec3(0), gridSize - ivec3(1));
}

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    float solid = imageLoad(solidMask, cell).r;
    vec3 velocity = imageLoad(sourceTexture, cell).xyz;

    if (solid > 0.5) {
        velocity = vec3(0.0);
    } else if (cell.x == 0) {
        velocity = vec3(inflowVelocity, 0.0, 0.0);
    } else if (cell.x == gridSize.x - 1) {
        velocity = imageLoad(sourceTexture, clampCell(ivec3(cell.x - 1, cell.y, cell.z))).xyz;
    }

    if (cell.y == 0 || cell.y == gridSize.y - 1) {
        velocity.y = 0.0;
    }
    if (cell.z == 0 || cell.z == gridSize.z - 1) {
        velocity.z = 0.0;
    }

    imageStore(targetTexture, cell, vec4(velocity, 0.0));
}
```

- [ ] **Step 4: Create scalar boundary shader**

Create `src/Shaders/FluidSim3D/apply_scalar_boundaries.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(r32f, binding = 0) uniform readonly image3D sourceTexture;
layout(r32f, binding = 1) uniform writeonly image3D targetTexture;
layout(r32f, binding = 2) uniform readonly image3D solidMask;

uniform ivec3 gridSize;

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    float value = imageLoad(sourceTexture, cell).r;
    if (imageLoad(solidMask, cell).r > 0.5) {
        value = 0.0;
    }
    imageStore(targetTexture, cell, vec4(value, 0.0, 0.0, 0.0));
}
```

- [ ] **Step 5: Wire shaders into solver**

In `src/GpuFluidSolver3D.h`, add private methods:

```cpp
    void ApplySources(float deltaTime);
    void ApplyVelocityBoundaries();
    void ApplyScalarBoundaries(GLuint (&textures)[2]);
```

Add private shader fields:

```cpp
    Shader m_PrimitiveSphereMaskShader;
    Shader m_ApplySourcesShader;
    Shader m_ApplyVelocityBoundariesShader;
    Shader m_ApplyScalarBoundariesShader;
```

In `src/GpuFluidSolver3D.cpp`, update `LoadShaders()`:

```cpp
void GpuFluidSolver3D::LoadShaders()
{
    m_ClearScalarShader.LoadCompute("src/Shaders/FluidSim3D/clear_scalar.comp");
    m_ClearVelocityShader.LoadCompute("src/Shaders/FluidSim3D/clear_velocity.comp");
    m_PrimitiveSphereMaskShader.LoadCompute("src/Shaders/FluidSim3D/primitive_sphere_mask.comp");
    m_ApplySourcesShader.LoadCompute("src/Shaders/FluidSim3D/apply_sources.comp");
    m_ApplyVelocityBoundariesShader.LoadCompute("src/Shaders/FluidSim3D/apply_velocity_boundaries.comp");
    m_ApplyScalarBoundariesShader.LoadCompute("src/Shaders/FluidSim3D/apply_scalar_boundaries.comp");
}
```

Update `DestroyResources()`:

```cpp
    glDeleteProgram(m_PrimitiveSphereMaskShader.ID);
    glDeleteProgram(m_ApplySourcesShader.ID);
    glDeleteProgram(m_ApplyVelocityBoundariesShader.ID);
    glDeleteProgram(m_ApplyScalarBoundariesShader.ID);
```

Replace `ResetPrimitiveObstacle()`:

```cpp
void GpuFluidSolver3D::ResetPrimitiveObstacle()
{
    m_PrimitiveSphereMaskShader.use();
    m_PrimitiveSphereMaskShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
    m_PrimitiveSphereMaskShader.setVec3("center", glm::vec3(0.33f, 0.5f, 0.5f));
    m_PrimitiveSphereMaskShader.setFloat("radius", 0.12f);
    glBindImageTexture(0, m_SolidMask, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
    DispatchForVolume(m_PrimitiveSphereMaskShader);
}
```

Add:

```cpp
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
    Swap(textures);
}
```

Update constructor after clearing `m_SolidMask`:

```cpp
    ResetPrimitiveObstacle();
```

Update `Step`:

```cpp
void GpuFluidSolver3D::Step(float deltaTime)
{
    ApplySources(deltaTime);
    ApplyVelocityBoundaries();
    ApplyScalarBoundaries(m_Dye);
}
```

- [ ] **Step 6: Build**

Run:

```bash
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```

Expected: build succeeds and tests pass.

- [ ] **Step 7: Commit**

```bash
git add src/GpuFluidSolver3D.h src/GpuFluidSolver3D.cpp src/Shaders/FluidSim3D/primitive_sphere_mask.comp src/Shaders/FluidSim3D/apply_sources.comp src/Shaders/FluidSim3D/apply_velocity_boundaries.comp src/Shaders/FluidSim3D/apply_scalar_boundaries.comp
git commit -m "feat: add 3d primitive sources and boundaries"
```

---

### Task 6: Implement Core 3D Projection And Advection

**Files:**
- Modify: `src/GpuFluidSolver3D.h`
- Modify: `src/GpuFluidSolver3D.cpp`
- Create: `src/Shaders/FluidSim3D/advect_velocity.comp`
- Create: `src/Shaders/FluidSim3D/advect_scalar.comp`
- Create: `src/Shaders/FluidSim3D/divergence.comp`
- Create: `src/Shaders/FluidSim3D/pressure_jacobi.comp`
- Create: `src/Shaders/FluidSim3D/subtract_gradient.comp`

- [ ] **Step 1: Create 3D velocity advection shader**

Create `src/Shaders/FluidSim3D/advect_velocity.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(rgba32f, binding = 0) uniform readonly image3D sourceVelocity;
layout(rgba32f, binding = 1) uniform writeonly image3D targetVelocity;
layout(r32f, binding = 2) uniform readonly image3D solidMask;

uniform ivec3 gridSize;
uniform vec3 cellSize;
uniform float deltaTime;

vec3 sampleVelocity(vec3 position)
{
    vec3 clampedPosition = clamp(position, vec3(0.0), vec3(gridSize - ivec3(1)));
    ivec3 baseCell = ivec3(floor(clampedPosition));
    ivec3 nextCell = min(baseCell + ivec3(1), gridSize - ivec3(1));
    vec3 fraction = clampedPosition - vec3(baseCell);

    vec3 c000 = imageLoad(sourceVelocity, baseCell).xyz;
    vec3 c100 = imageLoad(sourceVelocity, ivec3(nextCell.x, baseCell.y, baseCell.z)).xyz;
    vec3 c010 = imageLoad(sourceVelocity, ivec3(baseCell.x, nextCell.y, baseCell.z)).xyz;
    vec3 c110 = imageLoad(sourceVelocity, ivec3(nextCell.x, nextCell.y, baseCell.z)).xyz;
    vec3 c001 = imageLoad(sourceVelocity, ivec3(baseCell.x, baseCell.y, nextCell.z)).xyz;
    vec3 c101 = imageLoad(sourceVelocity, ivec3(nextCell.x, baseCell.y, nextCell.z)).xyz;
    vec3 c011 = imageLoad(sourceVelocity, ivec3(baseCell.x, nextCell.y, nextCell.z)).xyz;
    vec3 c111 = imageLoad(sourceVelocity, nextCell).xyz;

    vec3 x00 = mix(c000, c100, fraction.x);
    vec3 x10 = mix(c010, c110, fraction.x);
    vec3 x01 = mix(c001, c101, fraction.x);
    vec3 x11 = mix(c011, c111, fraction.x);
    vec3 y0 = mix(x00, x10, fraction.y);
    vec3 y1 = mix(x01, x11, fraction.y);
    return mix(y0, y1, fraction.z);
}

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    if (imageLoad(solidMask, cell).r > 0.5) {
        imageStore(targetVelocity, cell, vec4(0.0));
        return;
    }

    vec3 velocity = imageLoad(sourceVelocity, cell).xyz;
    vec3 gridVelocity = velocity / cellSize;
    vec3 previousPosition = vec3(cell) - deltaTime * gridVelocity;
    vec3 advected = sampleVelocity(previousPosition);
    imageStore(targetVelocity, cell, vec4(advected, 0.0));
}
```

- [ ] **Step 2: Create 3D scalar advection shader**

Create `src/Shaders/FluidSim3D/advect_scalar.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(r32f, binding = 0) uniform readonly image3D sourceScalar;
layout(r32f, binding = 1) uniform writeonly image3D targetScalar;
layout(rgba32f, binding = 2) uniform readonly image3D velocityTexture;
layout(r32f, binding = 3) uniform readonly image3D solidMask;

uniform ivec3 gridSize;
uniform vec3 cellSize;
uniform float deltaTime;

float sampleScalar(vec3 position)
{
    vec3 clampedPosition = clamp(position, vec3(0.0), vec3(gridSize - ivec3(1)));
    ivec3 baseCell = ivec3(floor(clampedPosition));
    ivec3 nextCell = min(baseCell + ivec3(1), gridSize - ivec3(1));
    vec3 fraction = clampedPosition - vec3(baseCell);

    float c000 = imageLoad(sourceScalar, baseCell).r;
    float c100 = imageLoad(sourceScalar, ivec3(nextCell.x, baseCell.y, baseCell.z)).r;
    float c010 = imageLoad(sourceScalar, ivec3(baseCell.x, nextCell.y, baseCell.z)).r;
    float c110 = imageLoad(sourceScalar, ivec3(nextCell.x, nextCell.y, baseCell.z)).r;
    float c001 = imageLoad(sourceScalar, ivec3(baseCell.x, baseCell.y, nextCell.z)).r;
    float c101 = imageLoad(sourceScalar, ivec3(nextCell.x, baseCell.y, nextCell.z)).r;
    float c011 = imageLoad(sourceScalar, ivec3(baseCell.x, nextCell.y, nextCell.z)).r;
    float c111 = imageLoad(sourceScalar, nextCell).r;

    float x00 = mix(c000, c100, fraction.x);
    float x10 = mix(c010, c110, fraction.x);
    float x01 = mix(c001, c101, fraction.x);
    float x11 = mix(c011, c111, fraction.x);
    float y0 = mix(x00, x10, fraction.y);
    float y1 = mix(x01, x11, fraction.y);
    return mix(y0, y1, fraction.z);
}

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    if (imageLoad(solidMask, cell).r > 0.5) {
        imageStore(targetScalar, cell, vec4(0.0));
        return;
    }

    vec3 velocity = imageLoad(velocityTexture, cell).xyz;
    vec3 gridVelocity = velocity / cellSize;
    vec3 previousPosition = vec3(cell) - deltaTime * gridVelocity;
    imageStore(targetScalar, cell, vec4(sampleScalar(previousPosition), 0.0, 0.0, 0.0));
}
```

- [ ] **Step 3: Create divergence shader**

Create `src/Shaders/FluidSim3D/divergence.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(rgba32f, binding = 0) uniform readonly image3D velocityTexture;
layout(r32f, binding = 1) uniform writeonly image3D divergenceTexture;
layout(r32f, binding = 2) uniform readonly image3D solidMask;

uniform ivec3 gridSize;
uniform vec3 cellSize;

ivec3 neighbor(ivec3 cell, ivec3 offset)
{
    return clamp(cell + offset, ivec3(0), gridSize - ivec3(1));
}

vec3 velocityAt(ivec3 cell, ivec3 center)
{
    if (imageLoad(solidMask, cell).r > 0.5) {
        return vec3(0.0);
    }
    return imageLoad(velocityTexture, cell).xyz;
}

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    if (imageLoad(solidMask, cell).r > 0.5) {
        imageStore(divergenceTexture, cell, vec4(0.0));
        return;
    }

    float uRight = velocityAt(neighbor(cell, ivec3(1, 0, 0)), cell).x;
    float uLeft = velocityAt(neighbor(cell, ivec3(-1, 0, 0)), cell).x;
    float vTop = velocityAt(neighbor(cell, ivec3(0, 1, 0)), cell).y;
    float vBottom = velocityAt(neighbor(cell, ivec3(0, -1, 0)), cell).y;
    float wFront = velocityAt(neighbor(cell, ivec3(0, 0, 1)), cell).z;
    float wBack = velocityAt(neighbor(cell, ivec3(0, 0, -1)), cell).z;

    float divergence = 0.5 * ((uRight - uLeft) / cellSize.x +
                              (vTop - vBottom) / cellSize.y +
                              (wFront - wBack) / cellSize.z);
    imageStore(divergenceTexture, cell, vec4(divergence, 0.0, 0.0, 0.0));
}
```

- [ ] **Step 4: Create pressure Jacobi shader**

Create `src/Shaders/FluidSim3D/pressure_jacobi.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(r32f, binding = 0) uniform readonly image3D pressureIn;
layout(r32f, binding = 1) uniform writeonly image3D pressureOut;
layout(r32f, binding = 2) uniform readonly image3D divergenceTexture;
layout(r32f, binding = 3) uniform readonly image3D solidMask;

uniform ivec3 gridSize;
uniform vec3 cellSize;

float pressureAt(ivec3 sampleCell, ivec3 centerCell, float centerPressure)
{
    ivec3 clampedCell = clamp(sampleCell, ivec3(0), gridSize - ivec3(1));
    if (imageLoad(solidMask, clampedCell).r > 0.5) {
        return centerPressure;
    }
    return imageLoad(pressureIn, clampedCell).r;
}

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    if (imageLoad(solidMask, cell).r > 0.5) {
        imageStore(pressureOut, cell, vec4(0.0));
        return;
    }

    float center = imageLoad(pressureIn, cell).r;
    float invDx2 = 1.0 / (cellSize.x * cellSize.x);
    float invDy2 = 1.0 / (cellSize.y * cellSize.y);
    float invDz2 = 1.0 / (cellSize.z * cellSize.z);
    float denominator = 2.0 * (invDx2 + invDy2 + invDz2);

    float pLeft = pressureAt(cell + ivec3(-1, 0, 0), cell, center);
    float pRight = pressureAt(cell + ivec3(1, 0, 0), cell, center);
    float pBottom = pressureAt(cell + ivec3(0, -1, 0), cell, center);
    float pTop = pressureAt(cell + ivec3(0, 1, 0), cell, center);
    float pBack = pressureAt(cell + ivec3(0, 0, -1), cell, center);
    float pFront = pressureAt(cell + ivec3(0, 0, 1), cell, center);
    float divergence = imageLoad(divergenceTexture, cell).r;

    float pressure = ((pLeft + pRight) * invDx2 +
                      (pBottom + pTop) * invDy2 +
                      (pBack + pFront) * invDz2 -
                      divergence) / denominator;
    imageStore(pressureOut, cell, vec4(pressure, 0.0, 0.0, 0.0));
}
```

- [ ] **Step 5: Create gradient subtraction shader**

Create `src/Shaders/FluidSim3D/subtract_gradient.comp`:

```glsl
#version 430 core

layout(local_size_x = 8, local_size_y = 8, local_size_z = 4) in;
layout(rgba32f, binding = 0) uniform readonly image3D velocityIn;
layout(rgba32f, binding = 1) uniform writeonly image3D velocityOut;
layout(r32f, binding = 2) uniform readonly image3D pressureTexture;
layout(r32f, binding = 3) uniform readonly image3D solidMask;

uniform ivec3 gridSize;
uniform vec3 cellSize;

float pressureAt(ivec3 sampleCell, float centerPressure)
{
    ivec3 clampedCell = clamp(sampleCell, ivec3(0), gridSize - ivec3(1));
    if (imageLoad(solidMask, clampedCell).r > 0.5) {
        return centerPressure;
    }
    return imageLoad(pressureTexture, clampedCell).r;
}

void main()
{
    ivec3 cell = ivec3(gl_GlobalInvocationID.xyz);
    if (any(greaterThanEqual(cell, gridSize))) {
        return;
    }

    if (imageLoad(solidMask, cell).r > 0.5) {
        imageStore(velocityOut, cell, vec4(0.0));
        return;
    }

    float centerPressure = imageLoad(pressureTexture, cell).r;
    vec3 gradient = vec3(
        (pressureAt(cell + ivec3(1, 0, 0), centerPressure) - pressureAt(cell + ivec3(-1, 0, 0), centerPressure)) / (2.0 * cellSize.x),
        (pressureAt(cell + ivec3(0, 1, 0), centerPressure) - pressureAt(cell + ivec3(0, -1, 0), centerPressure)) / (2.0 * cellSize.y),
        (pressureAt(cell + ivec3(0, 0, 1), centerPressure) - pressureAt(cell + ivec3(0, 0, -1), centerPressure)) / (2.0 * cellSize.z)
    );

    vec3 velocity = imageLoad(velocityIn, cell).xyz - gradient;
    imageStore(velocityOut, cell, vec4(velocity, 0.0));
}
```

- [ ] **Step 6: Wire passes into solver**

In `src/GpuFluidSolver3D.h`, add private methods:

```cpp
    void AdvectVelocity(float deltaTime);
    void AdvectDye(float deltaTime);
    void ComputeDivergence();
    void SolvePressure();
    void SubtractPressureGradient();
    void ProjectVelocity();
```

Add shader fields:

```cpp
    Shader m_AdvectVelocityShader;
    Shader m_AdvectScalarShader;
    Shader m_DivergenceShader;
    Shader m_PressureJacobiShader;
    Shader m_SubtractGradientShader;
```

In `src/GpuFluidSolver3D.cpp`, update `LoadShaders()` to include the core projection shaders:

```cpp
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
```

Add these deletes to `DestroyResources()`:

```cpp
    glDeleteProgram(m_AdvectVelocityShader.ID);
    glDeleteProgram(m_AdvectScalarShader.ID);
    glDeleteProgram(m_DivergenceShader.ID);
    glDeleteProgram(m_PressureJacobiShader.ID);
    glDeleteProgram(m_SubtractGradientShader.ID);
```

Then add these methods:

```cpp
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
    Swap(m_Velocity);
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
}

void GpuFluidSolver3D::SolvePressure()
{
    ClearScalar(m_Pressure[0], 0.0f);
    ClearScalar(m_Pressure[1], 0.0f);

    for (int iteration = 0; iteration < m_Iterations; iteration++) {
        m_PressureJacobiShader.use();
        m_PressureJacobiShader.setIVec3("gridSize", m_Grid.width, m_Grid.height, m_Grid.depth);
        m_PressureJacobiShader.setVec3("cellSize", m_Grid.dx, m_Grid.dy, m_Grid.dz);
        glBindImageTexture(0, m_Pressure[0], 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
        glBindImageTexture(1, m_Pressure[1], 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R32F);
        glBindImageTexture(2, m_Divergence, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
        glBindImageTexture(3, m_SolidMask, 0, GL_TRUE, 0, GL_READ_ONLY, GL_R32F);
        DispatchForVolume(m_PressureJacobiShader);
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
    Swap(m_Velocity);
}

void GpuFluidSolver3D::ProjectVelocity()
{
    ComputeDivergence();
    SolvePressure();
    SubtractPressureGradient();
    ApplyVelocityBoundaries();
}
```

Update `Step`:

```cpp
void GpuFluidSolver3D::Step(float deltaTime)
{
    AdvectVelocity(deltaTime);
    ApplySources(deltaTime);
    ProjectVelocity();
    AdvectDye(deltaTime);
    ApplyScalarBoundaries(m_Dye);
}
```

- [ ] **Step 7: Build**

Run:

```bash
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```

Expected: build succeeds and tests pass.

- [ ] **Step 8: Commit**

```bash
git add src/GpuFluidSolver3D.h src/GpuFluidSolver3D.cpp src/Shaders/FluidSim3D/advect_velocity.comp src/Shaders/FluidSim3D/advect_scalar.comp src/Shaders/FluidSim3D/divergence.comp src/Shaders/FluidSim3D/pressure_jacobi.comp src/Shaders/FluidSim3D/subtract_gradient.comp
git commit -m "feat: implement core 3d projection"
```

---

### Task 7: Add Basic 3D Renderer

**Files:**
- Create: `src/Renderer3D.h`
- Create: `src/Renderer3D.cpp`
- Create: `src/Shaders/slice3d.vert`
- Create: `src/Shaders/slice3d.frag`

- [ ] **Step 1: Create slice vertex shader**

Create `src/Shaders/slice3d.vert`:

```glsl
#version 430 core

layout (location = 0) in vec2 aPos;
layout (location = 1) in vec2 aTexCoord;

out vec2 TexCoord;

void main()
{
    TexCoord = aTexCoord;
    gl_Position = vec4(aPos, 0.0, 1.0);
}
```

- [ ] **Step 2: Create slice fragment shader**

Create `src/Shaders/slice3d.frag`:

```glsl
#version 430 core

in vec2 TexCoord;
out vec4 FragColor;

uniform sampler3D dyeTexture;
uniform sampler3D pressureTexture;
uniform sampler3D solidMaskTexture;
uniform int displayMode;
uniform int sliceAxis;
uniform float sliceOffset;
uniform float intensity;

vec3 sampleCoord()
{
    float z = clamp(sliceOffset, 0.0, 1.0);
    if (sliceAxis == 0) {
        return vec3(z, TexCoord.x, TexCoord.y);
    }
    if (sliceAxis == 1) {
        return vec3(TexCoord.x, z, TexCoord.y);
    }
    return vec3(TexCoord.x, TexCoord.y, z);
}

void main()
{
    vec3 coord = sampleCoord();
    float solid = texture(solidMaskTexture, coord).r;

    if (solid > 0.5) {
        FragColor = vec4(0.08, 0.08, 0.08, 1.0);
        return;
    }

    if (displayMode == 1) {
        float pressure = texture(pressureTexture, coord).r;
        vec3 color = pressure >= 0.0 ? vec3(pressure * intensity, 0.05, 0.05)
                                     : vec3(0.05, 0.1, -pressure * intensity);
        FragColor = vec4(clamp(color, 0.0, 1.0), 1.0);
        return;
    }

    float dye = texture(dyeTexture, coord).r;
    vec3 color = vec3(dye * intensity);
    FragColor = vec4(clamp(color, 0.0, 1.0), 1.0);
}
```

- [ ] **Step 3: Create renderer header**

Create `src/Renderer3D.h`:

```cpp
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
```

- [ ] **Step 4: Create renderer implementation**

Create `src/Renderer3D.cpp`:

```cpp
#include "Renderer3D.h"
#include "GpuFluidSolver3D.h"

Renderer3D::Renderer3D()
{
    InitRenderData();
    CreateShaders();
}

Renderer3D::~Renderer3D()
{
    glDeleteVertexArrays(1, &m_QuadVAO);
    glDeleteBuffers(1, &m_QuadVBO);
    glDeleteProgram(m_SliceShader.ID);
}

void Renderer3D::DrawSlice(const GpuFluidSolver3D& solver)
{
    glDisable(GL_DEPTH_TEST);

    m_SliceShader.use();
    m_SliceShader.setInt("displayMode", static_cast<int>(m_DisplayMode));
    m_SliceShader.setInt("sliceAxis", m_SliceAxis);
    m_SliceShader.setFloat("sliceOffset", m_SliceOffset);
    m_SliceShader.setFloat("intensity", m_Intensity);

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_3D, solver.GetDyeTexture());
    m_SliceShader.setInt("dyeTexture", 0);

    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_3D, solver.GetPressureTexture());
    m_SliceShader.setInt("pressureTexture", 1);

    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_3D, solver.GetSolidMaskTexture());
    m_SliceShader.setInt("solidMaskTexture", 2);

    glBindVertexArray(m_QuadVAO);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
}

void Renderer3D::InitRenderData()
{
    const float quadVertices[] = {
        -1.0f,  1.0f, 0.0f, 1.0f,
        -1.0f, -1.0f, 0.0f, 0.0f,
         1.0f, -1.0f, 1.0f, 0.0f,
        -1.0f,  1.0f, 0.0f, 1.0f,
         1.0f, -1.0f, 1.0f, 0.0f,
         1.0f,  1.0f, 1.0f, 1.0f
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

void Renderer3D::CreateShaders()
{
    m_SliceShader.Load("src/Shaders/slice3d.vert", "src/Shaders/slice3d.frag");
}
```

- [ ] **Step 5: Build**

Run:

```bash
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```

Expected: build succeeds and tests pass.

- [ ] **Step 6: Commit**

```bash
git add src/Renderer3D.h src/Renderer3D.cpp src/Shaders/slice3d.vert src/Shaders/slice3d.frag
git commit -m "feat: add 3d slice renderer"
```

---

### Task 8: Integrate 3D Mode Into Application UI

**Files:**
- Modify: `src/Application.h`
- Modify: `src/Application.cpp`

- [ ] **Step 1: Add 3D ownership to `Application.h`**

Add forward declarations:

```cpp
class GpuFluidSolver3D;
class Renderer3D;
```

Add members after the existing renderer/solver members:

```cpp
    std::unique_ptr<GpuFluidSolver3D> m_Solver3D;
    std::unique_ptr<Renderer3D> m_Renderer3D;
    bool m_OpenGL43Available = false;
```

- [ ] **Step 2: Include new headers in `Application.cpp`**

Add:

```cpp
#include "GpuFluidSolver3D.h"
#include "OpenGLCapabilities.h"
#include "Renderer3D.h"
```

- [ ] **Step 3: Initialize 3D mode when supported**

In the constructor after creating the 2D solver, renderer, and slicer, add:

```cpp
    m_OpenGL43Available = RuntimeSupportsOpenGL43();
    if (m_OpenGL43Available) {
        m_Solver3D = std::make_unique<GpuFluidSolver3D>(GpuFluidSolver3D::ResolutionPreset::Default);
        m_Renderer3D = std::make_unique<Renderer3D>();
    }
```

- [ ] **Step 4: Update simulation stepping**

Replace `Update` with:

```cpp
void Application::Update(float deltaTime)
{
    if (m_3DMode && m_Solver3D) {
        m_Solver3D->Step(deltaTime);
        return;
    }

    if (m_Solver) {
        m_Solver->Step(deltaTime);
    }
}
```

- [ ] **Step 5: Update render path**

At the start of the simulation rendering section in `Render`, add:

```cpp
    if (m_3DMode && m_Renderer3D && m_Solver3D) {
        m_Renderer3D->DrawSlice(*m_Solver3D);
        RenderUI();
        glfwSwapBuffers(m_Window);
        return;
    }
```

Place it after the view-projection setup and before the existing 2D render block.

- [ ] **Step 6: Add UI controls**

In `RenderUI`, after the frame-time text and first separator, add:

```cpp
        ImGui::SeparatorText("Mode");
        if (!m_OpenGL43Available) {
            ImGui::TextWrapped("3D mode requires OpenGL 4.3 compute shaders.");
            m_3DMode = false;
        } else {
            ImGui::Checkbox("3D Mode", &m_3DMode);
        }
```

Inside the visualization collapsing header, add this branch before the existing 2D renderer controls:

```cpp
            if (m_3DMode && m_Renderer3D) {
                const char* modes3D[] = { "Dye", "Pressure" };
                int current3DMode = static_cast<int>(m_Renderer3D->m_DisplayMode);
                if (ImGui::Combo("3D Display", &current3DMode, modes3D, 2)) {
                    m_Renderer3D->m_DisplayMode = static_cast<Renderer3D::DisplayMode>(current3DMode);
                }

                const char* axes[] = { "X", "Y", "Z" };
                ImGui::Combo("Slice Axis", &m_Renderer3D->m_SliceAxis, axes, 3);
                ImGui::SliderFloat("Slice Offset", &m_Renderer3D->m_SliceOffset, 0.0f, 1.0f);
                ImGui::SliderFloat("Intensity", &m_Renderer3D->m_Intensity, 0.1f, 12.0f);
            } else if (m_Renderer) {
```

Close the added `else if` block by replacing the existing visualization block ending:

```cpp
            }
```

with:

```cpp
            }
```

The final visualization header should have exactly one active branch: 3D renderer controls when `m_3DMode` is true, 2D renderer controls otherwise.

- [ ] **Step 7: Add 3D solver controls**

Inside the solver settings header, before 2D-specific diagnostics, add:

```cpp
            if (m_3DMode && m_Solver3D) {
                ImGui::SliderFloat("Viscosity", &m_Solver3D->m_Viscosity, 0.0f, 0.001f, "%.6f");
                ImGui::SliderFloat("Diffusion", &m_Solver3D->m_Diffusion, 0.0f, 0.001f, "%.6f");
                ImGui::SliderFloat("Inflow Velocity", &m_Solver3D->m_InflowVelocity, 0.0f, 5.0f);
                ImGui::SliderInt("Pressure Iterations", &m_Solver3D->m_Iterations, 1, 100);
                ImGui::Text("3D Grid: %d x %d x %d", m_Solver3D->GetWidth(), m_Solver3D->GetHeight(), m_Solver3D->GetDepth());
                ImGui::Text("Cell Size: dx %.6f, dy %.6f, dz %.6f",
                            m_Solver3D->GetCellSizeX(),
                            m_Solver3D->GetCellSizeY(),
                            m_Solver3D->GetCellSizeZ());
                if (ImGui::Button("Reset 3D Obstacle")) {
                    m_Solver3D->ResetPrimitiveObstacle();
                }
            } else if (m_Solver) {
```

Close the existing 2D solver block as the `else if` branch.

- [ ] **Step 8: Build and run**

Run:

```bash
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```

Expected: build succeeds and tests pass.

Run:

```bash
cd build
./OpenGL-CFD
```

Expected on OpenGL 4.3-capable runtime: app opens, 3D Mode can be enabled, a dye slice appears, and slice controls change the displayed plane.

Expected on non-OpenGL 4.3 runtime: app opens in 2D mode and UI explains that 3D mode requires OpenGL 4.3 compute shaders.

- [ ] **Step 9: Commit**

```bash
git add src/Application.h src/Application.cpp
git commit -m "feat: integrate experimental 3d mode"
```

---

### Task 9: Add README Documentation

**Files:**
- Modify: `README.md`

- [ ] **Step 1: Update requirements**

In `README.md`, replace:

```markdown
- OpenGL 3.3 support.
```

with:

```markdown
- OpenGL 3.3 support for the 2D solver.
- OpenGL 4.3 compute shader support for experimental 3D mode.
```

- [ ] **Step 2: Update platform notes**

Add this paragraph after the macOS platform note:

```markdown
Experimental 3D mode requires OpenGL 4.3 compute shaders. Native macOS OpenGL does not expose this feature level, and many macOS virtual machines expose only OpenGL 4.1 or 4.3 without complete application compatibility. Use Windows or Linux with a driver that reports OpenGL 4.3+ for the 3D mode.
```

- [ ] **Step 3: Add controls section entry**

Add this under the Visualization controls:

```markdown
3D mode:

- **3D Mode**: switches from the 2D solver to the experimental OpenGL 4.3 compute-shader solver when supported.
- **3D Display**: shows dye or pressure from the 3D simulation volume.
- **Slice Axis / Slice Offset**: inspect a plane through the 3D volume.
- **Intensity**: adjusts slice visualization brightness.
```

- [ ] **Step 4: Build docs check**

Run:

```bash
rg -n "OpenGL 4.3|3D Mode|Slice Axis|compute shader" README.md
```

Expected: matches for the new 3D requirements and controls.

- [ ] **Step 5: Commit**

```bash
git add README.md
git commit -m "docs: describe experimental 3d mode"
```

---

### Task 10: Final Verification

**Files:**
- No source edits expected.

- [ ] **Step 1: Run full build**

Run:

```bash
cmake --build build -j 8
```

Expected: build succeeds.

- [ ] **Step 2: Run full automated test suite**

Run:

```bash
ctest --test-dir build --output-on-failure
```

Expected: all tests pass.

- [ ] **Step 3: Check OpenGL 4.3 symbols are present**

Run:

```bash
rg -n "glDispatchCompute|glBindImageTexture|GL_COMPUTE_SHADER" vendor/glad/include/glad/glad.h vendor/glad/src/glad.c
```

Expected: matches in GLAD header and source.

- [ ] **Step 4: Run the app on an OpenGL 4.3-capable machine**

Run:

```bash
cd build
./OpenGL-CFD
```

Expected:

- the app opens
- 2D mode still runs
- 3D Mode can be enabled
- the 3D dye slice is nonblank after a few frames
- changing Slice Axis and Slice Offset changes the displayed plane
- Reset 3D Obstacle keeps the app running

- [ ] **Step 5: Run the app on a non-OpenGL 4.3 runtime**

Run:

```bash
cd build
./OpenGL-CFD
```

Expected:

- the app opens in 2D mode if the runtime can create the requested context
- the UI indicates 3D mode requires OpenGL 4.3 compute shaders
- 3D mode cannot be enabled

- [ ] **Step 6: Commit any verification fixes**

If verification required source changes, run:

```bash
git status --short
git add <changed-files>
git commit -m "fix: stabilize experimental 3d mode"
```

Expected: a clean worktree after the final commit.

---

## Follow-Up Plans

After this foundation plan is complete, write separate plans for:

- mesh voxelization into a 3D solid mask
- volume raymarch rendering with orbit camera controls
- reduced 3D diagnostics and pressure residual readback
- 3D drag, lift, and side-force estimates
