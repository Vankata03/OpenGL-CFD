cmake_minimum_required(VERSION 3.20)
set(CMAKE_POLICY_VERSION_MINIMUM 3.20)

project(OpenGL-CFD LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()

include(FetchContent)

find_package(OpenGL REQUIRED)

# GLFW
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
  glfw
  GIT_REPOSITORY https://github.com/glfw/glfw.git
  GIT_TAG        3.3.8
)
FetchContent_MakeAvailable(glfw)

# GLM
FetchContent_Declare(
  glm
  GIT_REPOSITORY https://github.com/g-truc/glm.git
  GIT_TAG        0.9.9.8
)
FetchContent_MakeAvailable(glm)

# ImGui
FetchContent_Declare(
  imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG        docking
)
FetchContent_MakeAvailable(imgui)

# TinyGLTF
set(TINYGLTF_BUILD_LOADER_EXAMPLE OFF CACHE BOOL "" FORCE)
set(TINYGLTF_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(TINYGLTF_BUILD_TESTS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
  tinygltf
  GIT_REPOSITORY https://github.com/syoyo/tinygltf.git
  GIT_TAG        v2.8.17
)
FetchContent_MakeAvailable(tinygltf)

# GLAD
add_library(glad STATIC vendor/glad/src/glad.c)
target_include_directories(glad PUBLIC vendor/glad/include)

# Source files
file(GLOB_RECURSE SOURCES "src/*.cpp" "src/*.c")

add_executable(OpenGL-CFD ${SOURCES})

target_include_directories(OpenGL-CFD PUBLIC
    src
    ${glfw_SOURCE_DIR}/include
    ${glm_SOURCE_DIR}
    ${imgui_SOURCE_DIR}
)

target_link_libraries(OpenGL-CFD PRIVATE
    glfw
    glad
    OpenGL::GL
    tinygltf
)

# ImGui source files need to be compiled as part of the project
target_sources(OpenGL-CFD PRIVATE
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)

add_custom_command(TARGET OpenGL-CFD POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            ${CMAKE_CURRENT_SOURCE_DIR}/src/Shaders
            $<TARGET_FILE_DIR:OpenGL-CFD>/src/Shaders
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            ${CMAKE_CURRENT_SOURCE_DIR}/assets
            $<TARGET_FILE_DIR:OpenGL-CFD>/assets
)

add_executable(FluidSolverDiagnosticsTest
    tests/FluidSolverDiagnosticsTest.cpp
    src/FluidSolver.cpp
)
target_include_directories(FluidSolverDiagnosticsTest PRIVATE src)
add_test(NAME FluidSolverDiagnosticsTest COMMAND FluidSolverDiagnosticsTest)

add_executable(SimulationMetricsTest
    tests/SimulationMetricsTest.cpp
)
target_include_directories(SimulationMetricsTest PRIVATE src)
add_test(NAME SimulationMetricsTest COMMAND SimulationMetricsTest)

add_executable(FluidGrid3DTest
    tests/FluidGrid3DTest.cpp
)
target_include_directories(FluidGrid3DTest PRIVATE src)
add_test(NAME FluidGrid3DTest COMMAND FluidGrid3DTest)

add_executable(OpenGLCapabilitiesTest
    tests/OpenGLCapabilitiesTest.cpp
    src/OpenGLCapabilities.cpp
)
target_include_directories(OpenGLCapabilitiesTest PRIVATE src vendor/glad/include)
target_link_libraries(OpenGLCapabilitiesTest PRIVATE glad)
add_test(NAME OpenGLCapabilitiesTest COMMAND OpenGLCapabilitiesTest)
