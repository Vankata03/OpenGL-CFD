# OpenGL-CFD

Interactive 2D incompressible flow visualization around simple obstacles and imported glTF geometry. The app combines an OpenGL 3.3 GPU solver, Dear ImGui controls, and a mesh slicer that turns a 3D model cross-section into a 2D obstacle mask. The CPU solver remains as a reference implementation for tests.

This is an educational real-time visualization project. It is not a validated production CFD solver.

## Features

- OpenGL 3.3 fragment-shader fluid simulation using floating-point textures and framebuffer ping-pong passes.
- Throttled GPU readback for diagnostics and educational drag/lift estimates.
- Wind-tunnel style inflow from the left side of the domain.
- Built-in NACA-like airfoil obstacle reset.
- glTF/glB mesh loading through TinyGLTF.
- GPU-based slicing of imported meshes into a solver obstacle mask.
- OpenGL texture visualization for dye density, velocity magnitude, and pressure.
- Dear ImGui controls for simulation, visualization, and geometry slicing.

## Requirements

- CMake 3.20 or newer.
- A C++17 compiler.
- Git, because CMake fetches GLFW, GLM, ImGui, and TinyGLTF at configure time.
- OpenGL 3.3 support for the 2D solver.
- OpenGL 4.3 compute shader support for experimental 3D mode.

Platform notes:

- macOS: install Xcode Command Line Tools with `xcode-select --install`. OpenGL is deprecated by Apple but still available for the OpenGL 3.3 2D mode.
- Linux: install your distribution's OpenGL and X11/Wayland development packages before configuring. On Ubuntu-like systems, GLFW commonly needs packages such as `libx11-dev`, `libxrandr-dev`, `libxinerama-dev`, `libxcursor-dev`, and `libxi-dev`.
- Windows: use Visual Studio 2022 or another CMake-supported C++17 toolchain.

Experimental 3D mode requires OpenGL 4.3 compute shaders. Native macOS OpenGL does not expose this feature level, and many macOS virtual machines expose only OpenGL 4.1 or 4.3 without complete application compatibility. Use Windows or Linux with a driver that reports OpenGL 4.3+ for the 3D mode.

## Build

From the repository root:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 8
```

For Visual Studio multi-config generators on Windows:

```powershell
cmake -S . -B build
cmake --build build --config Release
```

CMake copies `src/Shaders` and `assets` next to the built executable after each successful build, so the app can be launched from the build output directory.

## Run

macOS/Linux single-config builds:

```bash
cd build
./OpenGL-CFD
```

Windows Visual Studio builds:

```powershell
.\build\Release\OpenGL-CFD.exe
```

The default mesh path in the UI is `assets/car.gltf`. Press **Load Mesh** after startup to load and slice that model.

## Controls

General:

- **Escape**: close the application.
- **Pause**: pause or resume simulation stepping.
- **Time Step**: adjust the fixed simulation time step used each frame.

Solver settings:

- **Viscosity**: controls velocity diffusion.
- **Diffusion**: controls dye diffusion.
- **Inflow Velocity**: controls the left-boundary wind speed.
- **Jacobi Iterations**: controls pressure and diffusion solver iterations.
- **Diagnostics**: shows `dx`, `dy`, max/average divergence, CFL estimate, and pressure residual.
- **Force Estimates**: shows educational drag, lift, Cd, and Cl estimates with density and reference-length controls.
- **Reset Obstacle**: restores the built-in NACA-like airfoil mask.

Visualization:

- **Dye**: shows injected dye/smoke density.
- **Velocity**: shows velocity magnitude as a heatmap.
- **Pressure**: shows the pressure field as a heatmap.

3D mode:

- **3D Mode**: switches from the 2D solver to the experimental OpenGL 4.3 compute-shader solver when supported.
- **3D Display**: shows dye or pressure from the 3D simulation volume.
- **Slice Axis / Slice Offset**: inspect a plane through the 3D volume.
- **Intensity**: adjusts slice visualization brightness.

Geometry slicer:

- **File**: path to a `.gltf` or `.glb` file.
- **Load Mesh**: loads the mesh and updates the obstacle mask.
- **Show Preview Overlay**: draws the loaded mesh over the simulation.
- **Wireframe**: toggles wireframe mesh preview.
- **Slice Offset**: moves the slice plane.
- **Thickness**: changes the slice band thickness.
- **Position / Scale / Rotation**: transforms the mesh before slicing.
- **Center on Grid**: moves the mesh to the solver domain center.
- **Front / Top / Side**: applies orientation presets.

## Screenshots

Recommended screenshot path:

```text
docs/screenshots/main-window.png
```

![OpenGL-CFD main window](docs/screenshots/main-window.png)

On macOS, one way to capture it is:

```bash
mkdir -p docs/screenshots
screencapture -x docs/screenshots/main-window.png
```

If macOS blocks capture, enable Screen Recording permission for the terminal or Codex app in **System Settings > Privacy & Security > Screen Recording**, then rerun the capture command.

## Project Structure

```text
src/
  Application.*          Window, OpenGL context, main loop, ImGui UI
  FluidSolver.*          CPU reference solver used by diagnostics tests
  GpuFluidSolver.*       OpenGL texture/FBO solver and reduced readbacks
  Renderer.*             OpenGL textures, shaders, mesh previews
  Shader.h               Small shader compile/link helper
  Geometry/
    Mesh.*               OpenGL mesh wrapper
    SceneImporter.*      glTF/glB import through TinyGLTF
    Slicer.*             Mesh-to-obstacle-mask rendering pass
  Shaders/
    fluid.*              Simulation field visualization
    FluidSim/            GPU solver pass shaders
    mesh.*               Mesh preview rendering
    slicer.*             Slice-mask rendering
assets/
  car.gltf               Demo vehicle mesh
vendor/
  glad/                  Vendored OpenGL loader
```

## Current Limitations

- The 2D solver is a simplified Stable Fluids implementation, not a validated engineering CFD code.
- The experimental 3D solver is an early low-resolution OpenGL 4.3 compute-shader volume path, not validated engineering CFD.
- It uses a colocated grid rather than a staggered MAC grid, so pressure/velocity coupling is limited.
- Boundary handling around solid obstacles is approximate.
- Mesh slicing produces a rasterized 2D mask from a slice band; it is not a robust watertight volume classifier.
- Imported glTF scene node transforms, materials, and complex asset features are only partially handled.
- There are no automated numerical validation tests yet.
- Drag, lift, Cd, and Cl are educational estimates from the 2D pressure/velocity fields, not validated aerodynamic measurements.
- The interactive solver keeps simulation fields on the GPU, but diagnostics and force estimates still use small throttled readbacks that can affect frame pacing if updated too frequently.

## Suggested Bachelor Project Scope

A defensible bachelor project scope is:

> A real-time educational OpenGL tool for visualizing 2D incompressible flow around airfoil and vehicle silhouettes.

Strong additions for the thesis:

- Add divergence and residual metrics before/after projection.
- Add streamline or particle-trail rendering.
- Add vorticity visualization.
- Add benchmark scenes such as cylinder flow and lid-driven cavity.
- Add CSV export for pressure, velocity, and solver performance.
- Validate, calibrate, and export drag/lift estimates with clear assumptions and limitations.
