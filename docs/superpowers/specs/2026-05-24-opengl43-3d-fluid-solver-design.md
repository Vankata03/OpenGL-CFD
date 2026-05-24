# OpenGL 4.3 3D Fluid Solver Design

## Context

OpenGL-CFD is currently an educational real-time 2D incompressible flow visualization tool. The interactive app uses `GpuFluidSolver`, which stores velocity, pressure, dye, and obstacle state in 2D OpenGL textures and advances the simulation with fullscreen fragment-shader passes.

Imported glTF geometry is currently turned into a single 2D obstacle mask through `Slicer`. That means the visible 3D model is only used to produce one cross-section for a 2D solver.

The next phase should add a true 3D simulation path using OpenGL 4.3 compute shaders. OpenGL 4.3 is the minimum target because it introduces compute shaders and shader image load/store. This avoids the awkward OpenGL 3.3 layer-by-layer fragment-pass design while staying more widely runnable than requiring OpenGL 4.6.

## Goals

- Add a real 3D incompressible fluid solver, not independent stacked 2D slices.
- Use OpenGL 4.3 compute shaders as the GPU backend.
- Store simulation state as 3D fields with 3D neighbor sampling.
- Keep the current 2D solver available as a fallback and comparison path.
- Add a first practical 3D visualization path using volume smoke and/or slice inspection.
- Keep the project educational and interactive at modest resolutions.

## Non-Goals

- Do not remove the existing 2D solver in this phase.
- Do not claim validated engineering CFD accuracy.
- Do not build a production aerodynamic analysis tool.
- Do not implement turbulence models, adaptive meshes, or a staggered MAC grid in the first 3D pass.
- Do not target native macOS OpenGL for this mode, since macOS does not expose OpenGL 4.3+.
- Do not implement multiple independent 2D slice simulations and present them as 3D physics.

## Rejected Alternative: Stacked 2D Slices

Stacked 2D slices would run separate 2D simulations at different depth positions. That can look volumetric, but it is not a 3D fluid simulation:

- no vertical/depth velocity component
- no pressure coupling between slices
- no 3D divergence constraint
- no true flow around the full volume of an imported object

The selected design uses one 3D simulation volume. Work may still be dispatched in 3D thread groups or visualized by slices, but each cell samples neighboring cells in X, Y, and Z, and pressure projection solves a 3D Poisson problem over the whole volume.

## Recommended Approach

Add `GpuFluidSolver3D` beside `GpuFluidSolver`. It should own 3D textures, compute shader programs, dispatch sizing, simulation parameters, and reduced diagnostics. `Application` should expose a solver mode selector:

- `2D`: current `GpuFluidSolver`
- `3D`: new `GpuFluidSolver3D`

The first 3D implementation should target low-to-moderate resolution presets:

- low: `64 x 32 x 32`
- default: `96 x 48 x 48`
- high: `128 x 64 x 64`

These dimensions keep pressure iterations and advection costs manageable while proving the true 3D data model.

## OpenGL Requirements

The 3D mode requires an OpenGL 4.3 core profile context with compute shader support. Startup should detect the active OpenGL version and only enable 3D mode when the runtime supports it. This may work in a VM only if the VM exposes OpenGL 4.3 compute shaders; native macOS OpenGL and many VM virtual GPUs will not.

Required implementation changes:

- request an OpenGL 4.3 core context when 3D mode is enabled or when the app is built for the 3D target
- regenerate or replace the current GLAD loader so OpenGL 4.3 functions are available
- add compute shader loading to `Shader`
- add runtime checks for compute shader support and useful limits such as work group size

The existing 2D path can continue to run on OpenGL 3.3 if the app preserves a compatibility startup mode. The first implementation may instead require OpenGL 4.3 globally for simplicity, but the design should keep 2D fallback conceptually separate.

## 3D Simulation State

`GpuFluidSolver3D` should store fields as 3D textures:

- velocity ping-pong: `GL_RGBA32F`, using `(u, v, w, unused)`
- pressure ping-pong: `GL_R32F`
- divergence: `GL_R32F`
- dye/smoke ping-pong: `GL_R32F`
- solid mask: `GL_R32F`
- optional obstacle velocity/source: `GL_RGBA32F`
- diagnostics/force reduction buffers: SSBO or small textures

World-space domain dimensions should be explicit, for example:

- width: `1.0`
- height: `0.5`
- depth: `0.5`

Cell sizes become `dx`, `dy`, and `dz`. All advection, diffusion, divergence, pressure, and gradient operations must use those three spacings.

## Compute Passes

Each simulation step should run these compute passes:

1. Diffuse velocity with Jacobi iterations.
2. Project velocity:
   - compute 3D divergence
   - clear pressure
   - solve pressure with 3D Jacobi iterations
   - subtract 3D pressure gradient
3. Advect velocity by semi-Lagrangian backtracing through the 3D velocity field.
4. Apply inflow, outflow, wall, and obstacle boundaries.
5. Project velocity again after sources and boundary changes.
6. Diffuse dye/smoke if diffusion is nonzero.
7. Advect dye/smoke through the 3D velocity field.
8. Apply dye/smoke source and decay.
9. Periodically update diagnostics and force estimates.

Each compute shader should use fixed work group dimensions such as `8 x 8 x 4` or `8 x 8 x 8`, selected after checking runtime limits. Dispatch dimensions should ceil-divide the volume dimensions and bounds-check each invocation.

## Boundary Handling

The first 3D solver should match the educational wind-tunnel behavior of the 2D solver:

- left boundary: fixed inflow in positive X
- right boundary: outflow copy and fixed pressure outlet
- top, bottom, front, and back boundaries: wall behavior initially
- solid cells: zero velocity and zero dye
- pressure near solid cells: approximate Neumann behavior by sampling center pressure when a neighbor is solid
- scalar fields near solid cells: no-flux behavior by sampling center value when a neighbor is solid

This boundary model is simple enough to implement and debug while still producing real 3D flow behavior.

## 3D Obstacle Volume

The current `Slicer` only captures a 2D mask. The 3D path needs a voxelized solid volume.

Initial implementation:

- add `Voxelizer3D`
- render or classify the imported mesh into a `width x height x depth` solid mask
- start with a conservative shell/occupancy voxelizer suitable for educational visuals
- upload the result to the 3D solid-mask texture

The first version does not need robust watertight inside/outside classification. It should document that thin or non-watertight meshes may produce approximate masks. Built-in primitive obstacles such as sphere, box, and cylinder should also be available for debugging the solver independently of glTF voxelization.

## Rendering

The first 3D renderer should prioritize clarity and debuggability:

- orbital camera controls
- mesh/obstacle preview in the 3D domain
- volume smoke rendering by raymarching the dye texture
- optional slice inspector for XY, XZ, and YZ planes
- optional vector/streamline preview once the solver is stable

`Renderer3D` should be separate from the existing 2D `Renderer` at first. Sharing shader helpers is fine, but 2D and 3D drawing should not be tangled.

## UI

Add controls for:

- solver mode: 2D or 3D
- 3D resolution preset
- pause and time step
- viscosity, diffusion, inflow velocity, pressure iterations
- volume display intensity
- active debug view: smoke volume, pressure slice, velocity magnitude slice, solid mask slice
- slice axis and slice offset for debugging
- reset 3D obstacle
- load and voxelize mesh

The UI should clearly label the 3D solver as educational and experimental.

## Diagnostics

Diagnostics should stay lightweight:

- CFL estimate using `dx`, `dy`, and `dz`
- max divergence
- average divergence
- pressure residual estimate
- GPU step time if timer queries are added

For the first pass, reductions may use SSBO atomics or multi-pass reductions. The CPU should only read reduced values, not full 3D fields, during normal simulation.

## Force Estimates

3D drag and lift estimates should come after the base 3D simulation is stable. The force pass should accumulate pressure and approximate shear contributions around fluid cells adjacent to solid cells.

Wind-tunnel axes:

- drag: positive X
- lift: positive Y
- side force: positive Z

Coefficient estimates should use 3D reference area rather than the 2D reference length:

```text
Cd = drag / (0.5 * density * inflowVelocity^2 * referenceArea)
Cl = lift / (0.5 * density * inflowVelocity^2 * referenceArea)
Cs = sideForce / (0.5 * density * inflowVelocity^2 * referenceArea)
```

These values remain educational estimates unless later validated.

## Testing And Verification

Automated tests:

- keep existing CPU diagnostics tests passing
- add tests for 3D indexing and dispatch-size helper math
- add tests for CFL and coefficient calculations that do not require OpenGL

Runtime verification:

- verify OpenGL 4.3 context creation and GLAD function loading
- verify compute shaders compile and dispatch
- verify each 3D texture is allocated with expected dimensions and formats
- verify fields stay finite after several steps
- verify divergence decreases after projection in a simple obstacle-free scene
- verify smoke moves through the volume under inflow
- verify solid cells clear velocity and dye
- verify the app can fall back to or still run the 2D mode

Manual scenes:

- empty tunnel
- sphere obstacle
- cylinder obstacle
- imported vehicle mesh after voxelization

## Migration Plan

1. Add OpenGL 4.3 context and loader support.
2. Add compute shader loading and dispatch helpers.
3. Add `GpuFluidSolver3D` allocation, clear passes, and basic stepping shell.
4. Implement 3D advection, divergence, pressure solve, and gradient subtraction.
5. Add primitive 3D solid masks and boundary handling.
6. Add volume/slice rendering and camera controls.
7. Add UI solver-mode selection and 3D controls.
8. Add mesh voxelization.
9. Add reduced diagnostics.
10. Add 3D force estimates.
11. Update README with platform requirements and limitations.

## Open Questions Resolved

- 3D physics target: true 3D solver, not stacked independent 2D slices.
- GPU backend: OpenGL 4.3 compute shaders.
- OpenGL 4.6 requirement: rejected as unnecessary for the first compute-shader solver.
- macOS native support: not a target for 3D mode; use Windows/Linux with OpenGL 4.3+, or another backend later.
- Existing 2D path: keep as fallback and comparison path.
