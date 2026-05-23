# GPU Fluid Solver Design

## Context

OpenGL-CFD is currently an educational real-time 2D incompressible flow visualization tool. Its simulation is implemented in `FluidSolver` on the CPU, and `Renderer` uploads velocity, pressure, dye, and solid mask arrays to OpenGL textures every frame for visualization.

The project targets OpenGL 3.3. This keeps the app practical on macOS, where native OpenGL does not expose compute shaders. The GPU migration therefore uses fullscreen fragment-shader passes over floating-point textures and framebuffer objects instead of OpenGL 4.3 compute shaders.

The current CPU solver remains valuable as a reference implementation, diagnostics test target, and fallback while the GPU path reaches parity.

## Goals

- Move the per-frame fluid simulation state and solver passes from CPU arrays to GPU textures.
- Keep the implementation compatible with OpenGL 3.3.
- Avoid full-field CPU-to-GPU uploads during normal simulation frames.
- Add drag and lift estimates for the active solid obstacle.
- Keep diagnostics useful without introducing large synchronous GPU readbacks.
- Preserve the existing educational framing: this is an approximate visualization solver, not validated engineering CFD.

## Non-Goals

- Do not switch the project to OpenGL 4.3 compute shaders.
- Do not replace the colocated grid with a staggered MAC grid in this phase.
- Do not attempt validated production CFD accuracy.
- Do not add third-party GPU compute dependencies.
- Do not refactor mesh import or slicing beyond what is needed to feed the GPU solid-mask texture.

## Recommended Approach

Add a `GpuFluidSolver` beside the existing `FluidSolver`. The GPU solver owns simulation textures, ping-pong framebuffer targets, and shader programs. `Application` uses the GPU solver for the interactive app path, while the CPU solver remains buildable and covered by the existing diagnostics test.

The simulation advances by drawing a fullscreen quad into one or more floating-point render targets for each solver pass. Neighbor sampling replaces CPU grid loops. Iterative solves use ping-pong textures.

This approach provides the main performance win available in OpenGL 3.3: simulation fields stay resident on the GPU and the renderer samples them directly.

## Architecture

### `GpuFluidSolver`

Responsibilities:

- Own grid size, domain size, cell sizes, and simulation parameters.
- Allocate and destroy all GPU textures and framebuffer objects.
- Run fluid solver passes in a deterministic order.
- Expose texture IDs needed by `Renderer`.
- Accept solid masks from the existing slicer path.
- Maintain a small CPU-side diagnostics snapshot updated on a throttled interval.

Primary textures:

- velocity ping-pong: `GL_RG32F`
- pressure ping-pong: `GL_R32F`
- divergence: `GL_R32F`
- dye ping-pong: `GL_R32F`
- solid mask: `GL_R32F` initially for compatibility with slicer readback data
- force and diagnostics reduction targets: small `GL_RG32F` or `GL_RGBA32F` textures

### Renderer Integration

`Renderer` should support drawing either CPU-backed fields or GPU-backed textures during the transition. Once the GPU path is stable, the normal render path should sample the textures provided by `GpuFluidSolver` directly.

The current `Renderer::Draw(const FluidSolver&)` path uploads every field with `glTexSubImage2D`. The GPU path avoids those uploads and only binds the solver-owned textures.

### Application Integration

`Application` owns the interactive solver. For this phase, it should instantiate `GpuFluidSolver` for the running app and keep CPU solver tests independent.

The UI should keep the existing solver controls and add a small forces section:

- drag force estimate
- lift force estimate
- drag coefficient estimate
- lift coefficient estimate
- reference density
- reference length
- diagnostics update interval

The force and coefficient values should be labeled as estimates.

## Simulation Passes

Each step runs these GPU passes:

1. Diffuse velocity using Jacobi ping-pong iterations.
2. Project velocity:
   - compute divergence
   - clear pressure
   - solve pressure with Jacobi ping-pong iterations
   - subtract pressure gradient
3. Advect velocity with semi-Lagrangian backtracing.
4. Apply inflow, outflow, wall boundaries, and obstacle constraints.
5. Project velocity again after sources are applied.
6. Diffuse dye if the diffusion value is nonzero.
7. Advect dye.
8. Apply dye source and decay.
9. Periodically update diagnostics and force estimates.

This mirrors the current CPU solver order closely enough to make visual parity practical.

## Boundary Handling

The first GPU implementation should match the current CPU behavior rather than introduce a new fluid model:

- left boundary: fixed horizontal inflow when frontal source mode is disabled
- right boundary: outflow copy for velocity and fixed pressure outlet
- top and bottom: wall-style reflection for vertical velocity
- solid cells: zero velocity and zero dye
- pressure near solid cells: approximate Neumann boundary by sampling center pressure when a neighbor is solid
- scalar diffusion near solid cells: no-flux behavior by sampling center value when a neighbor is solid

The GPU shader code should keep boundary logic centralized where possible. If separate passes are simpler and faster to reason about, favor clarity over premature shader consolidation.

## Drag And Lift

Drag and lift are educational estimates computed around the solid obstacle boundary.

The first implementation should calculate force contributions for fluid cells adjacent to solid cells:

- estimate obstacle-facing normal from neighboring solid-mask samples
- sample local pressure
- estimate a simple viscous/shear contribution from nearby velocity gradients
- accumulate pressure and shear force components into drag and lift

Use wind-tunnel coordinates:

- positive drag is force in the positive X flow direction
- lift is force in the Y direction

Coefficient estimates:

```text
Cd = drag / (0.5 * density * inflowVelocity^2 * referenceLength)
Cl = lift / (0.5 * density * inflowVelocity^2 * referenceLength)
```

For a 2D educational solver, `referenceLength` is the most understandable default. The UI can call it reference length and default it to the approximate obstacle chord in domain units.

Force readback should avoid reading the full grid. The force pass writes contributions to a texture, then reduction passes reduce the force texture to a tiny final texture. The CPU reads only the final drag/lift values at a throttled interval.

## Diagnostics

Diagnostics should remain lightweight:

- CFL estimate
- max divergence estimate
- average divergence estimate
- pressure residual estimate
- GPU step timing if timer queries are added

The first implementation may compute diagnostics on reduced GPU textures and read back the final values every N frames, with N defaulting to 10. If a diagnostic requires a full-grid readback during development, it must be kept behind a debug-only path or explicit UI toggle.

## Performance Strategy

The expected performance improvements come from:

- eliminating per-frame uploads of velocity, pressure, dye, and mask fields
- using texture sampling hardware for advection
- parallelizing Jacobi and projection passes across fragments
- reading back only tiny reduced diagnostics/force textures

Key risks:

- many fullscreen passes per frame can become fill-rate bound at high grid sizes
- Jacobi pressure solve still needs many iterations
- careless `glReadPixels` usage can stall the GPU pipeline
- excessive shader program switches can become measurable

Initial optimization priorities:

1. Keep simulation fields on GPU.
2. Batch simple pass setup through a reusable fullscreen-pass helper.
3. Throttle diagnostics and force readback.
4. Add optional timing after correctness and UI integration are stable.

## Testing And Verification

CPU tests should remain in place. GPU tests are harder because they require a valid OpenGL context, so verification should combine automated and manual checks:

- keep `FluidSolverDiagnosticsTest` passing for the CPU reference
- add lightweight unit tests for shared force/coefficient math that does not require OpenGL
- add GL runtime error checks around GPU pass setup during development
- compare GPU visual behavior against CPU reference on the default airfoil scene
- verify that display modes show nonblank velocity, pressure, dye, and solid mask output
- verify that drag and lift remain finite and update when obstacle shape or inflow velocity changes
- verify that normal frames do not perform full-field readback

## Migration Plan

The safest migration is incremental:

1. Add GPU texture and pass infrastructure without changing app behavior.
2. Implement GPU initialization, obstacle upload, and direct renderer sampling.
3. Port core simulation passes.
4. Add a UI toggle or compile-time switch for CPU/GPU comparison if useful.
5. Make the GPU solver the default app path once stable.
6. Add drag/lift force reduction and UI.
7. Add diagnostics reduction and throttled readback.
8. Document limitations and update README.

## Open Questions Resolved

- GPU backend: OpenGL 3.3 fragment-shader passes, not compute shaders.
- Solver parity target: match current CPU behavior first.
- CPU solver status: keep as reference and test target.
- Drag/lift scope: educational estimates, not validated aerodynamic coefficients.
