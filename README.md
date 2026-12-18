# 2D flow viewer

[Open the interactive demo](https://sungjae-blog.vercel.app/aero-cfd/) · [Build and verify](#build--verify) · [Model limits](#limitations)

Choose an airfoil and change its angle of attack while holding the Reynolds number fixed. Compare the speed field with the vorticity field. Speed shows where the flow accelerates, while vorticity highlights local rotation in the wake.

The browser runs a C++17 lattice Boltzmann solver (D2Q9, BGK) compiled to WebAssembly. It displays velocity, density and vorticity as the simulation evolves.

> **Project role / development approach**  
> I defined the project scope, solver requirements, interfaces, verification checks, and browser integration goals. AI coding agents were used extensively during implementation; generated code was reviewed and iterated against the expected numerical behavior and smoke tests. This is a personal learning/engineering project, not a validated aerospace CFD tool.

## Why Lattice-Boltzmann

The quantities visualized — density ρ and velocity **u** — are direct moments of the distribution functions (`ρ = Σ fᵢ`, `u = Σ fᵢ cᵢ / ρ`). There is no pressure-Poisson solve, solids can be represented with bounce-back boundaries, and the inner loop maps cleanly to a WASM hot path.

## Physics

- **D2Q9 BGK**, single relaxation time.
- Viscosity derived from Reynolds number with stability limits enforced for the chosen low-Mach regime.
- Step order: **collide → stream → applyBoundaries**.
- Inlet velocity boundary, zero-gradient outlet, and free-stream top/bottom boundaries.
- Airfoil geometry uses a NACA 4-digit thickness law mapped to a boolean solid mask.

Macroscopic fields (ρ, uₓ, u_y) are stored as `float32` for zero-copy `HEAPF32` views from JavaScript; the distribution functions are stored as double and the solid mask as `uint8`.

## Shapes

The solid body is represented as a boolean mask, so geometry can be swapped without changing the solver architecture.

| Shape    | Geometry | Flow character |
|----------|----------|----------------|
| airfoil  | NACA 4-digit thickness law | streamlined external flow |
| cylinder | circle | classic alternating-vortex wake |
| ellipse  | ellipse with adjustable thickness | intermediate bluffness |
| box      | rectangle | sharp-edged separation |

## Layout

```
include/lbm/lbm.hpp        D2Q9 BGK solver
include/lbm/geometry.hpp   solid masks
src/native_main.cpp        native physics smoke test
src/wasm_bindings.cpp      WASM exports
web/index.html, render.js  browser visualization
build_wasm.sh              emscripten build
CMakeLists.txt             native build + ctest
```

## Build & verify

```bash
cmake -S . -B build
cmake --build build
(cd build && ctest --output-on-failure)
```

The smoke test checks numerical finiteness, density bounds, flow acceleration, and low-Mach operating conditions.

Then build the WASM target:

```bash
./build_wasm.sh
python3 -m http.server -d web 8000
```

## Limitations

- **Weakly-compressible / low-Mach** model (`Ma < 0.3`).
- **2D section only**; not a 3D aerodynamic model.
- **Single-relaxation BGK**; high-Reynolds-number behavior is limited.
- Intended for visualization and learning, not engineering certification or production analysis.

## Roadmap

- Surface integration for **Cd / Cl vs AoA**
- **MRT** collision for improved stability
- **wasm-simd128** optimization
- Optional coupling with `flightdyn` inputs
