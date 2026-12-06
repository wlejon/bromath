# bromath

[![CI](https://github.com/wlejon/bromath/actions/workflows/ci.yml/badge.svg)](https://github.com/wlejon/bromath/actions/workflows/ci.yml)
[![CodeQL](https://github.com/wlejon/bromath/actions/workflows/codeql.yml/badge.svg)](https://github.com/wlejon/bromath/actions/workflows/codeql.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

Header-only C++20 shared math primitives for the [bro ecosystem](https://github.com/wlejon/bro/blob/main/docs/ecosystem.md), with zero third-party dependencies.

`bromath` sits at the bottom of the stack — it depends on nothing and is consumed across the engine libraries (`bro`, `broaudio`, `bromesh`, `broflora`, `broimage`, the ML crates, and more). It has no JavaScript binding of its own; `bro` exposes the parts apps need under `bro.math`.

## Quick Start

Include only the headers you need (or `<bromath/bromath.h>` for everything):

```cpp
#include <bromath/vec.h>
#include <bromath/quat.h>

using bromath::Vec3;
using bromath::Quat;
using bromath::vdot;
```

## Capabilities

- **Scalars & angles (`scalar.h`, `angle.h`)**: constants, clamping, `lerp`/`remap`/`smoothstep`, and radian wrapping/delta helpers.
- **Linear algebra (`vec.h`, `quat.h`, `mat.h`, `transform.h`)**: `Vec2`/`Vec3`, `xyzw` `Quat`, column-major `Mat4` (TRS, `mlookAt`, `mperspective`, `mortho`), and `Transform`.
- **Geometry & queries (`aabb.h`, `plane.h`, `sphere.h`, `segment.h`, `ray.h`, `frustum.h`)**: bounds, planes, spheres, capsules, ray intersections, and Gribb–Hartmann frustum culling.
- **Color, curves & easing (`color.h`, `curves.h`, `easing.h`)**: linear/sRGB `Color`/`Color8`, CSS/hex/HSV parsing, Bézier/Hermite/Catmull–Rom splines, and Penner easing functions.
- **SIMD & batch kernels (`simd.h`)**: `Simd4f` (SSE2/AVX2 on x86-64, NEON on AArch64, scalar fallback) and batch `Vec3`, transform, and overlap kernels.
- **Utilities (`rng.h`, `hash.h`, `smoother.h`, `grid.h`, `spatial_hash.h`)**: `splitmix64` RNG, FNV-1a/cell hashing, one-pole smoother, grid helpers, and `SpatialHash3D`.

## Conventions

- **Free functions** (`vdot(a, b)`, `qrotate(q, v)`, `mmul(a, b)`) keep POD types trivially copyable and bindings-friendly.
- **Column-major `Mat4`** (OpenGL / glTF / Jolt; `Mat4::data` fits `glUniformMatrix4fv` with `transpose=GL_FALSE`).
- **`xyzw` quaternions** with identity `(0, 0, 0, 1)`, **XY `Vec2`**, and **radians** unless named otherwise.
- Standard-library headers only (plus SIMD intrinsics in `simd.h`; `<string>`/`<string_view>` only in `color.h`).

## Building & Consuming

```bash
cmake -B build
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

`bromath` exports the header-only target `bromath::bromath` (alias of `bromath`). Tests build only when top-level (`BROMATH_TESTS` defaults to `PROJECT_IS_TOP_LEVEL`):

```cmake
set(BROMATH_DIR "${CMAKE_SOURCE_DIR}/../bromath" CACHE PATH "Standalone bromath checkout")
if(NOT TARGET bromath)
    if(EXISTS "${BROMATH_DIR}/CMakeLists.txt")
        add_subdirectory("${BROMATH_DIR}" "${CMAKE_BINARY_DIR}/bromath" EXCLUDE_FROM_ALL)
    else()
        add_subdirectory("${CMAKE_SOURCE_DIR}/third_party/bromath"
                         "${CMAKE_BINARY_DIR}/bromath" EXCLUDE_FROM_ALL)
    endif()
endif()

target_link_libraries(your_target PUBLIC bromath::bromath)
```

CI builds and tests across Linux (GCC + Clang), Windows (MSVC), and macOS/arm64, reporting header coverage (`-DBROMATH_COVERAGE=ON` on GCC/Clang) and running [CodeQL](.github/workflows/codeql.yml).

## Out of Scope

Domain-specific math lives in sibling libraries: tensor/NN ops in `brotensor`, DSP in `broaudio`, mesh & BVH ops in `bromesh`, procedural noise in `brokernel`, and steering/AI in `brogameagent`.

## Documentation

| Document | Contents |
|---|---|
| [API Reference](docs/reference.md) | Complete header-by-header symbol table, conventions, scope boundaries, and versioning |

## License

[MIT](LICENSE)
