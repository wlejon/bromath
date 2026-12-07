# AGENTS.md — bromath

## Role & Boundaries

`bromath` is the header-only C++20 shared math library at the bottom of the `bro` ecosystem stack. It provides scalars, angles, vectors, quaternions, column-major matrices, transforms, geometry/intersection queries, color/curves/easing, SIMD batch kernels, RNG, hashing, smoothers, and spatial grids.

- **Zero dependencies**: standard-library headers only, plus platform SIMD intrinsics in `simd.h`.
- **No JS bindings**: `bro` exposes the subset apps need under `bro.math`.
- **Out of scope**: tensor/NN ops (`brotensor`), DSP (`broaudio`), mesh/BVH ops (`bromesh`), procedural noise (`brokernel`), and steering/AI (`brogameagent`).

## Build & Test

Requires CMake 3.24+ and a C++20 compiler.

```bash
# Linux / macOS (Ninja)
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure

# Windows (MSVC)
cmake -B build
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure

# Coverage (Linux / macOS, GCC or Clang only)
cmake -B build-cov -G Ninja -DBROMATH_COVERAGE=ON
cmake --build build-cov
ctest --test-dir build-cov --output-on-failure
```

## CMake Options & Targets

| Option / Target | Default / Type | Purpose |
|---|---|---|
| `BROMATH_TESTS` | `PROJECT_IS_TOP_LEVEL` | Builds tests and standalone header checks |
| `BROMATH_COVERAGE` | `OFF` | Enables `--coverage -O0 -g` (GCC/Clang, top-level only) |
| `bromath` (`bromath::bromath`) | `INTERFACE` | Header-only library exporting `include/` (`cxx_std_20`) |
| `bromath_test` | Executable (`ctest`) | Full unit test suite |
| `bromath_test_simd_scalar` | Executable (`ctest`) | Runs `test_simd.cpp` with `-DBROMATH_SIMD_FORCE_SCALAR` |
| `bromath_header_check` | `OBJECT` library | Compiles every `include/bromath/*.h` alone as its own TU |

## Repository Layout

```
include/bromath/   22 public C++20 headers + umbrella header bromath.h
tests/             Unit tests (test_*.cpp), test_framework.h, header hygiene check
docs/              reference.md (complete symbol table and conventions)
.github/workflows/ ci.yml (Linux GCC/Clang, Windows MSVC, macOS arm64 + coverage), codeql.yml
```

## Load-Bearing Invariants

- **File size limit**: keep every source and header file strictly under 1,000 lines; decompose rather than grow past it.
- **Zero external dependencies**: never pull in third-party libraries or sibling repos.
- **Header hygiene**: every header under `include/bromath/` must compile standalone (`bromath_header_check`, `-Wall -Wextra` / `/W4`). `<string>` and `<string_view>` are allowed **only** in `color.h` (`parseCSSColor`).
- **SIMD scalar parity**: any change to `simd.h` must produce matching results on both intrinsic paths (SSE2/AVX2/NEON) and the scalar fallback tested by `bromath_test_simd_scalar`.
- **Math conventions**: free functions over trivially copyable POD aggregates; column-major `Mat4`; `xyzw` `Quat` with identity `(0, 0, 0, 1)`; XY `Vec2`; radians unless named otherwise.
- **Ecosystem workflow**: edit sibling repos in `../<name>`, never under a consumer's `_deps/<name>-src/`. Ecosystem consumers depend on `bromath` via `cmake/bro_deps.cmake` tracking `main` (release tags lock commits via `cmake/bro_lock.cmake`).
