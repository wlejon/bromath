# bromath Reference

Complete header-by-header API inventory, conventions, scope boundaries, and build integration notes for `bromath`.

## Headers (`include/bromath/`)

All headers include only the C++ standard library (plus platform SIMD intrinsics in `simd.h`). `color.h`'s CSS color parser is the sole user of `<string>` / `<string_view>`. Include individual headers or use the umbrella header `<bromath/bromath.h>`.

### Scalars & Angles

| Header | Contents |
|---|---|
| `scalar.h` | Constants (`PI`, `TWO_PI`, `HALF_PI`, `INV_PI`, `INV_TWO_PI`, `DEG2RAD`, `RAD2DEG`), `min`, `max`, `clamp`, `saturate`, `lerp`, `mix`, `invLerp`, `remap`, `smoothstep`, `smoothstep01`, `smootherstep`, `step`, `sign`, `abs`, `sqr`, `nearlyEqual`, `deg2rad`, `rad2deg` |
| `angle.h` | `wrapAngle`, `wrapAngle2Pi`, `angleDelta`, `angleLerp` |

### Vectors, Quaternions, Matrices & Transforms

| Header | Contents |
|---|---|
| `vec.h` | `Vec2`, `Vec3`, and free-function ops: `vdot`, `vcross`, `vlen`, `vlen2`, `vnorm`, `vnormOr`, `vdist`, `vdist2`, `vlerp`, `vreflect`, `vproject`, `vperpendicular`, `vmin`, `vmax` |
| `quat.h` | `Quat` (`xyzw`), `qidentity`, `qmul`, `qconjugate`, `qinverse`, `qdot`, `qlen`, `qlen2`, `qnorm`, `qrotate`, `qaxisAngle`, `qfromTo`, `qfromEuler`, `qtoEuler`, `qslerp`, `qnlerp` |
| `mat.h` | `Mat4` (column-major), `midentity`, `mmul`, `minverse`, `mtranspose`, `mtranslate`, `mscale`, `mfromQuat`, `mfromTRS`, `mdecompose`, `mtransformPoint`, `mtransformDir`, `mlookAt`, `mperspective`, `mortho` |
| `transform.h` | `Transform { pos, rot, scale }`, `tidentity`, `ttoMat4`, `tfromMat4`, `tmul`, `ttransformPoint`, `ttransformDir` |

### Geometry & Intersection

| Header | Contents |
|---|---|
| `aabb.h` | `AABB2`, `AABB3`, `acontains`, `aintersects`, `aexpand`, `amerge`, `afromPoints`, `atransform` (Arvo), `acenter`, `aextent`, `ahalfExtent`, `aisEmpty` |
| `plane.h` | `Plane` (implicit form), `pfromPointNormal`, `pfromPoints`, `psignedDistance`, `pproject` |
| `sphere.h` | `Sphere`, `scontains`, `sintersects`, `sintersectVolume` (lens-volume closed form) |
| `segment.h` | `Capsule` (segment + radius), `closestSegmentSegment2`, `segmentSegmentDistance`, `capsulePenetration`, `capsulesIntersect` (Ericson §5.1.9) |
| `ray.h` | `Ray`, `RayHit`, `rat`, `rIntersectAABB` (slab), `rIntersectSphere`, `rIntersectPlane`, `rIntersectTriangle` (Möller–Trumbore) |
| `frustum.h` | `Frustum` (six planes from VP matrix via Gribb–Hartmann), `ffromViewProj`, `fcontains`, `fintersects` (point/AABB/sphere culling) |

### Color, Curves & Easing

| Header | Contents |
|---|---|
| `color.h` | `Color` (linear RGBA float), `Color8` (sRGB byte), `cfromHSV`, `cfromHex`, `cfromColor8`, `ctoColor8`, `clerp`, `csrgbToLinear`, `clinearToSrgb`, `parseCSSColor` |
| `curves.h` | `ccubicEase` (CSS-style), `cbezier`, `cbezierTangent`, `chermite`, `ccatmullRom` (centripetal) |
| `easing.h` | Penner easing set: `easeLinear` and the `In`/`Out`/`InOut` variants of `Quad`, `Cubic`, `Quart`, `Quint`, `Sine`, `Expo`, `Circ`, `Back`, `Elastic`, `Bounce` |

### SIMD & Batch Kernels

| Header | Contents |
|---|---|
| `simd.h` | `Simd4f` (SSE2/AVX2 on x86-64, NEON on AArch64, scalar fallback; `BROMATH_SIMD_FORCE_SCALAR` forces scalar) and batch `Vec3` kernels: `batchAdd`, `batchSub`, `batchScale`, `batchMulAdd`, `batchLerp`, `batchDot`, `batchDist2`, `batchNormalize`, `batchMin`, `batchMax`, `batchTransformPoints`, `batchTransformVectors`, `batchSphereOverlap`, `batchAABBContains` |

### RNG, Hashing, Smoothing & Spatial Indexing

| Header | Contents |
|---|---|
| `rng.h` | `splitmix64`, `randFloat01`, `randSigned`, `randRange`, `randInt`, `randNormal`, `randGaussian2D`, `randInUnitDisc`, `randInUnitSphere`, `randOnUnitSphere` |
| `hash.h` | `fnv1a32`, `hashU32`, `hashU64`, `hashCombine`, `cellHash`, `positionToCell` |
| `smoother.h` | One-pole parameter smoother: `smootherReset`, `smootherTarget`, `smootherSetTime`, `smootherTick`, `smootherTickN` |
| `grid.h` | `GridFootprint2D` and 2D/3D index helpers: `gridIndex2D`, `gridIndex3D`, `gridCellOf`, `gridCellCenter`, `gridInBounds` |
| `spatial_hash.h` | `SpatialHash3D` (point and sphere indexing, radius and AABB queries) |
| `bromath.h` | Umbrella header pulling in all of the above |

## Conventions

- **Free functions**: vector, matrix, and quaternion ops are free functions (`vdot(a, b)`, `qrotate(q, v)`, `mmul(a, b)`) so POD aggregates stay trivially copyable and bindings-friendly.
- **Column-major matrices**: `Mat4` matches OpenGL, glTF, and Jolt; `Mat4::data` passes directly to `glUniformMatrix4fv` with `transpose=GL_FALSE`.
- **Quaternions**: `xyzw` layout with identity `(0, 0, 0, 1)`.
- **`Vec2` is XY**: alternative conventions (such as XZ for top-down navigation) stay local to the consuming library.
- **Radians**: all angles are radians unless explicitly named otherwise.

## Out of Scope

Geometric, scalar, and small-data math shared across multiple sibling libraries belongs here. Domain-specific runtimes intentionally live elsewhere (and may be extracted later if a second consumer materializes):

- **Tensor / NN math** — `brotensor` (unified `Tensor` type; CPU, CUDA, Metal, and Vulkan ops)
- **DSP** (biquad, FFT, polyBLEP, resampler) — `broaudio`
- **Mesh operations** (CSG, remesh, simplify, raycast acceleration) — `bromesh`
- **Procedural noise** (Simplex, FBm) — `brokernel`'s `std::noise`
- **Steering / AI** (seek/arrive/flee/pursue, intercept solver) — `brogameagent`
- **Spatial acceleration structures** (BVH) — `bromesh`

## Ecosystem Consumers & Versioning

`bromath` depends on nothing. These repos build against it directly: `bro`, `broaudio`, `bromesh`, `broflora`, `brogameagent`, `broimage`, `brolm`, `brodiffusion`, `brosoundml`, `brovisionml`, `bromux`, and `brothumb`. Others (`brokit`, through `broimage`) receive it transitively.

- **Dependency resolution & versioning**: Pre-1.0. Consumers declare `bromath` through `cmake/bro_deps.cmake` (`bro_dependency(bromath)`), which uses an existing target or sibling `../bromath` checkout when present and otherwise tracks `main`. Release tags carry a generated `cmake/bro_lock.cmake` to pin exact commits.
- **CI & coverage**: GitHub Actions builds and runs tests on Linux (GCC + Clang), Windows (MSVC), and macOS/arm64 so toolchain-specific issues are caught before hitting consumers. Coverage of `include/bromath/` is reported per run (`-DBROMATH_COVERAGE=ON` locally; GCC/Clang only), and [CodeQL](../.github/workflows/codeql.yml) analyzes the headers on every push and weekly.
