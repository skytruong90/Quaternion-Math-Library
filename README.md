# Quaternion Math Library

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white) ![Header Only](https://img.shields.io/badge/Library-Header--Only-00C8FF) ![CI](https://img.shields.io/badge/CI-GitHub%20Actions-2088FF?logo=githubactions&logoColor=white)

A dependency-free C++17 quaternion library for **aerospace attitude representation and rotation math**. It provides quaternion algebra, vector rotation, Euler-angle and direction-cosine-matrix conversions, angular-rate propagation, and SLERP interpolation with regression tests.

> Public educational math library. It is suitable for simulation and learning, not certified flight software.

<p align="center"><img src="assets/quaternion-preview.svg" width="900" alt="Quaternion rotation visualization"></p>

## Capabilities

- Hamilton quaternion multiplication
- norm, normalization, conjugate, and inverse
- axis-angle construction
- roll/pitch/yaw conversion using a documented Z-Y-X convention
- 3×3 direction cosine matrix conversion
- 3-D vector rotation
- quaternion kinematic propagation from body angular rate
- shortest-path spherical linear interpolation (SLERP)
- tolerance-based equality helpers
- CTest regression suite and GitHub Actions CI

## Coordinate convention

The library uses right-handed Cartesian vectors and a Z-Y-X yaw-pitch-roll sequence for Euler conversions. `rotate(v)` applies the active rotation represented by the quaternion to vector `v`.

## Architecture

```mermaid
flowchart LR
    E[Euler angles] --> Q[Quaternion]
    A[Axis / angle] --> Q
    Q --> R[Vector rotation]
    Q --> M[3×3 DCM]
    W[Angular rate] --> P[Attitude propagation]
    Q --> P
    Q --> S[SLERP]
```

## Build and test

```bash
git clone https://github.com/skytruong90/Quaternion-Math-Library.git
cd Quaternion-Math-Library
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Run the attitude propagation example:

```bash
./build/attitude_example --duration 12 --output artifacts/attitude.csv
```

Windows Visual Studio generator:

```powershell
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
.\build\Release\attitude_example.exe --duration 12 --output artifacts\attitude.csv
```

## Library usage

```cpp
#include "quat/quaternion.hpp"

using quat::Quaternion;
using quat::Vec3;

Quaternion q = Quaternion::from_euler(0.1, 0.2, -0.3);
Vec3 body_x{1.0, 0.0, 0.0};
Vec3 inertial_x = q.rotate(body_x);

q = q.propagated({0.02, -0.01, 0.05}, 0.01);
auto euler = q.to_euler();
```

## Numerical safeguards

- normalization rejects near-zero quaternions
- inverse divides by norm squared and rejects singular input
- Euler pitch conversion clamps the asin argument
- SLERP flips the second quaternion when needed to use the shortest arc
- near-collinear SLERP falls back to normalized linear interpolation
- propagation renormalizes after every integration step

## Tests

The test executable verifies identity behavior, multiplication, inverse, 90° vector rotation, Euler round trips, orthonormal DCM rows, SLERP endpoints/midpoint, and norm preservation during rate propagation.

## What I learned / demonstrated

- why unit quaternions avoid Euler-angle singularities for attitude propagation
- how quaternion multiplication composes rotations without repeatedly evaluating trigonometric matrices
- why normalization and shortest-path handling matter numerically
- how Euler conventions must be explicit to avoid silent frame/sign mistakes
- how a small header-only C++ math library can still be strongly regression tested

## Limitations

This library intentionally avoids expression templates, SIMD, automatic differentiation, and generic scalar types. It also does not define aerospace frame transformations such as ECEF/NED; those belong in a separate coordinate-systems layer.

## License

MIT.