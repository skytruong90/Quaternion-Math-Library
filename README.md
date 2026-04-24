# Quaternion-Math-Library

[![Language](https://img.shields.io/badge/C++17-%2300599C?style=flat-square&logo=c%2B%2B&logoColor=white)](https://github.com/skytruong90/Quaternion-Math-Library)
[![Domain](https://img.shields.io/badge/Domain-Flight_Dynamics-red?style=flat-square)](https://github.com/skytruong90/Quaternion-Math-Library)
[![Type](https://img.shields.io/badge/Type-Math_Library-00C8FF?style=flat-square)](https://github.com/skytruong90/Quaternion-Math-Library)
[![Status](https://img.shields.io/badge/Status-Active-00FF88?style=flat-square)](https://github.com/skytruong90/Quaternion-Math-Library)

## Project Overview

A C++17 quaternion mathematics library for attitude representation and rotation in 6DOF flight dynamics simulations. Eliminates gimbal lock inherent in Euler angle representations — providing numerically stable attitude propagation for missile, spacecraft, and hypersonic vehicle simulations.

---

## Project Structure

```bash
Quaternion-Math-Library/
├── include/
│   ├── Quaternion.hpp
│   ├── RotationMatrix.hpp
│   └── EulerAngles.hpp
├── src/
│   ├── Quaternion.cpp
│   ├── RotationMatrix.cpp
│   └── EulerAngles.cpp
├── tests/
│   ├── test_quaternion.cpp
│   └── test_rotations.cpp
├── examples/
│   └── attitude_propagation.cpp
├── CMakeLists.txt
└── README.md
```

---

## Features

- **Full Quaternion Algebra** — Multiplication, conjugate, inverse, normalization, and SLERP interpolation.
- **Rotation Conversions** — Bidirectional conversion between quaternions, rotation matrices, and Euler angles.
- **Attitude Propagation** — Quaternion kinematics for integrating angular velocity into attitude.
- **Gimbal Lock Free** — Numerically stable for all orientations including singular Euler configurations.
- **Unit Tested** — Validates orthogonality, identity, and round-trip conversion accuracy.

---

## Core Implementation

```cpp
// Quaternion.hpp
class Quaternion {
public:
    double w, x, y, z;

    Quaternion(double w=1, double x=0, double y=0, double z=0);

    // Quaternion multiplication (rotation composition)
    Quaternion operator*(const Quaternion& q) const;

    // Conjugate (inverse for unit quaternions)
    Quaternion conjugate() const;

    // Normalize to unit quaternion
    Quaternion normalize() const;

    // Rotate a 3D vector
    Vector3D rotate(const Vector3D& v) const;

    // Attitude propagation: q_dot = 0.5 * q * omega
    Quaternion propagate(const Vector3D& angularVel, double dt) const;

    // Conversions
    static Quaternion fromEuler(double roll, double pitch, double yaw);
    static Quaternion fromRotationMatrix(const Matrix3x3& R);
    Vector3D          toEulerAngles() const;
    Matrix3x3         toRotationMatrix() const;

    // SLERP interpolation
    static Quaternion slerp(const Quaternion& q1, const Quaternion& q2, double t);
};
```

### Attitude Propagation Example

```cpp
// Integrate quaternion from angular velocity (gyro measurements)
Quaternion q = Quaternion::fromEuler(0, M_PI/4, 0); // 45° pitch

Vector3D angularVel(0.1, 0.05, 0.0); // rad/s (roll, pitch, yaw rates)

for (double t = 0; t < simTime; t += dt) {
    q = q.propagate(angularVel, dt).normalize();
    Vector3D euler = q.toEulerAngles();
    std::cout << "Roll: " << euler.x << " Pitch: " << euler.y << " Yaw: " << euler.z << "\n";
}
```

---

## Why Quaternions Over Euler Angles?

| Property | Euler Angles | Quaternions |
|----------|-------------|-------------|
| Gimbal Lock | ❌ Singular at 90° pitch | ✅ Never singular |
| Memory | 3 doubles | 4 doubles |
| Composition | Complex trig | Single multiplication |
| Numerical Stability | Degrades near singularity | Always stable |
| Interpolation | Non-smooth | SLERP — smooth |
| Defense M&S Use | Legacy systems | Modern standard |

---

## Getting Started

```bash
git clone https://github.com/skytruong90/Quaternion-Math-Library.git
cd Quaternion-Math-Library
mkdir build && cd build
cmake ..
make -j4
./tests/test_quaternion
./examples/attitude_propagation
```

---

<div align="center">

[![View Repository](https://img.shields.io/badge/View_Repository-%E2%86%97-00C8FF?style=for-the-badge&labelColor=050A0F)](https://github.com/skytruong90/Quaternion-Math-Library)

</div>
