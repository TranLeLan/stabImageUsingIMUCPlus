#pragma once
// Quaternion.hpp
// C++14 - Simple Quaternion library split into header + implementation.
//
// Provides:
// - Quaternion type with common operations (norm, normalize, conjugate, inverse).
// - Construction from axis-angle and Euler angles.
// - Rotate a 3D vector.
// - Helpers: Vec3 and EulerAngles types.
// - Added: slerp interpolation and conversion to 3x3 rotation matrix.

#include <cmath>
#include <utility>
#include <ostream>
#include <array>

namespace qlib {

    struct Vec3 {
        float x{ 0 }, y{ 0 }, z{ 0 };
        Vec3() = default;
        Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
        Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
        Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
        Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
    };

    struct EulerAngles {
        float roll{ 0 };  // rotation around X
        float pitch{ 0 }; // rotation around Y
        float yaw{ 0 };   // rotation around Z
        EulerAngles() = default;
        EulerAngles(float r, float p, float y) : roll(r), pitch(p), yaw(y) {}
    };

    class Quaternion {
    public:
        float w{ 1.0 }, x{ 0.0 }, y{ 0.0 }, z{ 0.0 };

        // Constructors
        Quaternion() = default; // identity
        Quaternion(float w_, float x_, float y_, float z_);

        // Construct pure quaternion from vector
        explicit Quaternion(const Vec3& v);

        // Factory constructors
        static Quaternion fromAxisAngle(const Vec3& axis, float angleRadians);
        static Quaternion fromEuler(const EulerAngles& e); // roll, pitch, yaw

        // Norm and normalization
        float norm() const;
        float normSquared() const;
        Quaternion normalized() const;
        void normalize();

        // Conjugate and inverse
        Quaternion conjugate() const;
        Quaternion inverse() const;

        // Quaternion arithmetic
        Quaternion operator*(const Quaternion& o) const;
        Vec3 rotate(const Vec3& v) const; // rotate vector v by this quaternion (assumes this is rotation quaternion)

        // Conversion utilities
        EulerAngles toEuler() const;
        std::pair<Vec3, float> toAxisAngle() const; // (axis, angle in radians)

        // New: spherical linear interpolation between two quaternions
        // t in [0,1]. Returns a normalized quaternion.
        static Quaternion slerp(const Quaternion& a, const Quaternion& b, float t);

        // New: convert this quaternion to a 3x3 rotation matrix (row-major)
        // Returns std::array<std::array<float,3>,3>
        std::array<std::array<float, 3>, 3> toRotationMatrix() const;

        // Comparison
        bool operator==(const Quaternion& o) const;
        bool operator!=(const Quaternion& o) const;

        // Stream output
        friend std::ostream& operator<<(std::ostream& os, const Quaternion& q);
    };

} // namespace qlib