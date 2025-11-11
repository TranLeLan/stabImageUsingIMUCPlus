// Quaternion.cpp
// Implementation of qlib::Quaternion

#include "Quaternion.hpp"
#include <cmath>
#include <utility>
#include <iomanip>
#include <array>

namespace qlib {

    // Constructors
    Quaternion::Quaternion(float w_, float x_, float y_, float z_)
        : w(w_), x(x_), y(y_), z(z_) {
    }

    Quaternion::Quaternion(const Vec3& v) : w(0.0), x(v.x), y(v.y), z(v.z) {}

    // Factory: axis must be non-zero (not enforced here); angle in radians
    Quaternion Quaternion::fromAxisAngle(const Vec3& axis, float angleRadians) {
        float half = 0.5 * angleRadians;
        float s = std::sin(half);
        float c = std::cos(half);
        // Normalize axis
        float ax = axis.x, ay = axis.y, az = axis.z;
        float mag = std::sqrt(ax * ax + ay * ay + az * az);
        if (mag == 0.0) {
            return Quaternion(1.0, 0.0, 0.0, 0.0); // identity fall-back
        }
        ax /= mag; ay /= mag; az /= mag;
        return Quaternion(c, ax * s, ay * s, az * s);
    }

    // Euler to quaternion: roll (X), pitch (Y), yaw (Z)
    Quaternion Quaternion::fromEuler(const EulerAngles& e) {
        float cz = std::cos(0.5 * e.roll);
        float sz = std::sin(0.5 * e.roll);
        float cx = std::cos(0.5 * e.pitch);
        float sx = std::sin(0.5 * e.pitch);
        float cy = std::cos(0.5 * e.yaw);
        float sy = std::sin(0.5 * e.yaw);

        float w_ = cz * cx * cy + sz * sx * sy;
        float x_ = cz * sx * cy - sz * cx * sy;
        float y_ = cz * cx * sy + sz * sx * cy;
        float z_ = -sz * cx * cy + cz * sx * sy;
        return Quaternion(w_, x_, y_, z_);
    }

    // Norms
    float Quaternion::normSquared() const {
        return w * w + x * x + y * y + z * z;
    }

    float Quaternion::norm() const {
        return std::sqrt(normSquared());
    }

    Quaternion Quaternion::normalized() const {
        float n = norm();
        if (n == 0.0) return Quaternion(1.0, 0.0, 0.0, 0.0);
        return Quaternion(w / n, x / n, y / n, z / n);
    }

    void Quaternion::normalize() {
        float n = norm();
        if (n == 0.0) {
            w = 1.0; x = y = z = 0.0;
            return;
        }
        w /= n; x /= n; y /= n; z /= n;
    }

    // Conjugate and inverse
    Quaternion Quaternion::conjugate() const {
        return Quaternion(w, -x, -y, -z);
    }

    Quaternion Quaternion::inverse() const {
        float nsq = normSquared();
        if (nsq == 0.00000000) return Quaternion(1.0, 0.0, 0.0, 0.0);
        Quaternion conj = conjugate();
        return Quaternion(conj.w / nsq, conj.x / nsq, conj.y / nsq, conj.z / nsq);
    }

    // Multiplication (Hamilton product)
    Quaternion Quaternion::operator*(const Quaternion& o) const {
        return Quaternion(
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w
        );
    }

    // Rotate vector v by this quaternion: v' = q * (0,v) * q^-1
    Vec3 Quaternion::rotate(const Vec3& v) const {
        // Assume quaternion is normalized. If not, use normalized copy.
        Quaternion q = this->normalized();
        Quaternion p(0.0, v.x, v.y, v.z);
        Quaternion res = q * p * q.inverse();
        return Vec3(res.x, res.y, res.z);
    }

    // Quaternion to Euler (roll, pitch, yaw)
    EulerAngles Quaternion::toEuler() const {
        // Source: standard conversion for Tait-Bryan angles (X-Y-Z / roll-pitch-yaw)
        float ysqr = y * y;

        // roll (x-axis rotation)
        float t0 = +2.0 * (w * x + y * z);
        float t1 = +1.0 - 2.0 * (x * x + ysqr);
        float roll = std::atan2(t0, t1);

        // pitch (y-axis rotation)
        float t2 = +2.0 * (w * y - z * x);
        t2 = (t2 > 1.0) ? 1.0 : t2;
        t2 = (t2 < -1.0) ? -1.0 : t2;
        float pitch = std::asin(t2);

        // yaw (z-axis rotation)
        float t3 = +2.0 * (w * z + x * y);
        float t4 = +1.0 - 2.0 * (ysqr + z * z);
        float yaw = std::atan2(t3, t4);

        return EulerAngles(roll, pitch, yaw);
    }

    // Quaternion to axis-angle
    std::pair<Vec3, float> Quaternion::toAxisAngle() const {
        Quaternion q = normalized();
        float angle = 2.0 * std::acos(q.w);
        float s = std::sqrt(1.0 - q.w * q.w);
        if (s < 1e-12) { // angle ~0, axis can be arbitrary
            return std::make_pair(Vec3(1.0, 0.0, 0.0), 0.0);
        }
        else {
            return std::make_pair(Vec3(q.x / s, q.y / s, q.z / s), angle);
        }
    }

    // New: Spherical linear interpolation (slerp)
    Quaternion Quaternion::slerp(const Quaternion& qa, const Quaternion& qb, float t) {
        // Clamp t
        if (t <= 0.0) return qa;
        if (t >= 1.0) return qb;

        // Compute the cosine of the angle between the two quaternions.
        float dot = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;

        // If the dot product is negative, slerp won't take the shorter path.
        // Fix by reversing one quaternion.
        Quaternion qb_copy = qb;
        if (dot < 0.0) {
            dot = -dot;
            qb_copy.w = -qb_copy.w;
            qb_copy.x = -qb_copy.x;
            qb_copy.y = -qb_copy.y;
            qb_copy.z = -qb_copy.z;
        }

        const float DOT_THRESHOLD = 0.9995;
        if (dot > DOT_THRESHOLD) {
            // Very close => use linear interpolation and normalize
            Quaternion result(
                qa.w + t * (qb_copy.w - qa.w),
                qa.x + t * (qb_copy.x - qa.x),
                qa.y + t * (qb_copy.y - qa.y),
                qa.z + t * (qb_copy.z - qa.z)
            );
            return result.normalized();
        }

        // theta_0 = angle between input quaternions
        float theta_0 = std::acos(dot);
        float theta = theta_0 * t;
        float sin_theta = std::sin(theta);
        float sin_theta_0 = std::sin(theta_0);

        float s0 = std::cos(theta) - dot * sin_theta / sin_theta_0;
        float s1 = sin_theta / sin_theta_0;

        return Quaternion(
            s0 * qa.w + s1 * qb_copy.w,
            s0 * qa.x + s1 * qb_copy.x,
            s0 * qa.y + s1 * qb_copy.y,
            s0 * qa.z + s1 * qb_copy.z
        );
    }

    // New: convert quaternion to 3x3 rotation matrix (row-major)
    //std::array<std::array<float, 3>, 3> Quaternion::toRotationMatrix() const {
    //    Quaternion q = this->normalized();
    //    float ww = q.w * q.w;
    //    float xx = q.x * q.x;
    //    float yy = q.y * q.y;
    //    float zz = q.z * q.z;

    //    float wx = q.w * q.x;
    //    float wy = q.w * q.y;
    //    float wz = q.w * q.z;
    //    float xy = q.x * q.y;
    //    float xz = q.x * q.z;
    //    float yz = q.y * q.z;

    //    std::array<std::array<float, 3>, 3> m;

    //    m[0][0] = 1.0 - 2.0 * (yy + zz);
    //    m[0][1] = 2.0 * (xy - wz);
    //    m[0][2] = 2.0 * (xz + wy);

    //    m[1][0] = 2.0 * (xy + wz);
    //    m[1][1] = 1.0 - 2.0 * (xx + zz);
    //    m[1][2] = 2.0 * (yz - wx);

    //    m[2][0] = 2.0 * (xz - wy);
    //    m[2][1] = 2.0 * (yz + wx);
    //    m[2][2] = 1.0 - 2.0 * (xx + yy);

    //    return m;
    //}
    std::array<std::array<float, 3>, 3> Quaternion::toRotationMatrix() const {
        Quaternion q = this->normalized();
        float q1 = q.x;
        float q2 = q.y;
        float q3 = q.z;
        float q4 = q.w; // ph?n th?c ? cu?i, nh? MATLAB

        std::array<std::array<float, 3>, 3> C;

        C[0][0] = q4 * q4 + q1 * q1 - q2 * q2 - q3 * q3;
        C[0][1] = 2 * (q1 * q2 + q3 * q4);
        C[0][2] = 2 * (q1 * q3 - q2 * q4);

        C[1][0] = 2 * (q1 * q2 - q3 * q4);
        C[1][1] = q4 * q4 - q1 * q1 + q2 * q2 - q3 * q3;
        C[1][2] = 2 * (q2 * q3 + q1 * q4);

        C[2][0] = 2 * (q1 * q3 + q2 * q4);
        C[2][1] = 2 * (q2 * q3 - q1 * q4);
        C[2][2] = q4 * q4 - q1 * q1 - q2 * q2 + q3 * q3;

        return C;

    }


    // Comparison
    bool Quaternion::operator==(const Quaternion& o) const {
        return w == o.w && x == o.x && y == o.y && z == o.z;
    }

    bool Quaternion::operator!=(const Quaternion& o) const {
        return !(*this == o);
    }

    // Stream output
    std::ostream& operator<<(std::ostream& os, const Quaternion& q) {
        os << std::fixed << std::setprecision(6);
        os << "Quaternion(w=" << q.w << ", x=" << q.x << ", y=" << q.y << ", z=" << q.z << ")";
        return os;
    }

} // namespace qlib