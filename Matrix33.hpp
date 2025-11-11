#ifndef MATRIX3X3_HPP
#define MATRIX3X3_HPP

#include <iostream>
#include <array>
#include <stdexcept>

class Matrix3x3 {
public:
    std::array<std::array<float, 3>, 3> m; // ma trận 3x3

public:
    // ===== Constructors =====
    Matrix3x3(); // mặc định = ma trận 0
    Matrix3x3(std::array<std::array<float, 3>, 3> values);

    // ===== Operator overloads =====
    Matrix3x3 operator*(const Matrix3x3& other) const;  // nhân ma trận
    Matrix3x3 operator/(const Matrix3x3& other) const;  // chia ma trận (A * inv(B))

    // ===== Helper functions =====
    float det() const;                   // định thức
    Matrix3x3 inverse() const;            // nghịch đảo
    void print(const std::string& name = "Matrix") const; // in ma trận

    // ===== Static functions =====
    static Matrix3x3 identity();          // ma trận đơn vị
};

#endif // MATRIX3X3_HPP
