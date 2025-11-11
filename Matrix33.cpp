#include "Matrix33.hpp"

// ===== Constructors =====
Matrix3x3::Matrix3x3() {
    for (auto& row : m)
        row.fill(0.0);
}

Matrix3x3::Matrix3x3(std::array<std::array<float, 3>, 3> values) : m(values) {}

// ===== Operator overloads =====

Matrix3x3 Matrix3x3::operator*(const Matrix3x3& other) const {
    Matrix3x3 result;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                result.m[i][j] += m[i][k] * other.m[k][j];
    return result;
}

Matrix3x3 Matrix3x3::operator/(const Matrix3x3& other) const {
    return (*this) * other.inverse();
}

// ===== Helper functions =====
float Matrix3x3::det() const {
    return
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
        m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

Matrix3x3 Matrix3x3::inverse() const {
    float d = det();
    if (d == 0.0)
        throw std::runtime_error("Matrix is singular and cannot be inverted!");

    Matrix3x3 inv;

    inv.m[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) / d;
    inv.m[0][1] = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]) / d;
    inv.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / d;

    inv.m[1][0] = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]) / d;
    inv.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / d;
    inv.m[1][2] = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]) / d;

    inv.m[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) / d;
    inv.m[2][1] = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]) / d;
    inv.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / d;

    return inv;
}

void Matrix3x3::print(const std::string& name) const {
    std::cout << name << " = \n";
    for (int i = 0; i < 3; ++i) {
        std::cout << "[ ";
        for (int j = 0; j < 3; ++j)
            std::cout << m[i][j] << " ";
        std::cout << "]\n";
    }
}

Matrix3x3 Matrix3x3::identity() {
    return Matrix3x3({ {
        {1, 0, 0},
        {0, 1, 0},
        {0, 0, 1}
    } });
}
