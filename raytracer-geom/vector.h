#pragma once

#include <array>
#include <cstddef>
#include <cmath>
#include <iostream>

class Vector;

double Length(const Vector&);

class Vector {
public:
    Vector() : data_{0, 0, 0} {
    }
    Vector(double x, double y, double z) : data_{x, y, z} {
    }

    double& operator[](size_t ind) {
        return data_[ind];
    }
    double operator[](size_t ind) const {
        return data_[ind];
    }

    void Normalize() {
        double normalize_coef = Length(*this);
        data_[0] /= normalize_coef;
        data_[1] /= normalize_coef;
        data_[2] /= normalize_coef;
    }

    Vector& operator+=(const Vector& other) {
        data_[0] += other[0];
        data_[1] += other[1];
        data_[2] += other[2];
        return *this;
    }

    Vector& operator-=(const Vector& other) {
        data_[0] -= other[0];
        data_[1] -= other[1];
        data_[2] -= other[2];
        return *this;
    }

    Vector& operator*=(double scale) {
        data_[0] *= scale;
        data_[1] *= scale;
        data_[2] *= scale;
        return *this;
    }

    Vector& operator/=(double scale) {
        return *this *= (1 / scale);
    }

    Vector operator-() const {
        return Vector(*this) *= -1;
    }

    Vector operator+(const Vector& other) const {
        Vector tmp(*this);
        return tmp += other;
    }

    Vector operator-(const Vector& other) const {
        Vector tmp(*this);
        return tmp -= other;
    }

    bool operator==(const Vector& other) const {
        return data_[0] == other[0] && data_[1] == other[1] && data_[2] == other[2];
    }

private:
    std::array<double, 3> data_;
};

Vector operator*(const Vector& vec, double scale) {
    return Vector(vec) *= scale;
}

Vector operator*(double scale, const Vector& vec) {
    return Vector(vec) *= scale;
}

Vector operator/(const Vector& vec, double scale) {
    return Vector(vec) /= scale;
}

Vector operator/(double scale, const Vector& vec) {
    return Vector(vec) /= scale;
}

double DotProduct(const Vector& a, const Vector& b) {
    double res = 0;
    for (size_t i = 0; i < 3; ++i) {
        res += a[i] * b[i];
    }
    return res;
}
Vector CrossProduct(const Vector& a, const Vector& b) {
    return Vector(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]);
}

double Length(const Vector& v) {
    return sqrtl(DotProduct(v, v));
}

std::ostream& operator<<(std::ostream& out, const Vector& v) {
    out << '(' << v[0] << " " << v[1] << " " << v[2] << ')';
    return out;
}
