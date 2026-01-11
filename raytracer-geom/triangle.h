#pragma once

#include "vector.h"

#include <cstddef>

class Triangle {
public:
    Triangle(const Vector& a, const Vector& b, const Vector& c) : points_{a, b, c} {
    }

    const Vector& operator[](size_t ind) const {
        return points_[ind];
    }
    double Area() const {
        auto v1 = points_[1] - points_[0];
        auto v2 = points_[2] - points_[0];
        return Length(CrossProduct(v1, v2)) / 2.0l;
    }

private:
    std::array<Vector, 3> points_;
};
