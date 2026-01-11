#pragma once

#include "vector.h"
#include "sphere.h"
#include "intersection.h"
#include "triangle.h"
#include "ray.h"

#include <iostream>
#include <optional>
#include <type_traits>

std::optional<Intersection> GetIntersection(const Ray& ray, const Sphere& sphere) {
    const Vector& o = ray.GetOrigin();
    const Vector& d = ray.GetDirection();
    const Vector& center = sphere.GetCenter();

    double a = 1;
    double b = (2 * DotProduct(o, d) - 2 * DotProduct(d, center));
    double c = DotProduct(o, o) + DotProduct(center, center) - 2 * DotProduct(o, center) -
               sphere.GetRadius() * sphere.GetRadius();

    std::optional<long double> lambda;

    if (a == 0) {
        if (b == 0) {
            if (c == 0) {
                lambda = 0;
            }
        } else {
            lambda = -c / b;
        }
    } else {
        double d = b * b - 4 * a * c;
        if (d > 0) {
            long double x1 = (-b - sqrtl(d)) / (2.0l * a);
            long double x2 = (-b + sqrtl(d)) / (2.0l * a);
            if (x1 >= 0 && x2 >= 0) {
                lambda = std::min(x1, x2);
            } else if (x1 >= 0) {
                lambda = x1;
            } else if (x2 >= 0) {
                lambda = x2;
            }
        } else if (d == 0) {
            double x = (-b) / (2 * a);
            if (x >= 0) {
                lambda = x;
            }
        }
    }

    if (!lambda) {
        return std::nullopt;
    }

    Vector position = o + *lambda * d;
    Vector normal = position - sphere.GetCenter();
    normal.Normalize();
    if (DotProduct(normal, ray.GetDirection()) > 0) {
        normal *= -1;
    }
    return Intersection(position, normal, *lambda);
}
std::optional<Intersection> GetIntersection(const Ray& ray, const Triangle& triangle) {
    constexpr double kEpsilon = 0.000000001l;

    Vector edge1 = triangle[1] - triangle[0];
    Vector edge2 = triangle[2] - triangle[0];
    Vector ray_cross_e2 = CrossProduct(ray.GetDirection(), edge2);
    double det = DotProduct(edge1, ray_cross_e2);

    if (det > -kEpsilon && det < kEpsilon) {
        return std::nullopt;  // This ray is parallel to this triangle.
    }

    double inv_det = 1.0 / det;
    Vector s = ray.GetOrigin() - triangle[0];
    double u = inv_det * DotProduct(s, ray_cross_e2);

    if ((u < 0 && std::fabs(u) > kEpsilon) || (u > 1 && std::fabs(u - 1) > kEpsilon)) {
        return std::nullopt;
    }

    Vector s_cross_e1 = CrossProduct(s, edge1);
    double v = inv_det * DotProduct(ray.GetDirection(), s_cross_e1);

    if ((v < 0 && std::fabs(v) > kEpsilon) || (u + v > 1 && std::fabs(u + v - 1) > kEpsilon)) {
        return std::nullopt;
    }

    // At this stage we can compute t to find out where the intersection point is on the line.
    double t = DotProduct(edge2, s_cross_e1) * inv_det;

    if (t > kEpsilon)  // ray intersection
    {
        auto position = Vector(ray.GetOrigin() + ray.GetDirection() * t);
        auto normal = CrossProduct(edge1, edge2);
        normal.Normalize();
        if (DotProduct(normal, ray.GetDirection()) > 0) {
            normal *= -1;
        }
        return Intersection(position, normal, t);
    } else {
        return std::nullopt;
    }  // This means that there is a line intersection but not a ray intersection.
}

Vector Reflect(const Vector& ray, const Vector& normal) {
    return ray - 2 * DotProduct(ray, normal) * normal;
}

std::optional<Vector> Refract(const Vector& ray, const Vector& normal, double eta) {
    double k = 1.0l - eta * eta * (1.0l - DotProduct(normal, ray) * DotProduct(normal, ray));
    if (k < 0) {
        return std::nullopt;
    }
    return eta * ray - (eta * DotProduct(normal, ray) + std::sqrtl(k)) * normal;
}

Vector GetBarycentricCoords(const Triangle& triangle, const Vector& point) {
    double ar = triangle.Area();
    return Vector(Triangle(point, triangle[1], triangle[2]).Area() / ar,
                  Triangle(triangle[0], point, triangle[2]).Area() / ar,
                  Triangle(triangle[0], triangle[1], point).Area() / ar);
}
