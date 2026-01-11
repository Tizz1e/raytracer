#pragma once

#include "options/camera_options.h"
#include "options/render_options.h"
#include "image.h"
#include "scene.h"
#include "geometry.h"

#include <filesystem>
#include <vector>

std::optional<std::tuple<Intersection, const Material*, bool>> GetIntersection(const Scene& scene,
                                                                               const Ray& ray) {
    std::optional<Intersection> inter;
    const Material* material = nullptr;
    bool is_sphere = false;

    for (const auto& obj : scene.GetObjects()) {
        auto intersection = GetIntersection(ray, obj.polygon);
        if (intersection) {
            if (!inter || inter->GetDistance() > intersection->GetDistance()) {
                Vector coefs = GetBarycentricCoords(obj.polygon, intersection->GetPosition());
                Vector normal = coefs[0] * *obj.GetNormal(0) + coefs[1] * *obj.GetNormal(1) +
                                coefs[2] * *obj.GetNormal(2);
                normal.Normalize();
                if (DotProduct(normal, ray.GetDirection()) > 0) {
                    normal = -normal;
                }

                inter =
                    Intersection(intersection->GetPosition(), normal, intersection->GetDistance());
                material = obj.material;
            }
        }
    }

    for (const auto& sphere : scene.GetSphereObjects()) {
        auto intersection = GetIntersection(ray, sphere.sphere);
        if (intersection) {
            if (!inter || inter->GetDistance() > intersection->GetDistance()) {
                inter = intersection;
                material = sphere.material;
                is_sphere = true;
            }
        }
    }

    if (inter) {
        return std::tuple(*inter, material, is_sphere);
    }
    return std::nullopt;
}

Vector GetColor(const Scene& scene, const Ray& ray, RenderMode mode, int depth,
                bool inside = false) {
    constexpr double kOffset = 1e-4;

    auto im = GetIntersection(scene, ray);
    if (!im) {
        return mode == RenderMode::kDepth ? Vector(1, 1, 1) : Vector(0, 0, 0);
    }

    auto [intersection, material, is_sphere] = *im;

    if (mode == RenderMode::kDepth) {
        return {intersection.GetDistance(), intersection.GetDistance(), intersection.GetDistance()};
    }

    if (mode == RenderMode::kNormal) {
        return intersection.GetNormal();
    }

    Vector color = {0, 0, 0};
    Vector d = {0, 0, 0};
    Vector s = {0, 0, 0};

    for (const auto& light : scene.GetLights()) {
        Vector to_light_dir = light.position - intersection.GetPosition();
        double light_distance = Length(to_light_dir);
        to_light_dir.Normalize();
        if (auto shadow_im = GetIntersection(
                scene, Ray(intersection.GetPosition() + kOffset * to_light_dir, to_light_dir))) {
            const auto& [tmp1, tmp2, tmp3] = *shadow_im;
            if (tmp1.GetDistance() < light_distance) {
                continue;
            }
        }
        {
            double scale = std::max(0.0, DotProduct(intersection.GetNormal(), to_light_dir));
            d += light.intensity * scale;
        }
        {
            Vector reflected_light_dir = Reflect(-to_light_dir, intersection.GetNormal());
            double scale = std::max(0.0, DotProduct(-ray.GetDirection(), reflected_light_dir));
            s += light.intensity * std::pow(scale, material->specular_exponent);
        }
    }

    for (size_t i = 0; i < 3; ++i) {
        color[i] = material->albedo[0] *
                       (material->diffuse_color[i] * d[i] + material->specular_color[i] * s[i]) +
                   material->ambient_color[i] + material->intensity[i];
    }

    if (material->albedo[1] != 0 && !inside && depth > 0) {
        Vector reflected_dir = Reflect(ray.GetDirection(), intersection.GetNormal());
        reflected_dir.Normalize();
        Ray reflected_ray(intersection.GetPosition() + kOffset * reflected_dir, reflected_dir);

        Vector reflected_color = GetColor(scene, reflected_ray, mode, depth - 1, inside);
        color += material->albedo[1] * reflected_color;
    }

    if ((inside || material->albedo[2] != 0) && depth > 0) {
        double albedo_coef = inside ? 1 : material->albedo[2];
        if (std::optional<Vector> refracted_dir =
                Refract(ray.GetDirection(), intersection.GetNormal(),
                        !inside ? 1 / material->refraction_index : material->refraction_index)) {
            refracted_dir->Normalize();
            Ray refracted_ray(intersection.GetPosition() + kOffset * *refracted_dir,
                              *refracted_dir);

            Vector refracted_color =
                GetColor(scene, refracted_ray, mode, depth - 1, is_sphere ? !inside : inside);
            color += albedo_coef * refracted_color;
        }
    }

    return color;
}

std::array<std::array<double, 4>, 4> LookAt(const CameraOptions& camera_options) {
    const Vector& from = camera_options.look_from;
    const Vector& to = camera_options.look_to;

    Vector forward = from - to;
    forward.Normalize();

    Vector up = {0, 1, 0};
    up.Normalize();
    if (double product = DotProduct(up, forward); std::fabs(product) > 0.9999) {
        up = product > 0. ? Vector(0, 0, -1) : Vector(0, 0, 1);
    }

    Vector right = CrossProduct(up, forward);
    right.Normalize();

    up = CrossProduct(forward, right);
    up.Normalize();

    std::array<std::array<double, 4>, 4> matrix{
        {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};

    matrix[0][0] = right[0];
    matrix[0][1] = right[1];
    matrix[0][2] = right[2];

    matrix[1][0] = up[0];
    matrix[1][1] = up[1];
    matrix[1][2] = up[2];

    matrix[2][0] = forward[0];
    matrix[2][1] = forward[1];
    matrix[2][2] = forward[2];

    matrix[3][0] = from[0];
    matrix[3][1] = from[1];
    matrix[3][2] = from[2];

    return matrix;
}

Vector CameraToWorldTransformation(const std::array<std::array<double, 4>, 4>& matrix,
                                   const Vector& camera_coords) {
    Vector world_coords{0, 0, 0};
    for (int i = 0; i < 3; ++i) {
        world_coords[i] = camera_coords[0] * matrix[0][i] + camera_coords[1] * matrix[1][i] +
                          camera_coords[2] * matrix[2][i] + matrix[3][i];
    }
    return world_coords;
}

std::vector<std::vector<Ray>> GetCameraRays(const CameraOptions& camera_options) {
    std::vector<std::vector<Ray>> camera_rays;

    auto camera_to_world = LookAt(camera_options);

    for (int row = 0; row < camera_options.screen_height; ++row) {
        std::vector<Ray> row_rays;
        for (int col = 0; col < camera_options.screen_width; ++col) {
            double x = (col + 0.5) / camera_options.screen_width;
            double y = (row + 0.5) / camera_options.screen_height;

            x = 2 * x - 1;
            y = 1 - 2 * y;

            double width_scale =
                static_cast<double>(camera_options.screen_width) / camera_options.screen_height;
            x *= width_scale;

            double fov_scale = tan(camera_options.fov / 2);
            y *= fov_scale;
            x *= fov_scale;
            // got (x, y, -1) coords of pixel in camera-space, need to transform in world-space
            // coords

            Vector camera_coords{x, y, -1};
            Vector world_coords = CameraToWorldTransformation(camera_to_world, camera_coords);
            row_rays.push_back(
                Ray(camera_options.look_from, world_coords - camera_options.look_from));
        }
        camera_rays.push_back(row_rays);
    }

    return camera_rays;
}

Image Render(const std::filesystem::path& path, const CameraOptions& camera_options,
             const RenderOptions& render_options) {
    std::vector camera_rays = GetCameraRays(camera_options);
    Scene scene = ReadScene(path);
    std::vector<std::vector<Vector>> pixel_colors;

    for (int i = 0; i < camera_options.screen_height; ++i) {
        std::vector<Vector> row_colors;
        for (int j = 0; j < camera_options.screen_width; ++j) {
            row_colors.push_back(
                GetColor(scene, camera_rays[i][j], render_options.mode, render_options.depth));
        }
        pixel_colors.push_back(std::move(row_colors));
    }

    if (render_options.mode == RenderMode::kDepth) {
        double max_color_component_value = 0;
        for (const auto& row_color : pixel_colors) {
            for (const auto& pixel : row_color) {
                if (pixel != Vector(1, 1, 1)) {
                    max_color_component_value =
                        std::max({max_color_component_value, pixel[0], pixel[1], pixel[2]});
                }
            }
        }

        for (auto& row_color : pixel_colors) {
            for (auto& pixel : row_color) {
                if (pixel != Vector(1, 1, 1)) {
                    pixel /= max_color_component_value;
                }
            }
        }
    } else if (render_options.mode == RenderMode::kNormal) {
        Vector const_addition(0.5, 0.5, 0.5);
        for (auto& row_color : pixel_colors) {
            for (auto& pixel : row_color) {
                if (pixel != Vector(0, 0, 0)) {
                    pixel = pixel / 2 + const_addition;
                }
            }
        }
    } else {
        double max_color_component_value = 0;
        for (const auto& row_color : pixel_colors) {
            for (const auto& pixel : row_color) {
                max_color_component_value =
                    std::max({max_color_component_value, pixel[0], pixel[1], pixel[2]});
            }
        }

        for (auto& row_color : pixel_colors) {
            for (auto& pixel : row_color) {
                for (int i = 0; i < 3; ++i) {
                    pixel[i] = pixel[i] * (1 + pixel[i] / std::pow(max_color_component_value, 2)) /
                               (1 + pixel[i]);
                    pixel[i] = std::pow(pixel[i], 1. / 2.2);
                }
            }
        }
    }

    Image raytraced_image(camera_options.screen_width, camera_options.screen_height);

    for (int i = 0; i < camera_options.screen_height; ++i) {
        for (int j = 0; j < camera_options.screen_width; ++j) {
            int r = std::isnan(pixel_colors[i][j][0]) ? 0 : std::round(255 * pixel_colors[i][j][0]);
            int g = std::isnan(pixel_colors[i][j][1]) ? 0 : std::round(255 * pixel_colors[i][j][1]);
            int b = std::isnan(pixel_colors[i][j][2]) ? 0 : std::round(255 * pixel_colors[i][j][2]);
            raytraced_image.SetPixel({r, g, b}, i, j);
        }
    }

    return raytraced_image;
}
