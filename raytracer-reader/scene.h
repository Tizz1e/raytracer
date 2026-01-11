#pragma once

#include "material.h"
#include "vector.h"
#include "object.h"
#include "light.h"

#include <utility>
#include <cassert>
#include <vector>
#include <unordered_map>
#include <string>
#include <fstream>
#include <filesystem>

class Scene {
public:
    Scene(std::vector<Object>&& objs, std::vector<SphereObject>&& sphere_objs,
          std::vector<Light>&& light_sources, std::unordered_map<std::string, Material>&& materials)
        : objects_(std::move(objs)),
          sphere_objects_(std::move(sphere_objs)),
          light_sources_(std::move(light_sources)),
          materials_(std::move(materials)) {
    }

    const std::vector<Object>& GetObjects() const {
        return objects_;
    }

    const std::vector<SphereObject>& GetSphereObjects() const {
        return sphere_objects_;
    }
    const std::vector<Light>& GetLights() const {
        return light_sources_;
    }
    const std::unordered_map<std::string, Material>& GetMaterials() const {
        return materials_;
    }

private:
    std::vector<Object> objects_;
    std::vector<SphereObject> sphere_objects_;
    std::vector<Light> light_sources_;
    std::unordered_map<std::string, Material> materials_;
};

namespace impl {
Vector ReadVector(std::stringstream& ss) {
    double x, y, z;
    double w = 1;
    ss >> x >> y >> z;
    ss >> w;
    return Vector(x, y, z) /= w;
}

Sphere ReadSphere(std::stringstream& ss) {
    double x, y, z, r;
    ss >> x >> y >> z >> r;
    return Sphere({x, y, z}, r);
}

Light ReadLightSource(std::stringstream& ss) {
    double x, y, z;
    double r, g, b;
    ss >> x >> y >> z >> r >> g >> b;
    return Light({x, y, z}, {r, g, b});
}
}  // namespace impl

std::unordered_map<std::string, Material> ReadMaterials(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::string line;
    std::string token;

    Material mat;
    bool first = true;

    std::unordered_map<std::string, Material> result;

    while (std::getline(file, line)) {
        std::stringstream ss(line);
        ss >> token;

        if (token[0] == '#') {
            continue;
        }

        if (token == "newmtl") {
            if (!first) {
                result[mat.name] = mat;
            }
            first = false;
            mat = Material();
            ss >> mat.name;
        } else if (token == "Ka") {
            double x, y, z;
            ss >> x >> y >> z;
            mat.ambient_color = {x, y, z};
        } else if (token == "Kd") {
            double x, y, z;
            ss >> x >> y >> z;
            mat.diffuse_color = {x, y, z};
        } else if (token == "Ks") {
            double x, y, z;
            ss >> x >> y >> z;
            mat.specular_color = {x, y, z};
        } else if (token == "Ns") {
            ss >> mat.specular_exponent;
        } else if (token == "Ni") {
            ss >> mat.refraction_index;
        } else if (token == "Ke") {
            double x, y, z;
            ss >> x >> y >> z;
            mat.intensity = {x, y, z};
        } else if (token == "al") {
            double a, b, c;
            ss >> a >> b >> c;
            mat.albedo = {a, b, c};
        }
    }
    if (!first) {
        result[mat.name] = mat;
    }
    return result;
}

Scene ReadScene(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::string line;
    std::string token;

    std::vector<Vector> points;
    std::vector<Vector> normals;
    std::vector<Object> objects;
    std::vector<SphereObject> spheres;
    std::vector<Light> light_sources;
    std::unordered_map<std::string, Material> materials;

    const Material* use_material = nullptr;

    while (std::getline(file, line)) {
        if (line.empty()) {
            continue;
        }
        std::stringstream ss(line);
        ss >> token;
        if (token[0] == '#') {
            continue;
        }
        if (token == "v") {
            points.push_back(impl::ReadVector(ss));
        } else if (token == "vn") {
            auto vn = impl::ReadVector(ss);
            // vn.Normalize();
            normals.push_back(std::move(vn));
        } else if (token == "f") {
            std::vector<size_t> point_indices;
            std::vector<size_t> normal_indices;
            std::string v_token;

            while (ss >> v_token) {
                std::stringstream vs(v_token);
                std::string index_str;
                if (std::getline(vs, index_str, '/')) {
                    int v = std::stoi(index_str);
                    if (v < 0) {
                        v = points.size() + v + 1;
                    }
                    // if (v < 1 || v > static_cast<int>(points.size())) {
                    //     throw std::runtime_error("point index out of range");
                    // }
                    point_indices.push_back(v - 1);
                }
                if (std::getline(vs, index_str, '/')) {
                }
                if (std::getline(vs, index_str, '/')) {
                    int v = std::stoi(index_str);
                    if (v < 0) {
                        v = normals.size() + v + 1;
                    }
                    // if (v < 1 || v > static_cast<int>(normals.size())) {
                    //     throw std::runtime_error("point index out of range");
                    // }
                    normal_indices.push_back(v - 1);
                }
            }

            if (point_indices.size() >= 3) {
                for (size_t i = 1; i < point_indices.size() - 1; ++i) {
                    if (normal_indices.empty()) {
                        auto p0 = points[point_indices[0]];
                        auto p1 = points[point_indices[i]];
                        auto p2 = points[point_indices[i + 1]];
                        auto norm = CrossProduct(p1 - p0, p2 - p0);
                        norm.Normalize();
                        objects.push_back(
                            Object(use_material,
                                   {points[point_indices[0]], points[point_indices[i]],
                                    points[point_indices[i + 1]]},
                                   {norm, norm, norm}));
                    } else {
                        objects.push_back(
                            Object(use_material,
                                   {points[point_indices[0]], points[point_indices[i]],
                                    points[point_indices[i + 1]]},
                                   {normals[normal_indices[0]], normals[normal_indices[i]],
                                    normals[normal_indices[i + 1]]}));
                    }
                }
            } else {
                throw std::runtime_error("Less than 3 points in the polygon");
            }

        } else if (token == "S") {
            Sphere sph = impl::ReadSphere(ss);
            spheres.push_back({use_material, sph});
        } else if (token == "P") {
            light_sources.push_back(impl::ReadLightSource(ss));
        } else if (token == "mtllib") {
            auto lib_path = path;
            std::string lib_name;
            ss >> lib_name;
            materials.merge(ReadMaterials(lib_path.replace_filename(lib_name)));
        } else if (token == "usemtl") {
            std::string material_name;
            ss >> material_name;
            use_material = &materials[material_name];
            continue;
        }
        // use_material = nullptr;
    }

    return Scene(std::move(objects), std::move(spheres), std::move(light_sources),
                 std::move(materials));
}
