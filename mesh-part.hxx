#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace FileBoxMesh {
struct Part {
    std::vector<float> positions, normals;
    std::vector<uint32_t> indices;

    std::size_t byteSize() const {
        return (positions.size() + normals.size()) * sizeof(float) + indices.size() * sizeof(uint32_t);
    }

    // 法线和位置必须逐顶点对应。不能只跳过坏向量，余下向量会与顶点错位。
    void addNormal(float x, float y, float z) {
        if (!validNormals) return;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
            validNormals = false;
            normals.clear();
            return;
        }
        normals.insert(normals.end(), {x, y, z});
    }

    void finishNormals() {
        if (!validNormals || normals.size() != positions.size()) normals.clear();
    }

private:
    bool validNormals = true;
};
} // namespace FileBoxMesh
