#pragma once
#include <string>
#include <vector>
#include <glm/glm.hpp>
#include <cstdint>

struct MeshData {
    std::vector<glm::vec3> positions, normals;
    std::vector<glm::vec2> uvs;
    std::vector<uint32_t>  indices;
    std::vector<glm::vec3> originalPositions, originalNormals;
    std::vector<glm::vec2> originalUVs;
    std::vector<uint32_t>  originalIndices, weldedToOriginal;
};

class FBX_IO {
public:
    static bool importMesh(const std::string& path, MeshData& out,
                           bool weldVertices = true, float targetScale = 0.01f);
    static bool exportMesh(const std::string& path, const MeshData& mesh,
                           const std::vector<glm::vec3>& deformedPositions,
                           const std::vector<glm::vec3>& deformedNormals);
};