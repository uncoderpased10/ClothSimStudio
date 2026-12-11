#pragma once
#include <glm/glm.hpp>
#include <vector>
#include <cstdint>

class Renderer {
public:
    bool init();
    void shutdown();
    void allocateCloth(size_t vc, size_t ic);
    void updateCloth(const std::vector<glm::vec3>& pos,
                     const std::vector<glm::vec3>& nrm,
                     const std::vector<glm::vec2>& uv);
    void drawCloth(const glm::mat4& view, const glm::mat4& proj,
                   const glm::vec3& lightDir, const glm::vec3& baseColor,
                   bool wireframe);
private:
    unsigned int vao = 0, vbo = 0, ebo = 0, prog = 0;
    size_t vc = 0, ic = 0, cap = 0;
    std::vector<float> staging;
    unsigned int compile(const char* vs, const char* fs);
};