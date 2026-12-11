#include "Renderer.hpp"
#include <glad/glad.h>
#include <glm/gtc/type_ptr.hpp>
#include <fstream>
#include <sstream>
#include <iostream>

static std::string rd(const std::string& p) {
    std::ifstream f(p);
    if (!f) { std::cerr << "Cannot open " << p << "\n"; return {}; }
    std::stringstream ss; ss << f.rdbuf(); return ss.str();
}

unsigned int Renderer::compile(const char* vs, const char* fs) {
    auto sh = [](GLenum t, const char* s) {
        GLuint x = glCreateShader(t);
        glShaderSource(x, 1, &s, nullptr);
        glCompileShader(x);
        GLint ok; glGetShaderiv(x, GL_COMPILE_STATUS, &ok);
        if (!ok) { char l[1024]; glGetShaderInfoLog(x, 1024, nullptr, l);
                   std::cerr << "Shader: " << l << "\n"; }
        return x;
    };
    GLuint v = sh(GL_VERTEX_SHADER, vs), f = sh(GL_FRAGMENT_SHADER, fs);
    GLuint p = glCreateProgram();
    glAttachShader(p, v); glAttachShader(p, f); glLinkProgram(p);
    glDeleteShader(v); glDeleteShader(f);
    return p;
}

bool Renderer::init() {
    auto vs = rd("shaders/cloth.vert"), fs = rd("shaders/cloth.frag");
    if (vs.empty() || fs.empty()) return false;
    prog = compile(vs.c_str(), fs.c_str());
    return true;
}

void Renderer::allocateCloth(size_t nv, size_t ni) {
    vc = nv; ic = ni; cap = nv * 8 * sizeof(float);
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glGenBuffers(1, &ebo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, cap, nullptr, GL_STREAM_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8*sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8*sizeof(float), (void*)(3*sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8*sizeof(float), (void*)(6*sizeof(float)));
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, ic*sizeof(uint32_t), nullptr, GL_STATIC_DRAW);
    glBindVertexArray(0);
    staging.resize(nv * 8);
}

void Renderer::updateCloth(const std::vector<glm::vec3>& pos,
                           const std::vector<glm::vec3>& nrm,
                           const std::vector<glm::vec2>& uv)
{
    if (pos.size() != vc) return;
    size_t k = 0;
    for (size_t i = 0; i < vc; ++i) {
        staging[k++] = pos[i].x; staging[k++] = pos[i].y; staging[k++] = pos[i].z;
        staging[k++] = nrm[i].x; staging[k++] = nrm[i].y; staging[k++] = nrm[i].z;
        staging[k++] = uv[i].x;  staging[k++] = uv[i].y;
    }
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, cap, nullptr, GL_STREAM_DRAW);
    glBufferSubData(GL_ARRAY_BUFFER, 0, staging.size()*sizeof(float), staging.data());
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void Renderer::drawCloth(const glm::mat4& v, const glm::mat4& p,
                         const glm::vec3& l, const glm::vec3& c,
                         bool wf)
{
    glUseProgram(prog);
    glm::mat4 m(1.f);
    glUniformMatrix4fv(glGetUniformLocation(prog, "uModel"), 1, GL_FALSE, glm::value_ptr(m));
    glUniformMatrix4fv(glGetUniformLocation(prog, "uView"),  1, GL_FALSE, glm::value_ptr(v));
    glUniformMatrix4fv(glGetUniformLocation(prog, "uProj"),  1, GL_FALSE, glm::value_ptr(p));
    glUniform3fv(glGetUniformLocation(prog, "uLightDir"), 1, glm::value_ptr(l));
    glUniform3fv(glGetUniformLocation(prog, "uBaseColor"), 1, glm::value_ptr(c));
    glPolygonMode(GL_FRONT_AND_BACK, wf ? GL_LINE : GL_FILL);
    glBindVertexArray(vao);
    glDrawElements(GL_TRIANGLES, GLsizei(ic), GL_UNSIGNED_INT, nullptr);
    glBindVertexArray(0);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
}

void Renderer::shutdown() {
    glDeleteProgram(prog);
    glDeleteVertexArrays(1, &vao);
    glDeleteBuffers(1, &vbo);
    glDeleteBuffers(1, &ebo);
}