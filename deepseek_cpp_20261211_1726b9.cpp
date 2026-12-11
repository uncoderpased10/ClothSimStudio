#include "XPBD_Solver.hpp"
#include <glm/gtx/norm.hpp>
#include <cmath>
#include <algorithm>
#include <omp.h>

static inline void solveDistance(Particle& pi, Particle& pj,
                                 float rest, float alpha, float& lambda)
{
    glm::vec3 d = pi.x - pj.x;
    float len = glm::length(d);
    if (len < 1e-8f) return;
    glm::vec3 n = d / len;
    float C = len - rest;
    float w = pi.invMass + pj.invMass;
    if (w < 1e-12f) return;
    float dl = (-C - alpha * lambda) / (w + alpha);
    lambda += dl;
    glm::vec3 corr = dl * n;
    pi.x += pi.invMass * corr;
    pj.x -= pj.invMass * corr;
}

static inline void solveLRA(Particle& pFree, const Particle& anchor,
                            float maxD, float alpha, float& lambda)
{
    if (pFree.pinned) return;
    glm::vec3 d = pFree.x - anchor.x;
    float dist = glm::length(d);
    if (dist <= maxD + 1e-7f) return;
    glm::vec3 n = d / dist;
    float C = dist - maxD;
    float w = pFree.invMass;
    if (w < 1e-12f) return;
    float dl = (-C - alpha * lambda) / (w + alpha);
    lambda += dl;
    pFree.x += dl * w * n;
}

static inline void solveArea(Particle& p0, Particle& p1, Particle& p2,
                             float restA, float alpha, float& lambda)
{
    glm::vec3 e1 = p1.x - p0.x, e2 = p2.x - p0.x;
    float area = 0.5f * glm::length(glm::cross(e1, e2));
    float C = area - restA;
    if (std::abs(C) < 1e-8f) return;
    glm::vec3 n = glm::normalize(glm::cross(e1, e2));
    glm::vec3 g0 = -0.5f * glm::cross(n, e1 - e2);
    glm::vec3 g1 =  0.5f * glm::cross(n, e2);
    glm::vec3 g2 = -0.5f * glm::cross(n, e1);
    float w = p0.invMass * glm::dot(g0, g0) + p1.invMass * glm::dot(g1, g1)
            + p2.invMass * glm::dot(g2, g2);
    if (w < 1e-12f) return;
    float dl = (-C - alpha * lambda) / (w + alpha);
    lambda += dl;
    p0.x += dl * p0.invMass * g0;
    p1.x += dl * p1.invMass * g1;
    p2.x += dl * p2.invMass * g2;
}

static inline void solveBending(const glm::vec3& p0, const glm::vec3& p1,
                                const glm::vec3& p2, const glm::vec3& p3,
                                float restA, float alpha,
                                float im0, float im1, float im2, float im3,
                                float& lambda,
                                glm::vec3& c0, glm::vec3& c1,
                                glm::vec3& c2, glm::vec3& c3)
{
    glm::vec3 n1 = glm::cross(p1 - p0, p2 - p0);
    glm::vec3 n2 = glm::cross(p2 - p0, p3 - p0);
    float l1 = glm::length(n1), l2 = glm::length(n2);
    if (l1 < 1e-10f || l2 < 1e-10f) return;
    n1 /= l1; n2 /= l2;
    float phi = std::acos(glm::clamp(glm::dot(n1, n2), -1.f, 1.f));
    float C = phi - restA;
    if (std::abs(C) < 1e-8f) return;
    glm::vec3 d0 = (glm::cross(n1, p2 - p1) + glm::cross(n2, p2 - p1)) / (l1 + 1e-8f);
    glm::vec3 d1 = glm::cross(n1, p0 - p2) / (l1 + 1e-8f);
    glm::vec3 d2 = (glm::cross(n1, p1 - p0) + glm::cross(n2, p3 - p0)) / (l1 + 1e-8f);
    glm::vec3 d3 = glm::cross(n2, p0 - p2) / (l2 + 1e-8f);
    float w = im0*glm::dot(d0,d0) + im1*glm::dot(d1,d1)
            + im2*glm::dot(d2,d2) + im3*glm::dot(d3,d3);
    if (w < 1e-12f) return;
    float dl = (-C - alpha * lambda) / (w + alpha);
    lambda += dl;
    c0 = dl * im0 * d0;
    c1 = dl * im1 * d1;
    c2 = dl * im2 * d2;
    c3 = dl * im3 * d3;
}

uint64_t XPBD_Solver::hashCell(int x, int y, int z) {
    return (uint64_t(x) * 73856093u) ^ (uint64_t(y) * 19349663u)
         ^ (uint64_t(z) * 83492791u);
}

void XPBD_Solver::reserveAll(size_t vc, size_t tc, size_t ec) {
    particles.reserve(vc);
    positionsScratch.reserve(vc);
    vertexNormals.reserve(vc);
    triangleIndices.reserve(tc * 3);
    distanceConstraints.reserve(ec);
    bendingConstraints.reserve(ec);
    areaConstraints.reserve(tc);
    lraConstraints.reserve(vc * 4);
    spatialHash.reserve(vc / 2 + 16);
}

void XPBD_Solver::clear() {
    particles.clear();
    distanceConstraints.clear();
    bendingConstraints.clear();
    areaConstraints.clear();
    lraConstraints.clear();
    triangleIndices.clear();
    spatialHash.clear();
    positionsScratch.clear();
    vertexNormals.clear();
    grabbedIndex = -1;
    accumulator = 0.f;
}

void XPBD_Solver::buildConstraintsFromTriangles(
    const std::vector<uint32_t>& tris,
    float stretch, float bend, float area)
{
    distanceConstraints.clear();
    bendingConstraints.clear();
    areaConstraints.clear();
    triangleIndices = tris;

    auto ekey = [](uint32_t a, uint32_t b) -> uint64_t {
        if (a > b) std::swap(a, b);
        return (uint64_t(a) << 32) | b;
    };

    std::unordered_map<uint64_t, bool> edgeSet;
    edgeSet.reserve(tris.size());
    for (size_t t = 0; t < tris.size(); t += 3) {
        uint32_t v[3] = { tris[t], tris[t+1], tris[t+2] };
        for (int e = 0; e < 3; ++e) {
            uint64_t k = ekey(v[e], v[(e+1)%3]);
            if (edgeSet.emplace(k, true).second) {
                float r = glm::length(particles[v[e]].x - particles[v[(e+1)%3]].x);
                distanceConstraints.push_back({ v[e], v[(e+1)%3], r, stretch, 0.f });
            }
        }
    }

    for (size_t t = 0; t < tris.size(); t += 3) {
        uint32_t a = tris[t], b = tris[t+1], c = tris[t+2];
        float ra = 0.5f * glm::length(glm::cross(
            particles[b].x - particles[a].x,
            particles[c].x - particles[a].x));
        areaConstraints.push_back({ a, b, c, ra, area, 0.f });
    }

    std::unordered_map<uint64_t, uint32_t> edgeToTri;
    edgeToTri.reserve(tris.size());
    for (size_t t = 0; t < tris.size(); t += 3) {
        uint32_t triIdx = uint32_t(t / 3);
        uint32_t v[3] = { tris[t], tris[t+1], tris[t+2] };
        for (int e = 0; e < 3; ++e) {
            uint32_t a = v[e], b = v[(e+1)%3];
            uint64_t k = ekey(a, b);
            auto it = edgeToTri.find(k);
            if (it == edgeToTri.end()) { edgeToTri[k] = triIdx; continue; }
            uint32_t other = it->second;
            uint32_t opp0 = 0, opp1 = 0;
            for (int q = 0; q < 3; ++q) {
                uint32_t vv = tris[other*3 + q];
                if (vv != a && vv != b) { opp0 = vv; break; }
            }
            for (int q = 0; q < 3; ++q) {
                uint32_t vv = tris[t + q];
                if (vv != a && vv != b) { opp1 = vv; break; }
            }
            if (opp0 && opp1) {
                glm::vec3 n1 = glm::normalize(glm::cross(
                    particles[a].x - particles[opp0].x,
                    particles[b].x - particles[opp0].x));
                glm::vec3 n2 = glm::normalize(glm::cross(
                    particles[b].x - particles[opp1].x,
                    particles[a].x - particles[opp1].x));
                float ra = std::acos(glm::clamp(glm::dot(n1, n2), -1.f, 1.f));
                bendingConstraints.push_back(
                    { opp0, a, b, opp1, ra, bend, 0.f });
            }
        }
    }
}

void XPBD_Solver::buildLRAConstraints() {
    lraConstraints.clear();
    if (!lraEnabled) return;
    std::vector<uint32_t> anchors;
    for (uint32_t i = 0; i < particles.size(); ++i)
        if (particles[i].pinned) anchors.push_back(i);
    if (anchors.empty()) return;
    lraConstraints.reserve(anchors.size() * particles.size());
    for (uint32_t a : anchors) {
        glm::vec3 ap = particles[a].x;
        for (uint32_t f = 0; f < particles.size(); ++f) {
            if (particles[f].pinned) continue;
            float d0 = glm::length(particles[f].x - ap);
            if (d0 < 1e-6f) continue;
            lraConstraints.push_back({ a, f, d0 * lraStretchLimit, 0.f });
        }
    }
}

void XPBD_Solver::predictPositions(float dt) {
#pragma omp parallel for
    for (int i = 0; i < int(particles.size()); ++i) {
        auto& p = particles[i];
        if (p.pinned) { p.x_prev = p.x; p.v = glm::vec3(0.f); continue; }
        p.x_prev = p.x;
        glm::vec3 f = gravity;
        if (windStrength > 0.f) f += windStrength * glm::normalize(windDir);
        p.v += f * dt;
        p.v *= (1.f - airDamping);
        p.x += p.v * dt;
    }
}

void XPBD_Solver::solveDistanceConstraints(float dt) {
    float invDt2 = 1.f / (dt * dt);
#pragma omp parallel for
    for (int i = 0; i < int(distanceConstraints.size()); ++i) {
        auto& c = distanceConstraints[i];
        solveDistance(particles[c.i], particles[c.j],
                      c.restLength, c.compliance * invDt2, c.lambda);
    }
}

void XPBD_Solver::solveBendingConstraints(float dt) {
    float invDt2 = 1.f / (dt * dt);
#pragma omp parallel for
    for (int i = 0; i < int(bendingConstraints.size()); ++i) {
        auto& c = bendingConstraints[i];
        auto& p0 = particles[c.i0];
        auto& p1 = particles[c.i1];
        auto& p2 = particles[c.i2];
        auto& p3 = particles[c.i3];
        glm::vec3 a, b, cc, d;
        if (solveBending(p0.x, p1.x, p2.x, p3.x, c.restAngle,
                         c.compliance * invDt2,
                         p0.invMass, p1.invMass, p2.invMass, p3.invMass,
                         c.lambda, a, b, cc, d)) {
            p0.x += a; p1.x += b; p2.x += cc; p3.x += d;
        }
    }
}

void XPBD_Solver::solveAreaConstraints(float dt) {
    float invDt2 = 1.f / (dt * dt);
#pragma omp parallel for
    for (int i = 0; i < int(areaConstraints.size()); ++i) {
        auto& c = areaConstraints[i];
        solveArea(particles[c.i0], particles[c.i1], particles[c.i2],
                  c.restArea, c.compliance * invDt2, c.lambda);
    }
}

void XPBD_Solver::solveLRAConstraints(float dt) {
    if (!lraEnabled || lraConstraints.empty()) return;
    float invDt2 = 1.f / (dt * dt);
#pragma omp parallel for
    for (int i = 0; i < int(lraConstraints.size()); ++i) {
        auto& c = lraConstraints[i];
        solveLRA(particles[c.freeIndex], particles[c.pinnedIndex],
                 c.maxDistance, lraCompliance * invDt2, c.lambda);
    }
}

void XPBD_Solver::buildSpatialHash() {
    for (auto& kv : spatialHash) kv.second.clear();
    for (uint32_t i = 0; i < particles.size(); ++i) {
        const glm::vec3& p = particles[i].x;
        spatialHash[hashCell(int(std::floor(p.x / cellSize)),
                             int(std::floor(p.y / cellSize)),
                             int(std::floor(p.z / cellSize)))].push_back(i);
    }
}

void XPBD_Solver::solveSelfCollisions(float) {
    if (!selfCollisionEnabled) return;
    buildSpatialHash();
    const float th = selfCollisionThickness, k = selfCollisionStiffness;
#pragma omp parallel for
    for (int i = 0; i < int(particles.size()); ++i) {
        auto& pi = particles[i];
        if (pi.pinned) continue;
        int cx = int(std::floor(pi.x.x / cellSize));
        int cy = int(std::floor(pi.x.y / cellSize));
        int cz = int(std::floor(pi.x.z / cellSize));
        for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
            auto it = spatialHash.find(hashCell(cx+dx, cy+dy, cz+dz));
            if (it == spatialHash.end()) continue;
            for (uint32_t j : it->second) {
                if (j <= uint32_t(i)) continue;
                auto& pj = particles[j];
                glm::vec3 d = pi.x - pj.x;
                float d2 = glm::dot(d, d);
                if (d2 >= th*th || d2 < 1e-12f) continue;
                float dist = std::sqrt(d2);
                glm::vec3 n = d / dist;
                float pen = th - dist;
                float w = pi.invMass + pj.invMass;
                if (w < 1e-12f) continue;
                float corr = k * pen / w;
                pi.x += n * corr * pi.invMass;
                pj.x -= n * corr * pj.invMass;
            }
        }
    }
}

void XPBD_Solver::solveCollisions(float) {
    for (auto& p : particles) {
        if (p.pinned) continue;
        for (const auto& c : colliders) {
            glm::vec3 d = p.x - c.center;
            float dist = glm::length(d);
            if (dist >= c.radius || dist < 1e-6f) continue;
            glm::vec3 n = d / dist;
            p.x = c.center + n * c.radius;
            glm::vec3 vn = glm::dot(p.v, n) * n;
            glm::vec3 vt = p.v - vn;
            p.v = vt * (1.f - c.friction);
        }
    }
}

void XPBD_Solver::dampMicroVelocities(float) {
    const float eps2 = sleepVelocityEpsilon * sleepVelocityEpsilon;
#pragma omp parallel for
    for (int i = 0; i < int(particles.size()); ++i) {
        auto& p = particles[i];
        if (p.pinned) continue;
        if (glm::dot(p.v, p.v) < eps2) p.v = glm::vec3(0.f);
    }
}

void XPBD_Solver::finalize(float dt) {
    float invDt = 1.f / dt;
#pragma omp parallel for
    for (int i = 0; i < int(particles.size()); ++i) {
        auto& p = particles[i];
        if (p.pinned) { p.v = glm::vec3(0.f); continue; }
        p.v = (p.x - p.x_prev) * invDt;
    }
    for (auto& c : distanceConstraints) c.lambda = 0.f;
    for (auto& c : bendingConstraints)  c.lambda = 0.f;
    for (auto& c : areaConstraints)     c.lambda = 0.f;
    for (auto& c : lraConstraints)      c.lambda = 0.f;
}

void XPBD_Solver::stepFixed(float accumulatedDt) {
    if (particles.empty()) return;
    if (grabbedIndex >= 0 && grabbedIndex < int(particles.size())) {
        auto& p = particles[grabbedIndex];
        if (!p.pinned) p.x = grabTarget;
    }
    accumulator += accumulatedDt;
    const int maxSteps = 3;
    int steps = 0;
    while (accumulator >= fixedDt && steps < maxSteps) {
        step(fixedDt);
        accumulator -= fixedDt;
        ++steps;
    }
    if (steps == maxSteps) accumulator = 0.f;
}

void XPBD_Solver::step(float dt) {
    if (particles.empty()) return;
    float subDt = dt / float(substeps);
    for (int s = 0; s < substeps; ++s) {
        predictPositions(subDt);
        solveCollisions(subDt);
        for (int it = 0; it < iterations; ++it) {
            solveDistanceConstraints(subDt);
            solveBendingConstraints(subDt);
            solveAreaConstraints(subDt);
            solveLRAConstraints(subDt);
            solveCollisions(subDt);
            solveSelfCollisions(subDt);
        }
        finalize(subDt);
        dampMicroVelocities(subDt);
    }
}

void XPBD_Solver::beginGrab(int idx) {
    if (idx >= 0 && idx < int(particles.size())) {
        grabbedIndex = idx;
        grabTarget = particles[idx].x;
    }
}
void XPBD_Solver::updateGrab(const glm::vec3& t) { grabTarget = t; }
void XPBD_Solver::endGrab() { grabbedIndex = -1; }

int XPBD_Solver::pickParticle(const glm::vec3& ro, const glm::vec3& rd,
                              float maxDist) const
{
    int best = -1;
    float bd = maxDist;
    for (int i = 0; i < int(particles.size()); ++i) {
        glm::vec3 toP = particles[i].x - ro;
        float t = glm::dot(toP, rd);
        if (t < 0.f) continue;
        glm::vec3 cl = ro + rd * t;
        float d = glm::length(particles[i].x - cl);
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

void XPBD_Solver::computeVertexNormals() {
    vertexNormals.assign(particles.size(), glm::vec3(0.f));
    for (size_t t = 0; t < triangleIndices.size(); t += 3) {
        uint32_t i0 = triangleIndices[t], i1 = triangleIndices[t+1],
                 i2 = triangleIndices[t+2];
        glm::vec3 n = glm::cross(particles[i1].x - particles[i0].x,
                                 particles[i2].x - particles[i0].x);
        vertexNormals[i0] += n;
        vertexNormals[i1] += n;
        vertexNormals[i2] += n;
    }
#pragma omp parallel for
    for (int i = 0; i < int(vertexNormals.size()); ++i) {
        float l = glm::length(vertexNormals[i]);
        if (l > 1e-8f) vertexNormals[i] /= l;
    }
}