#pragma once
#include <vector>
#include <glm/glm.hpp>
#include <cstdint>
#include <unordered_map>

struct Particle {
    glm::vec3 x, x_prev, v;
    float     invMass;
    bool      pinned = false;
};

struct DistanceConstraint {
    uint32_t i, j;
    float    restLength, compliance, lambda = 0.f;
};

struct BendingConstraint {
    uint32_t i0, i1, i2, i3;
    float    restAngle, compliance, lambda = 0.f;
};

struct AreaConstraint {
    uint32_t i0, i1, i2;
    float    restArea, compliance, lambda = 0.f;
};

struct LRAConstraint {
    uint32_t pinnedIndex, freeIndex;
    float    maxDistance, lambda = 0.f;
};

struct ColliderSphere {
    glm::vec3 center;
    float     radius, friction = 0.3f;
};

class XPBD_Solver {
public:
    int   substeps      = 12;
    int   iterations    = 3;
    float fixedDt       = 1.0f / 60.0f;
    glm::vec3 gravity   = { 0.f, -9.81f, 0.f };
    float airDamping    = 0.02f;
    float windStrength  = 0.f;
    glm::vec3 windDir   = { 1.f, 0.f, 0.f };

    bool  selfCollisionEnabled   = true;
    float selfCollisionThickness = 0.008f;
    float selfCollisionStiffness = 0.8f;

    bool  lraEnabled      = true;
    float lraStretchLimit = 1.05f;
    float lraCompliance   = 1e-6f;

    float sleepVelocityEpsilon = 0.0015f;

    std::vector<ColliderSphere> colliders;

    std::vector<Particle>            particles;
    std::vector<DistanceConstraint>  distanceConstraints;
    std::vector<BendingConstraint>   bendingConstraints;
    std::vector<AreaConstraint>      areaConstraints;
    std::vector<LRAConstraint>       lraConstraints;
    std::vector<uint32_t>            triangleIndices;

    std::vector<glm::vec3> vertexNormals;
    std::vector<glm::vec3> positionsScratch;

    void reserveAll(size_t vc, size_t tc, size_t ec);
    void clear();
    void buildConstraintsFromTriangles(const std::vector<uint32_t>& tris,
                                       float stretch, float bend, float area);
    void buildLRAConstraints();
    void step(float dt);
    void stepFixed(float accumulatedDt);

    void beginGrab(int idx);
    void updateGrab(const glm::vec3& t);
    void endGrab();
    int  pickParticle(const glm::vec3& ro, const glm::vec3& rd,
                      float maxDist = 0.06f) const;

    void computeVertexNormals();
    const std::vector<glm::vec3>& positions() const { return positionsScratch; }

private:
    int grabbedIndex = -1;
    glm::vec3 grabTarget;
    float cellSize = 0.012f;
    std::unordered_map<uint64_t, std::vector<uint32_t>> spatialHash;
    float accumulator = 0.f;

    void predictPositions(float dt);
    void solveDistanceConstraints(float dt);
    void solveBendingConstraints(float dt);
    void solveAreaConstraints(float dt);
    void solveLRAConstraints(float dt);
    void solveCollisions(float dt);
    void buildSpatialHash();
    void solveSelfCollisions(float dt);
    void dampMicroVelocities(float dt);
    void finalize(float dt);

    static uint64_t hashCell(int x, int y, int z);
};