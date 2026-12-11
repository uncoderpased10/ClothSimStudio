#include "FBX_IO.hpp"
#include <assimp/Importer.hpp>
#include <assimp/Exporter.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include <unordered_map>
#include <iostream>
#include <cmath>

struct PosKey {
    int x, y, z;
    bool operator==(const PosKey& o) const { return x == o.x && y == o.y && z == o.z; }
};
struct PosKeyHash {
    size_t operator()(const PosKey& k) const {
        return std::hash<int>()(k.x) ^ (std::hash<int>()(k.y) << 1)
             ^ (std::hash<int>()(k.z) << 2);
    }
};
static PosKey q(const glm::vec3& p, float eps = 1e-5f) {
    return { int(std::round(p.x/eps)), int(std::round(p.y/eps)), int(std::round(p.z/eps)) };
}

bool FBX_IO::importMesh(const std::string& path, MeshData& out,
                        bool weld, float scale)
{
    Assimp::Importer imp;
    const aiScene* sc = imp.ReadFile(path,
        aiProcess_Triangulate | aiProcess_GenSmoothNormals | aiProcess_FlipUVs);
    if (!sc || !sc->mRootNode) {
        std::cerr << "Assimp: " << imp.GetErrorString() << "\n";
        return false;
    }
    out = MeshData{};
    for (unsigned m = 0; m < sc->mNumMeshes; ++m) {
        const aiMesh* mesh = sc->mMeshes[m];
        std::unordered_map<PosKey, uint32_t, PosKeyHash> wm;
        uint32_t base = uint32_t(out.positions.size());
        for (unsigned v = 0; v < mesh->mNumVertices; ++v) {
            glm::vec3 pos(mesh->mVertices[v].x*scale,
                          mesh->mVertices[v].y*scale,
                          mesh->mVertices[v].z*scale);
            glm::vec3 nrm(0.f);
            if (mesh->HasNormals())
                nrm = glm::normalize(glm::vec3(mesh->mNormals[v].x,
                                               mesh->mNormals[v].y,
                                               mesh->mNormals[v].z));
            glm::vec2 uv(0.f);
            if (mesh->HasTextureCoords(0))
                uv = glm::vec2(mesh->mTextureCoords[0][v].x,
                               mesh->mTextureCoords[0][v].y);
            uint32_t used;
            if (weld) {
                auto [it, inserted] = wm.emplace(q(pos), uint32_t(out.positions.size()));
                used = it->second;
                if (inserted) {
                    out.positions.push_back(pos);
                    out.normals.push_back(nrm);
                    out.uvs.push_back(uv);
                    out.weldedToOriginal.push_back(uint32_t(out.originalPositions.size()));
                }
            } else {
                used = uint32_t(out.positions.size());
                out.positions.push_back(pos);
                out.normals.push_back(nrm);
                out.uvs.push_back(uv);
                out.weldedToOriginal.push_back(uint32_t(out.originalPositions.size()));
            }
            out.originalPositions.push_back(pos);
            out.originalNormals.push_back(nrm);
            out.originalUVs.push_back(uv);
        }
        for (unsigned f = 0; f < mesh->mNumFaces; ++f) {
            const aiFace& face = mesh->mFaces[f];
            if (face.mNumIndices != 3) continue;
            for (int k = 0; k < 3; ++k) {
                uint32_t oi = face.mIndices[k];
                uint32_t used;
                if (weld) {
                    glm::vec3 pos(mesh->mVertices[oi].x*scale,
                                  mesh->mVertices[oi].y*scale,
                                  mesh->mVertices[oi].z*scale);
                    used = wm[q(pos)];
                } else used = base + oi;
                out.indices.push_back(used);
                out.originalIndices.push_back(uint32_t(out.originalIndices.size()));
            }
        }
    }
    return !out.positions.empty();
}

bool FBX_IO::exportMesh(const std::string& path, const MeshData& mesh,
                        const std::vector<glm::vec3>& dp,
                        const std::vector<glm::vec3>& dn)
{
    if (dp.empty()) return false;
    aiScene sc;
    sc.mRootNode = new aiNode();
    sc.mRootNode->mName = "ClothRoot";
    sc.mMeshes = new aiMesh*[1];
    sc.mNumMeshes = 1;
    aiMesh* m = new aiMesh();
    m->mName = "DrapedCloth";
    m->mPrimitiveTypes = aiPrimitiveType_TRIANGLE;
    m->mNumVertices = unsigned(dp.size());
    m->mVertices = new aiVector3D[m->mNumVertices];
    m->mNormals  = new aiVector3D[m->mNumVertices];
    for (unsigned i = 0; i < m->mNumVertices; ++i) {
        m->mVertices[i] = aiVector3D(dp[i].x, dp[i].y, dp[i].z);
        m->mNormals[i]  = aiVector3D(dn[i].x, dn[i].y, dn[i].z);
    }
    if (!mesh.originalUVs.empty()) {
        m->mTextureCoords[0] = new aiVector3D[m->mNumVertices];
        m->mNumUVComponents[0] = 2;
        for (unsigned i = 0; i < m->mNumVertices; ++i) {
            uint32_t oi = mesh.weldedToOriginal.empty() ? i : mesh.weldedToOriginal[i];
            if (oi < mesh.originalUVs.size())
                m->mTextureCoords[0][i] = aiVector3D(mesh.originalUVs[oi].x,
                                                     mesh.originalUVs[oi].y, 0.f);
        }
    }
    m->mNumFaces = unsigned(mesh.indices.size() / 3);
    m->mFaces = new aiFace[m->mNumFaces];
    for (unsigned f = 0; f < m->mNumFaces; ++f) {
        m->mFaces[f].mNumIndices = 3;
        m->mFaces[f].mIndices = new unsigned[3];
        for (int k = 0; k < 3; ++k) m->mFaces[f].mIndices[k] = mesh.indices[f*3+k];
    }
    sc.mMeshes[0] = m;
    sc.mRootNode->mNumMeshes = 1;
    sc.mRootNode->mMeshes = new unsigned[1]{ 0 };
    Assimp::Exporter exp;
    if (exp.Export(&sc, "fbx", path, sc.mFlags) != AI_SUCCESS) {
        std::cerr << "Export: " << exp.GetErrorString() << "\n";
        return false;
    }
    return true;
}