#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include "XPBD_Solver.hpp"
#include "FBX_IO.hpp"
#include "Renderer.hpp"
#include <iostream>
#include <vector>

struct Camera {
    float distance = 2.6f, yaw = -40.f, pitch = 18.f;
    glm::vec3 target = { 0.f, 0.75f, 0.f };
    glm::mat4 view() const {
        float yr = glm::radians(yaw), pr = glm::radians(pitch);
        glm::vec3 o(distance * cos(pr) * sin(yr),
                    distance * sin(pr),
                    distance * cos(pr) * cos(yr));
        return glm::lookAt(target + o, target, glm::vec3(0, 1, 0));
    }
};

static Camera gCam;
static XPBD_Solver gSolver;
static Renderer gRenderer;
static MeshData gMesh;
static std::vector<glm::vec2> gUVs;
static bool gDrag = false;
static double gLX = 0, gLY = 0;

static void createCloth(int res = 36) {
    gSolver.clear();
    int W = res, H = res;
    gSolver.reserveAll(W*H, (W-1)*(H-1)*2, (W-1)*H + W*(H-1));
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            Particle p;
            p.x = glm::vec3((x/float(W-1)-0.5f), 1.5f, (y/float(H-1)-0.5f));
            p.x_prev = p.x; p.v = glm::vec3(0.f);
            p.invMass = 1.f; p.pinned = (y == 0);
            if (p.pinned) p.invMass = 0.f;
            gSolver.particles.push_back(p);
        }
    gSolver.triangleIndices.clear();
    for (int y = 0; y < H-1; ++y)
        for (int x = 0; x < W-1; ++x) {
            uint32_t i0 = y*W+x, i1 = i0+1, i2 = i0+W, i3 = i2+1;
            gSolver.triangleIndices.insert(gSolver.triangleIndices.end(),
                { i0, i2, i1, i1, i2, i3 });
        }
    gSolver.buildConstraintsFromTriangles(gSolver.triangleIndices,
        0.00002f, 0.0001f, 0.00005f);
    gSolver.buildLRAConstraints();
    gUVs.resize(gSolver.particles.size());
    for (size_t i = 0; i < gSolver.particles.size(); ++i)
        gUVs[i] = glm::vec2((int(i)%W)/float(W-1), (int(i)/W)/float(H-1));
    gSolver.positionsScratch.resize(gSolver.particles.size());
    gSolver.computeVertexNormals();
    gRenderer.allocateCloth(gSolver.particles.size(),
                            gSolver.triangleIndices.size());
}

static void mouseBtn(GLFWwindow* w, int btn, int act, int) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (btn == GLFW_MOUSE_BUTTON_LEFT) {
        if (act == GLFW_PRESS) {
            double mx, my; glfwGetCursorPos(w, &mx, &my);
            int W, H; glfwGetWindowSize(w, &W, &H);
            auto proj = glm::perspective(glm::radians(45.f), float(W)/H, 0.01f, 100.f);
            auto view = gCam.view();
            float x = 2.f*float(mx)/W-1.f, y = 1.f-2.f*float(my)/H;
            glm::vec4 rc(x, y, -1.f, 1.f);
            glm::vec4 re = glm::inverse(proj) * rc;
            re = glm::vec4(re.x, re.y, -1.f, 0.f);
            glm::vec3 rd = glm::normalize(glm::vec3(glm::inverse(view) * re));
            glm::vec3 ro = glm::vec3(glm::inverse(view) * glm::vec4(0,0,0,1));
            int idx = gSolver.pickParticle(ro, rd);
            if (idx >= 0) { gSolver.beginGrab(idx); gDrag = true; }
        } else if (act == GLFW_RELEASE && gDrag) {
            gSolver.endGrab(); gDrag = false;
        }
    }
}

static void cursor(GLFWwindow* w, double x, double y) {
    if (ImGui::GetIO().WantCaptureMouse) { gLX = x; gLY = y; return; }
    if (gDrag) {
        int W, H; glfwGetWindowSize(w, &W, &H);
        auto proj = glm::perspective(glm::radians(45.f), float(W)/H, 0.01f, 100.f);
        auto view = gCam.view();
        glm::vec4 clip(2.f*float(x)/W-1.f, 1.f-2.f*float(y)/H, 0.5f, 1.f);
        glm::vec4 wp = glm::inverse(proj * view) * clip;
        gSolver.updateGrab(glm::vec3(wp) / wp.w);
    } else if (glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS ||
               glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS) {
        float dx = float(x-gLX), dy = float(y-gLY);
        gCam.yaw -= dx*0.3f; gCam.pitch += dy*0.3f;
        gCam.pitch = glm::clamp(gCam.pitch, -89.f, 89.f);
    }
    gLX = x; gLY = y;
}

static void scroll(GLFWwindow*, double, double yo) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    gCam.distance = glm::clamp(gCam.distance - float(yo)*0.15f, 0.3f, 20.f);
}

int main() {
    if (!glfwInit()) return -1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    auto win = glfwCreateWindow(1440, 900, "ClothSimStudio", nullptr, nullptr);
    if (!win) { glfwTerminate(); return -1; }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) return -1;

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(win, true);
    ImGui_ImplOpenGL3_Init("#version 430");

    glfwSetMouseButtonCallback(win, mouseBtn);
    glfwSetCursorPosCallback(win, cursor);
    glfwSetScrollCallback(win, scroll);

    if (!gRenderer.init()) return -1;
    createCloth(36);

    struct Preset { const char* n; float s, b, a; };
    Preset presets[] = {
        { "Silk",    0.000005f, 0.00002f, 0.00001f },
        { "Cotton",  0.00002f,  0.0001f,  0.00005f },
        { "Denim",   0.0001f,   0.0005f,  0.0002f  },
        { "Leather", 0.0005f,   0.002f,   0.001f   }
    };
    int pi = 1;
    double prev = glfwGetTime();

    while (!glfwWindowShouldClose(win)) {
        double now = glfwGetTime();
        float dt = glm::clamp(float(now - prev), 0.001f, 0.05f);
        prev = now;
        glfwPollEvents();

        gSolver.stepFixed(dt);
        gSolver.computeVertexNormals();
        for (size_t i = 0; i < gSolver.particles.size(); ++i)
            gSolver.positionsScratch[i] = gSolver.particles[i].x;
        gRenderer.updateCloth(gSolver.positionsScratch,
                              gSolver.vertexNormals, gUVs);

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        ImGui::DockSpaceOverViewport(0, nullptr, ImGuiDockNodeFlags_PassthruCentralNode);

        ImGui::Begin("Simulation");
        ImGui::SliderInt("Substeps", &gSolver.substeps, 6, 16);
        ImGui::SliderInt("Iterations", &gSolver.iterations, 1, 6);
        if (ImGui::Combo("Material", &pi, "Silk\0Cotton\0Denim\0Leather\0")) {
            gSolver.buildConstraintsFromTriangles(gSolver.triangleIndices,
                presets[pi].s, presets[pi].b, presets[pi].a);
            gSolver.buildLRAConstraints();
        }
        ImGui::DragFloat3("Gravity", &gSolver.gravity.x, 0.1f, -30.f, 30.f);
        ImGui::SliderFloat("Air Damping", &gSolver.airDamping, 0.f, 0.2f);
        ImGui::SliderFloat("Wind", &gSolver.windStrength, 0.f, 5.f);
        ImGui::Checkbox("LRA", &gSolver.lraEnabled);
        if (gSolver.lraEnabled) {
            ImGui::SliderFloat("LRA Limit", &gSolver.lraStretchLimit, 1.01f, 1.5f);
            if (ImGui::Button("Rebuild LRA")) gSolver.buildLRAConstraints();
        }
        ImGui::Checkbox("Self Collision", &gSolver.selfCollisionEnabled);
        ImGui::SliderFloat("Self Thickness", &gSolver.selfCollisionThickness, 0.001f, 0.03f);
        ImGui::SliderFloat("Sleep Eps", &gSolver.sleepVelocityEpsilon, 0.f, 0.01f);
        if (ImGui::Button("Reset")) createCloth(36);
        ImGui::End();

        int fbW, fbH; glfwGetFramebufferSize(win, &fbW, &fbH);
        glViewport(0, 0, fbW, fbH);
        glClearColor(0.08f, 0.09f, 0.11f, 1.f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        auto proj = glm::perspective(glm::radians(45.f), float(fbW)/fbH, 0.01f, 100.f);
        gRenderer.drawCloth(gCam.view(), proj,
                            glm::vec3(0.3f, -0.8f, -0.5f),
                            glm::vec3(0.85f, 0.75f, 0.65f), false);
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(win);
    }

    gRenderer.shutdown();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}