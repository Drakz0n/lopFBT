// Project Frankentracker — Host (IK Dual-Device Leg Solver)
#include "udp_listener.h"
#include <iostream>
#include <thread>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

// OpenGL
#include <glad/glad.h>
#include <GLFW/glfw3.h>
// Math
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>
// Dear ImGui
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

// ─── Math constant (C++17-friendly) ────────────────────────────────────────
static constexpr float PI = 3.14159265358979323846f;

// ─── Window ────────────────────────────────────────────────────────────────
static constexpr int   WIN_W      = 1280;
static constexpr int   WIN_H      = 720;
static constexpr char  WIN_TITLE[] = "Project Frankentracker — IK Leg Solver";

// ─── Camera (orbital) ──────────────────────────────────────────────────────
static glm::vec3  camTarget   = glm::vec3(0.0f, 0.6f, 0.0f);
static float      camDistance = 3.0f;
static float      camYaw      = -30.0f;
static float      camPitch    = 15.0f;

static bool       mouseDragging = false;
static double     lastMouseX = 0.0;
static double     lastMouseY = 0.0;

// ─── IK Bone lengths (meters) ──────────────────────────────────────────────
static constexpr float THIGH_LENGTH = 0.45f;
static constexpr float SHIN_LENGTH  = 0.40f;

// ─── Per-device axis remapping ─────────────────────────────────────────────
static int   axSrc[2][3]  = {{0,1,2},{0,1,2}};
static int   axSign[2][3] = {{1,1,1},{1,1,1}};
static const char* kSrcLabels[]  = {"qX","qY","qZ"};
static const char* kSignLabels[] = {"+1","-1"};

// ─── Calibration offsets ───────────────────────────────────────────────────
static glm::quat calibOffset[2] = { glm::quat(1,0,0,0), glm::quat(1,0,0,0) };

// ─── Helper: build remapped + calibrated quaternion ────────────────────────
static glm::quat BuildCalibratedQuat(int dev,
                                      float rawX, float rawY, float rawZ, float rawW)
{
    float mag = sqrtf(rawX*rawX + rawY*rawY + rawZ*rawZ + rawW*rawW);
    if (mag > 0.0001f) { rawX/=mag; rawY/=mag; rawZ/=mag; rawW/=mag; }
    else { rawX=0; rawY=0; rawZ=0; rawW=1; }

    float src[3] = {rawX, rawY, rawZ};
    float mx = static_cast<float>(axSign[dev][0]) * src[axSrc[dev][0]];
    float my = static_cast<float>(axSign[dev][1]) * src[axSrc[dev][1]];
    float mz = static_cast<float>(axSign[dev][2]) * src[axSrc[dev][2]];
    return calibOffset[dev] * glm::quat(rawW, mx, my, mz);
}

// ─── OpenGL objects ────────────────────────────────────────────────────────
static GLuint gridVAO = 0, gridVBO = 0;
static GLuint axisVAO = 0, axisVBO = 0;
static GLuint sphereVAO = 0, sphereVBO = 0, sphereEBO = 0;
static GLuint cylinderVAO = 0, cylinderVBO = 0, cylinderEBO = 0;
static GLuint shaderProgram = 0;

static int gridVertCount     = 0;
static int axisVertCount     = 0;
static int sphereIndexCount  = 0;
static int cylinderIndexCount= 0;

struct ColoredVertex { float x,y,z; float r,g,b; };

// ─── Shader sources ────────────────────────────────────────────────────────
static const char* vertexShaderSrc = R"glsl(
#version 330 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aColor;
uniform mat4 uMVP;
out vec3 vColor;
void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
    vColor = aColor;
}
)glsl";

static const char* fragmentShaderSrc = R"glsl(
#version 330 core
in vec3 vColor;
out vec4 fragColor;
void main() { fragColor = vec4(vColor, 1.0); }
)glsl";

static GLuint CompileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char log[512]; glGetShaderInfoLog(s, 512, nullptr, log);
        std::cerr << "[SHADER] " << log << std::endl; }
    return s;
}

// ─── Build sphere geometry ─────────────────────────────────────────────────
static void BuildSphere(float radius, int sectors, int stacks,
                        std::vector<ColoredVertex>& verts,
                        std::vector<unsigned>& indices,
                        float cr, float cg, float cb)
{
    verts.clear(); indices.clear();
    verts.push_back({0, radius, 0, cr, cg, cb});
    verts.push_back({0, -radius, 0, cr, cg, cb});

    for (int i = 1; i < stacks; ++i) {
        float phi = PI * static_cast<float>(i) / static_cast<float>(stacks);
        for (int j = 0; j <= sectors; ++j) {
            float theta = 2.0f * PI * static_cast<float>(j) / static_cast<float>(sectors);
            float x = radius * sinf(phi) * cosf(theta);
            float y = radius * cosf(phi);
            float z = radius * sinf(phi) * sinf(theta);
            verts.push_back({x, y, z, cr, cg, cb});
        }
    }
    for (int j = 0; j < sectors; ++j) {
        indices.push_back(0);
        indices.push_back(2u + j);
        indices.push_back(2u + j + 1);
    }
    for (int i = 0; i < stacks - 2; ++i) {
        int r0 = 2 + i * (sectors + 1);
        int r1 = r0 + (sectors + 1);
        for (int j = 0; j < sectors; ++j) {
            indices.push_back(static_cast<unsigned>(r0 + j));
            indices.push_back(static_cast<unsigned>(r0 + j + 1));
            indices.push_back(static_cast<unsigned>(r1 + j));
            indices.push_back(static_cast<unsigned>(r1 + j));
            indices.push_back(static_cast<unsigned>(r0 + j + 1));
            indices.push_back(static_cast<unsigned>(r1 + j + 1));
        }
    }
    int lr = 2 + (stacks - 2) * (sectors + 1);
    for (int j = 0; j < sectors; ++j) {
        indices.push_back(1);
        indices.push_back(static_cast<unsigned>(lr + j + 1));
        indices.push_back(static_cast<unsigned>(lr + j));
    }
}

// ─── Build cylinder geometry (unit-length, Y-axis aligned) ─────────────────
static void BuildCylinder(float height, float radius, int sectors,
                          std::vector<ColoredVertex>& verts,
                          std::vector<unsigned>& indices,
                          float cr, float cg, float cb)
{
    verts.clear(); indices.clear();
    float h = height * 0.5f;
    verts.push_back({0,  h, 0, cr, cg, cb});
    verts.push_back({0, -h, 0, cr, cg, cb});

    for (int j = 0; j <= sectors; ++j) {
        float theta = 2.0f * PI * static_cast<float>(j) / static_cast<float>(sectors);
        float x = radius * cosf(theta);
        float z = radius * sinf(theta);
        verts.push_back({x,  h, z, cr, cg, cb});  // top ring
        verts.push_back({x, -h, z, cr, cg, cb});  // bot ring
    }
    int tr = 2, br = 2 + (sectors + 1);
    for (int j = 0; j < sectors; ++j) {
        unsigned t0 = static_cast<unsigned>(tr + j);
        unsigned t1 = static_cast<unsigned>(tr + j + 1);
        unsigned b0 = static_cast<unsigned>(br + j);
        unsigned b1 = static_cast<unsigned>(br + j + 1);
        unsigned arr[] = {t0,t1,b0, b0,t1,b1};
        indices.insert(indices.end(), arr, arr+6);
    }
    for (int j = 0; j < sectors; ++j) {
        unsigned t0 = static_cast<unsigned>(tr + j);
        unsigned t1 = static_cast<unsigned>(tr + j + 1);
        indices.insert(indices.end(), {0u, t1, t0});
    }
    for (int j = 0; j < sectors; ++j) {
        unsigned b0 = static_cast<unsigned>(br + j);
        unsigned b1 = static_cast<unsigned>(br + j + 1);
        indices.insert(indices.end(), {1u, b0, b1});
    }
}

// ─── Quaternion from direction (avoiding glm::rotation from gtx) ───────────
static glm::quat QuatFromTo(const glm::vec3& from, const glm::vec3& to) {
    glm::vec3 f = glm::normalize(from);
    glm::vec3 t = glm::normalize(to);
    float d = glm::dot(f, t);
    if (d > 0.9999f) return glm::quat(1,0,0,0);
    if (d < -0.9999f) {
        glm::vec3 axis = glm::cross(glm::vec3(1,0,0), f);
        if (glm::length(axis) < 0.001f) axis = glm::cross(glm::vec3(0,0,1), f);
        return glm::angleAxis(PI, glm::normalize(axis));
    }
    glm::vec3 axis = glm::cross(f, t);
    float angle = acosf(d);
    return glm::angleAxis(angle, glm::normalize(axis));
}

// ─── Build all geometry ────────────────────────────────────────────────────
static void BuildGeometry() {
    std::vector<ColoredVertex> verts;
    std::vector<unsigned> idx;

    // Grid
    verts.clear();
    const float gh = 10.0f;
    for (int i = 0; i <= 20; ++i) {
        float x = -gh + i * 1.0f;
        verts.push_back({x,0,-gh, 0.25f,0.25f,0.25f});
        verts.push_back({x,0, gh, 0.25f,0.25f,0.25f});
    }
    for (int i = 0; i <= 20; ++i) {
        float z = -gh + i * 1.0f;
        verts.push_back({-gh,0,z, 0.25f,0.25f,0.25f});
        verts.push_back({ gh,0,z, 0.25f,0.25f,0.25f});
    }
    gridVertCount = (int)verts.size();
    glGenVertexArrays(1,&gridVAO); glGenBuffers(1,&gridVBO);
    glBindVertexArray(gridVAO); glBindBuffer(GL_ARRAY_BUFFER, gridVBO);
    glBufferData(GL_ARRAY_BUFFER, verts.size()*sizeof(ColoredVertex), verts.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(ColoredVertex),(void*)offsetof(ColoredVertex,x));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(ColoredVertex),(void*)offsetof(ColoredVertex,r));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);

    // World axes
    verts.clear();
    verts.push_back({0,0.005f,0,1,0,0}); verts.push_back({0.5f,0.005f,0,1,0,0});
    verts.push_back({0,0.005f,0,0,1,0}); verts.push_back({0,0.505f,0,0,1,0});
    verts.push_back({0,0.005f,0,0,0,1}); verts.push_back({0,0.005f,0.5f,0,0,1});
    axisVertCount = (int)verts.size();
    glGenVertexArrays(1,&axisVAO); glGenBuffers(1,&axisVBO);
    glBindVertexArray(axisVAO); glBindBuffer(GL_ARRAY_BUFFER,axisVBO);
    glBufferData(GL_ARRAY_BUFFER, verts.size()*sizeof(ColoredVertex), verts.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(ColoredVertex),(void*)offsetof(ColoredVertex,x));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(ColoredVertex),(void*)offsetof(ColoredVertex,r));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);

    // Sphere
    BuildSphere(0.06f, 16, 10, verts, idx, 1,1,1);
    glGenVertexArrays(1,&sphereVAO); glGenBuffers(1,&sphereVBO); glGenBuffers(1,&sphereEBO);
    glBindVertexArray(sphereVAO);
    glBindBuffer(GL_ARRAY_BUFFER, sphereVBO);
    glBufferData(GL_ARRAY_BUFFER, verts.size()*sizeof(ColoredVertex), verts.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, sphereEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size()*sizeof(unsigned), idx.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(ColoredVertex),(void*)offsetof(ColoredVertex,x));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(ColoredVertex),(void*)offsetof(ColoredVertex,r));
    glEnableVertexAttribArray(1);
    sphereIndexCount = (int)idx.size();
    glBindVertexArray(0);

    // Cylinder
    BuildCylinder(1.0f, 0.05f, 16, verts, idx, 0.3f,0.7f,0.3f);
    glGenVertexArrays(1,&cylinderVAO); glGenBuffers(1,&cylinderVBO); glGenBuffers(1,&cylinderEBO);
    glBindVertexArray(cylinderVAO);
    glBindBuffer(GL_ARRAY_BUFFER, cylinderVBO);
    glBufferData(GL_ARRAY_BUFFER, verts.size()*sizeof(ColoredVertex), verts.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, cylinderEBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size()*sizeof(unsigned), idx.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(ColoredVertex),(void*)offsetof(ColoredVertex,x));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(ColoredVertex),(void*)offsetof(ColoredVertex,r));
    glEnableVertexAttribArray(1);
    cylinderIndexCount = (int)idx.size();
    glBindVertexArray(0);
}

// ─── Draw helpers ──────────────────────────────────────────────────────────
static void DrawSphereAt(const glm::mat4& vp, const glm::vec3& pos, float,float,float) {
    glm::mat4 mvp = vp * glm::translate(glm::mat4(1.0f), pos);
    GLint loc = glGetUniformLocation(shaderProgram, "uMVP");
    glUniformMatrix4fv(loc, 1, GL_FALSE, glm::value_ptr(mvp));
    glBindVertexArray(sphereVAO);
    glDrawElements(GL_TRIANGLES, sphereIndexCount, GL_UNSIGNED_INT, nullptr);
}

static void DrawCylinderBetween(const glm::mat4& vp, const glm::vec3& a, const glm::vec3& b,
                                 float,float,float) {
    glm::vec3 mid = (a + b) * 0.5f;
    float len = glm::distance(a, b);
    glm::vec3 dir = glm::normalize(b - a);
    glm::vec3 up(0,1,0);
    glm::quat rot = QuatFromTo(up, dir);
    glm::mat4 model = glm::translate(glm::mat4(1.0f), mid)
                    * glm::mat4_cast(rot)
                    * glm::scale(glm::mat4(1.0f), glm::vec3(1.0f, len, 1.0f));
    glm::mat4 mvp = vp * model;
    GLint loc = glGetUniformLocation(shaderProgram, "uMVP");
    glUniformMatrix4fv(loc, 1, GL_FALSE, glm::value_ptr(mvp));
    glBindVertexArray(cylinderVAO);
    glDrawElements(GL_TRIANGLES, cylinderIndexCount, GL_UNSIGNED_INT, nullptr);
}

// ─── Mouse callbacks ───────────────────────────────────────────────────────
static void MouseButtonCallback(GLFWwindow*, int btn, int act, int) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (btn == GLFW_MOUSE_BUTTON_LEFT) {
        mouseDragging = (act == GLFW_PRESS);
        if (mouseDragging) glfwGetCursorPos(glfwGetCurrentContext(), &lastMouseX, &lastMouseY);
    }
}
static void CursorPosCallback(GLFWwindow*, double x, double y) {
    if (!mouseDragging) return;
    double dx = x - lastMouseX, dy = y - lastMouseY;
    lastMouseX = x; lastMouseY = y;
    camYaw += (float)(dx * 0.3); camPitch += (float)(dy * 0.3);
    if (camPitch > 89) camPitch = 89; else if (camPitch < -89) camPitch = -89;
}
static void ScrollCallback(GLFWwindow*, double, double yo) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    camDistance -= (float)(yo * 0.3);
    if (camDistance < 0.5f) camDistance = 0.5f;
    if (camDistance > 20.f) camDistance = 20.f;
}

static glm::mat4 ViewM() {
    float yr = glm::radians(camYaw), pr = glm::radians(camPitch);
    glm::vec3 eye;
    eye.x = camTarget.x + camDistance * cosf(pr) * sinf(yr);
    eye.y = camTarget.y + camDistance * sinf(pr);
    eye.z = camTarget.z + camDistance * cosf(pr) * cosf(yr);
    return glm::lookAt(eye, camTarget, glm::vec3(0,1,0));
}
static glm::mat4 ProjM() {
    return glm::perspective(glm::radians(60.f), (float)WIN_W/(float)WIN_H, 0.01f, 100.f);
}

// ─── ImGui axis row ────────────────────────────────────────────────────────
static void AxisRow(const char* lbl, int dev, int ax, const ImVec4& col) {
    ImGui::TextColored(col, "%s <- ", lbl);
    ImGui::SameLine(); ImGui::PushItemWidth(55);
    char tag[32];
    snprintf(tag, sizeof(tag), "##src%d%d", dev, ax);
    ImGui::Combo(tag, &axSrc[dev][ax], kSrcLabels, 3);
    ImGui::SameLine(); ImGui::PushItemWidth(45);
    snprintf(tag, sizeof(tag), "##sign%d%d", dev, ax);
    ImGui::Combo(tag, &axSign[dev][ax], kSignLabels, 2);
}

// ─── Entry Point ───────────────────────────────────────────────────────────
int main() {
    init_console();
    std::thread thighThread(udp_listener_thigh);
    std::thread shinThread(udp_listener_shin);

    if (!glfwInit()) { std::cerr<<"GLFW fail\n"; running.store(false);
        if(thighThread.joinable())thighThread.join();
        if(shinThread.joinable())shinThread.join(); return -1; }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
    glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* w = glfwCreateWindow(WIN_W,WIN_H,WIN_TITLE,nullptr,nullptr);
    if(!w){ std::cerr<<"Window fail\n"; glfwTerminate(); running.store(false);
        if(thighThread.joinable())thighThread.join();
        if(shinThread.joinable())shinThread.join(); return -1; }

    glfwMakeContextCurrent(w); glfwSwapInterval(1);
    if(!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        std::cerr<<"glad fail\n"; glfwDestroyWindow(w); glfwTerminate();
        running.store(false);
        if(thighThread.joinable())thighThread.join();
        if(shinThread.joinable())shinThread.join(); return -1;
    }
    std::cout<<"[MAIN] OpenGL "<<GLVersion.major<<"."<<GLVersion.minor
             <<" | "<<glGetString(GL_RENDERER)<<"\n";

    glfwSetMouseButtonCallback(w,MouseButtonCallback);
    glfwSetCursorPosCallback(w,CursorPosCallback);
    glfwSetScrollCallback(w,ScrollCallback);

    IMGUI_CHECKVERSION(); ImGui::CreateContext(); ImGuiIO& io=ImGui::GetIO();(void)io;
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(w,true);
    ImGui_ImplOpenGL3_Init("#version 330");

    GLuint vs=CompileShader(GL_VERTEX_SHADER,vertexShaderSrc);
    GLuint fs=CompileShader(GL_FRAGMENT_SHADER,fragmentShaderSrc);
    shaderProgram=glCreateProgram();
    glAttachShader(shaderProgram,vs); glAttachShader(shaderProgram,fs);
    glLinkProgram(shaderProgram);
    GLint ok; glGetProgramiv(shaderProgram,GL_LINK_STATUS,&ok);
    if(!ok){char log[512];glGetProgramInfoLog(shaderProgram,512,nullptr,log);
        std::cerr<<"[SHADER] Link: "<<log<<"\n";}
    glDeleteShader(vs); glDeleteShader(fs);

    BuildGeometry();
    std::cout<<"[MAIN] Entering render loop...\n";

    int frame=0;
    uint64_t lastPkt0=0, lastPkt1=0;

    while(!glfwWindowShouldClose(w)) {
        frame++; glfwPollEvents();

        float rqx0=qX0.load(std::memory_order_relaxed);
        float rqy0=qY0.load(std::memory_order_relaxed);
        float rqz0=qZ0.load(std::memory_order_relaxed);
        float rqw0=qW0.load(std::memory_order_relaxed);
        float rqx1=qX1.load(std::memory_order_relaxed);
        float rqy1=qY1.load(std::memory_order_relaxed);
        float rqz1=qZ1.load(std::memory_order_relaxed);
        float rqw1=qW1.load(std::memory_order_relaxed);
        rqw0=std::clamp(rqw0,-1.f,1.f); rqw1=std::clamp(rqw1,-1.f,1.f);

        glm::quat qThigh = BuildCalibratedQuat(0, rqx0, rqy0, rqz0, rqw0);
        glm::quat qShin  = BuildCalibratedQuat(1, rqx1, rqy1, rqz1, rqw1);

        uint64_t pk0 = packetCount0.load(std::memory_order_relaxed);
        uint64_t pk1 = packetCount1.load(std::memory_order_relaxed);
        uint64_t ps0 = pk0 - lastPkt0, ps1 = pk1 - lastPkt1;
        if(frame%60==0) { lastPkt0=pk0; lastPkt1=pk1; }

        // ── IK Solver ──────────────────────────────────────────────────────
        const glm::vec3 hip(0, 1.0f, 0);
        glm::vec3 down(0, -1, 0);
        glm::vec3 thighDir = glm::vec3(glm::mat4_cast(qThigh) * glm::vec4(down,0));
        glm::vec3 knee = hip + thighDir * THIGH_LENGTH;
        glm::vec3 shinDir = glm::vec3(glm::mat4_cast(qShin) * glm::vec4(down,0));
        glm::vec3 ankle = knee + shinDir * SHIN_LENGTH;

        // ── Render ─────────────────────────────────────────────────────────
        glClearColor(0.12f,0.12f,0.14f,1);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glm::mat4 vp = ProjM() * ViewM();
        glUseProgram(shaderProgram);

        GLint mvpLoc=glGetUniformLocation(shaderProgram,"uMVP");
        glUniformMatrix4fv(mvpLoc,1,GL_FALSE,glm::value_ptr(vp));
        glBindVertexArray(gridVAO); glDrawArrays(GL_LINES,0,gridVertCount);
        glBindVertexArray(axisVAO); glDrawArrays(GL_LINES,0,axisVertCount);

        DrawSphereAt(vp, hip, 1,1,1);
        DrawSphereAt(vp, knee, 1,1,0);
        DrawSphereAt(vp, ankle, 0,1,1);
        DrawCylinderBetween(vp, hip, knee, 0.2f,0.8f,0.2f);
        DrawCylinderBetween(vp, knee, ankle, 0.2f,0.4f,0.9f);

        glBindVertexArray(0); glUseProgram(0);

        // ── ImGui ──────────────────────────────────────────────────────────
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Thigh panel
        ImGui::SetNextWindowPos(ImVec2((float)WIN_W-260,10),ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(250,165),ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.6f);
        ImGui::Begin("Thigh Axis Mapping",nullptr,
            ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoCollapse);
        ImGui::TextColored(ImVec4(1,0.6f,0.6f,1),"Thigh (S23 Ultra)");
        AxisRow("World X",0,0,ImVec4(1,0.4f,0.4f,1));
        AxisRow("World Y",0,1,ImVec4(0.4f,1,0.4f,1));
        AxisRow("World Z",0,2,ImVec4(0.4f,0.4f,1,1));
        ImGui::Separator();
        ImGui::Text("Thigh q: %.3f %.3f %.3f %.3f", qThigh.x,qThigh.y,qThigh.z,qThigh.w);
        ImGui::End();

        // Shin panel
        ImGui::SetNextWindowPos(ImVec2((float)WIN_W-260,185),ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(250,165),ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.6f);
        ImGui::Begin("Shin Axis Mapping",nullptr,
            ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoCollapse);
        ImGui::TextColored(ImVec4(0.6f,0.6f,1,1),"Shin (S20)");
        AxisRow("World X",1,0,ImVec4(1,0.4f,0.4f,1));
        AxisRow("World Y",1,1,ImVec4(0.4f,1,0.4f,1));
        AxisRow("World Z",1,2,ImVec4(0.4f,0.4f,1,1));
        ImGui::Separator();
        ImGui::Text("Shin  q: %.3f %.3f %.3f %.3f", qShin.x,qShin.y,qShin.z,qShin.w);
        ImGui::End();

        // HUD
        ImGui::SetNextWindowPos(ImVec2(10,10),ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.5f);
        ImGui::Begin("HUD",nullptr,
            ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
            ImGuiWindowFlags_NoMove|ImGuiWindowFlags_AlwaysAutoResize);
        ImGui::Text("Project Frankentracker - IK Leg Solver");
        ImGui::Separator();
        ImGui::Text("FPS: %.1f | Frame: %d", io.Framerate, frame);
        ImGui::Text("Thigh pkt: %llu (~%llu/s)", (unsigned long long)pk0, (unsigned long long)ps0);
        ImGui::Text("Shin  pkt: %llu (~%llu/s)", (unsigned long long)pk1, (unsigned long long)ps1);
        ImGui::Separator();
        ImGui::Text("Hip:    (%.2f, %.2f, %.2f)", hip.x, hip.y, hip.z);
        ImGui::Text("Knee:   (%.2f, %.2f, %.2f)", knee.x, knee.y, knee.z);
        ImGui::Text("Ankle:  (%.2f, %.2f, %.2f)", ankle.x, ankle.y, ankle.z);
        ImGui::Separator();
        if (ImGui::Button("CALIBRATE (Standing Pose)", ImVec2(220,30))) {
            auto snap = [](float&x,float&y,float&z,float&w,auto&ax,auto&ay,auto&az,auto&aw){
                x=ax.load(std::memory_order_relaxed);
                y=ay.load(std::memory_order_relaxed);
                z=az.load(std::memory_order_relaxed);
                w=aw.load(std::memory_order_relaxed);
                float m=sqrtf(x*x+y*y+z*z+w*w);
                if(m>0.0001f){x/=m;y/=m;z/=m;w/=m;}else{x=0;y=0;z=0;w=1;}
            };
            float cx0,cy0,cz0,cw0, cx1,cy1,cz1,cw1;
            snap(cx0,cy0,cz0,cw0, qX0,qY0,qZ0,qW0);
            snap(cx1,cy1,cz1,cw1, qX1,qY1,qZ1,qW1);
            calibOffset[0] = glm::inverse(glm::quat(cw0, cx0, cy0, cz0));
            calibOffset[1] = glm::inverse(glm::quat(cw1, cx1, cy1, cz1));
            std::cout << "[CALIBRATE] Offsets captured.\n";
        }
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.5f,0.5f,0.5f,1),"Left-drag: orbit | Scroll: zoom | ESC: exit");
        ImGui::End();

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(w);

        if(frame%300==0)
            std::cout<<"[MAIN] Frm "<<frame<<" FPS="<<(int)io.Framerate
                     <<" pkt0="<<pk0<<" pkt1="<<pk1
                     <<" knee=("<<knee.x<<","<<knee.y<<","<<knee.z<<")"
                     <<" ankle=("<<ankle.x<<","<<ankle.y<<","<<ankle.z<<")\n";

        if(glfwGetKey(w,GLFW_KEY_ESCAPE)==GLFW_PRESS)
            glfwSetWindowShouldClose(w,GLFW_TRUE);
    }

    std::cout<<"[MAIN] Shutting down...\n";
    ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown(); ImGui::DestroyContext();
    glDeleteProgram(shaderProgram);
    glDeleteVertexArrays(1,&gridVAO); glDeleteBuffers(1,&gridVBO);
    glDeleteVertexArrays(1,&axisVAO); glDeleteBuffers(1,&axisVBO);
    glDeleteVertexArrays(1,&sphereVAO); glDeleteBuffers(1,&sphereVBO); glDeleteBuffers(1,&sphereEBO);
    glDeleteVertexArrays(1,&cylinderVAO); glDeleteBuffers(1,&cylinderVBO); glDeleteBuffers(1,&cylinderEBO);
    glfwDestroyWindow(w); glfwTerminate();
    running.store(false);
    if(thighThread.joinable()) thighThread.join();
    if(shinThread.joinable()) shinThread.join();
    return 0;
}