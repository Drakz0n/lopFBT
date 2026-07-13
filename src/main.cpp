// Project Frankentracker — Full Lower Skeleton (5-device IK)
#include "udp_listener.h"
#include <iostream>
#include <thread>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include <cstdio>

// OpenGL + Math + ImGui
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

static constexpr float PI = 3.14159265358f;
static constexpr int WIN_W=1280,WIN_H=720;
static constexpr float HIP_W=0.18f;
static constexpr float TH_L=0.45f, SH_L=0.40f;

// Camera
static glm::vec3 camT{0,0.9f,0}; static float camD=4.5f,camY=-30,camP=10;
static bool md=false; static double lmx,lmy;

// ─── 5-device axis remapping ────────────────────────────────────────────────
static int src[5][3]={{0,1,2},{0,1,2},{0,1,2},{0,1,2},{0,1,2}};
static int sgn[5][3]={{1,1,1},{1,1,1},{1,1,1},{1,1,1},{1,1,1}};
static const char* kSrc[]={"qX","qY","qZ"},*kSgn[]={"+1","-1"};
static glm::quat calOff[5]={glm::quat(1,0,0,0),glm::quat(1,0,0,0),glm::quat(1,0,0,0),glm::quat(1,0,0,0),glm::quat(1,0,0,0)};
static const char* devNames[]={"Hips","LThigh","RThigh","LShin","RShin"};

static float rawQ[5][4];
static bool hasData[5]={false};

// ─── 3D click selection state ──────────────────────────────────────────────
static int selDev = -1;                        // currently selected device (-1=none)
static glm::vec3 phoneWorldPos[5];            // last-frame world positions of phones
static glm::quat phoneWorldQuat[5];           // last-frame rotation of phones

static glm::quat BuildQuat(int d,float rx,float ry,float rz,float rw){
    float m=sqrtf(rx*rx+ry*ry+rz*rz+rw*rw);if(m>1e-4f){rx/=m;ry/=m;rz/=m;rw/=m;}else{rx=ry=rz=0;rw=1;}
    float v[3]={rx,ry,rz};
    float mx=float(sgn[d][0])*v[src[d][0]],my=float(sgn[d][1])*v[src[d][1]],mz=float(sgn[d][2])*v[src[d][2]];
    return calOff[d]*glm::quat(rw,mx,my,mz);
}

// OpenGL
static GLuint gridVAO,gridVBO, axisVAO,axisVBO, sphVAO,sphVBO,sphEBO, cylVAO,cylVBO,cylEBO, phoneVAO,phoneVBO,phoneEBO, notchVAO,notchVBO,notchEBO, shaderP;
static int gridC,axisC,sphIC,cylIC,phoneIC,notchIC;

struct V{float x,y,z,r,g,b;};

static GLuint CompS(GLenum t,const char*s){GLuint sh=glCreateShader(t);glShaderSource(sh,1,&s,0);glCompileShader(sh);GLint ok;glGetShaderiv(sh,GL_COMPILE_STATUS,&ok);if(!ok){char l[512];glGetShaderInfoLog(sh,512,0,l);std::cerr<<"[SHADER] "<<l<<"\n";}return sh;}

static glm::quat FromTo(const glm::vec3&f,const glm::vec3&t){
    glm::vec3 fn=glm::normalize(f),tn=glm::normalize(t);float d=glm::dot(fn,tn);
    if(d>0.9999f)return glm::quat(1,0,0,0);if(d<-0.9999f){glm::vec3 ax=glm::cross(glm::vec3(1,0,0),fn);if(glm::length(ax)<1e-3f)ax=glm::cross(glm::vec3(0,0,1),fn);return glm::angleAxis(PI,glm::normalize(ax));}
    return glm::angleAxis(acosf(d),glm::normalize(glm::cross(fn,tn)));
}

static void BuildSph(float r,int sec,int stk,std::vector<V>&v,std::vector<unsigned>&i,float cr,float cg,float cb){
    v.clear();i.clear();v.push_back({0,r,0,cr,cg,cb});v.push_back({0,-r,0,cr,cg,cb});
    for(int ii=1;ii<stk;++ii){float ph=PI*float(ii)/float(stk);for(int jj=0;jj<=sec;++jj){float th=2*PI*float(jj)/float(sec);v.push_back({r*sinf(ph)*cosf(th),r*cosf(ph),r*sinf(ph)*sinf(th),cr,cg,cb});}}
    for(int jj=0;jj<sec;++jj){i.push_back(0);i.push_back(2u+jj);i.push_back(2u+jj+1);}
    for(int ii=0;ii<stk-2;++ii){int r0=2+ii*(sec+1),r1=r0+sec+1;for(int jj=0;jj<sec;++jj){i.push_back(r0+jj);i.push_back(r0+jj+1);i.push_back(r1+jj);i.push_back(r1+jj);i.push_back(r0+jj+1);i.push_back(r1+jj+1);}}
    int lr=2+(stk-2)*(sec+1);for(int jj=0;jj<sec;++jj){i.push_back(1);i.push_back(lr+jj+1);i.push_back(lr+jj);}
}

static void BuildCyl(float h,float r,int sec,std::vector<V>&v,std::vector<unsigned>&i,float cr,float cg,float cb){
    v.clear();i.clear();float hh=h*.5f;v.push_back({0,hh,0,cr,cg,cb});v.push_back({0,-hh,0,cr,cg,cb});
    for(int jj=0;jj<=sec;++jj){float th=2*PI*float(jj)/float(sec);v.push_back({r*cosf(th),hh,r*sinf(th),cr,cg,cb});v.push_back({r*cosf(th),-hh,r*sinf(th),cr,cg,cb});}
    int tr=2,br=2+(sec+1);for(int jj=0;jj<sec;++jj){unsigned t0=tr+jj,t1=tr+jj+1,b0=br+jj,b1=br+jj+1;unsigned arr[]={t0,t1,b0,b0,t1,b1};i.insert(i.end(),arr,arr+6);}
    for(int jj=0;jj<sec;++jj){i.insert(i.end(),{0u,unsigned(tr+jj+1),unsigned(tr+jj)});i.insert(i.end(),{1u,unsigned(br+jj),unsigned(br+jj+1)});}
}

static void BuildPhone(float w,float h,float d,std::vector<V>&v,std::vector<unsigned>&i){
    v.clear();i.clear();float hw=w*.5f,hh=h*.5f,hd=d*.5f;
    v.push_back({-hw,-hh,-hd,.5f,.5f,.5f});v.push_back({hw,-hh,-hd,.5f,.5f,.5f});v.push_back({hw,hh,-hd,.5f,.5f,.5f});v.push_back({-hw,hh,-hd,.5f,.5f,.5f});
    v.push_back({-hw,-hh,hd,.5f,.6f,.9f});v.push_back({hw,-hh,hd,.5f,.6f,.9f});v.push_back({hw,hh,hd,.5f,.6f,.9f});v.push_back({-hw,hh,hd,.5f,.6f,.9f});
    unsigned idx[]={0,1,2,0,2,3, 4,6,5,4,7,6, 0,4,5,0,5,1, 2,3,7,2,7,6, 1,5,6,1,6,2, 0,3,7,0,7,4};
    i.insert(i.end(),idx,idx+36);
}

// Front-camera notch: small black disc on the screen face (Z+ side), at top-center
static void BuildNotch(float radius,int seg,std::vector<V>&v,std::vector<unsigned>&i){
    v.clear();i.clear();
    v.push_back({0,0,0,0,0,0});       // centre at local origin
    for(int j=0;j<=seg;++j){float th=2*PI*float(j)/float(seg);v.push_back({radius*cosf(th),radius*sinf(th),0,0,0,0});}
    for(int j=0;j<seg;++j){i.push_back(0);i.push_back(1u+j);i.push_back(1u+j+1);}
}

static void BuildGeo(){
    std::vector<V>v;std::vector<unsigned>idx;
    // Grid
    v.clear();float gh=10;for(int i=0;i<=20;++i){float x=-gh+i;v.push_back({x,0,-gh,.25f,.25f,.25f});v.push_back({x,0,gh,.25f,.25f,.25f});}for(int i=0;i<=20;++i){float z=-gh+i;v.push_back({-gh,0,z,.25f,.25f,.25f});v.push_back({gh,0,z,.25f,.25f,.25f});}
    gridC=(int)v.size();glGenVertexArrays(1,&gridVAO);glGenBuffers(1,&gridVBO);glBindVertexArray(gridVAO);glBindBuffer(GL_ARRAY_BUFFER,gridVBO);glBufferData(GL_ARRAY_BUFFER,v.size()*sizeof(V),v.data(),GL_STATIC_DRAW);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,x));glEnableVertexAttribArray(0);glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,r));glEnableVertexAttribArray(1);glBindVertexArray(0);
    // Axis
    v.clear();v.push_back({0,.005f,0,1,0,0});v.push_back({.5f,.005f,0,1,0,0});v.push_back({0,.005f,0,0,1,0});v.push_back({0,.505f,0,0,1,0});v.push_back({0,.005f,0,0,0,1});v.push_back({0,.005f,.5f,0,0,1});
    axisC=(int)v.size();glGenVertexArrays(1,&axisVAO);glGenBuffers(1,&axisVBO);glBindVertexArray(axisVAO);glBindBuffer(GL_ARRAY_BUFFER,axisVBO);glBufferData(GL_ARRAY_BUFFER,v.size()*sizeof(V),v.data(),GL_STATIC_DRAW);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,x));glEnableVertexAttribArray(0);glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,r));glEnableVertexAttribArray(1);glBindVertexArray(0);
    // Sphere
    BuildSph(.06f,16,10,v,idx,1,1,1);
    glGenVertexArrays(1,&sphVAO);glGenBuffers(1,&sphVBO);glGenBuffers(1,&sphEBO);glBindVertexArray(sphVAO);glBindBuffer(GL_ARRAY_BUFFER,sphVBO);glBufferData(GL_ARRAY_BUFFER,v.size()*sizeof(V),v.data(),GL_STATIC_DRAW);glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,sphEBO);glBufferData(GL_ELEMENT_ARRAY_BUFFER,idx.size()*sizeof(unsigned),idx.data(),GL_STATIC_DRAW);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,x));glEnableVertexAttribArray(0);glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,r));glEnableVertexAttribArray(1);sphIC=(int)idx.size();glBindVertexArray(0);
    // Cylinder
    BuildCyl(1,.05f,16,v,idx,.3f,.7f,.3f);
    glGenVertexArrays(1,&cylVAO);glGenBuffers(1,&cylVBO);glGenBuffers(1,&cylEBO);glBindVertexArray(cylVAO);glBindBuffer(GL_ARRAY_BUFFER,cylVBO);glBufferData(GL_ARRAY_BUFFER,v.size()*sizeof(V),v.data(),GL_STATIC_DRAW);glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,cylEBO);glBufferData(GL_ELEMENT_ARRAY_BUFFER,idx.size()*sizeof(unsigned),idx.data(),GL_STATIC_DRAW);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,x));glEnableVertexAttribArray(0);glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,r));glEnableVertexAttribArray(1);cylIC=(int)idx.size();glBindVertexArray(0);
    // Phone
    BuildPhone(.16f,.08f,.01f,v,idx);
    glGenVertexArrays(1,&phoneVAO);glGenBuffers(1,&phoneVBO);glGenBuffers(1,&phoneEBO);glBindVertexArray(phoneVAO);glBindBuffer(GL_ARRAY_BUFFER,phoneVBO);glBufferData(GL_ARRAY_BUFFER,v.size()*sizeof(V),v.data(),GL_STATIC_DRAW);glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,phoneEBO);glBufferData(GL_ELEMENT_ARRAY_BUFFER,idx.size()*sizeof(unsigned),idx.data(),GL_STATIC_DRAW);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,x));glEnableVertexAttribArray(0);glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,r));glEnableVertexAttribArray(1);phoneIC=(int)idx.size();glBindVertexArray(0);
    // Notch (front camera dot, radius 0.012)
    BuildNotch(.012f,12,v,idx);
    glGenVertexArrays(1,&notchVAO);glGenBuffers(1,&notchVBO);glGenBuffers(1,&notchEBO);glBindVertexArray(notchVAO);glBindBuffer(GL_ARRAY_BUFFER,notchVBO);glBufferData(GL_ARRAY_BUFFER,v.size()*sizeof(V),v.data(),GL_STATIC_DRAW);glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,notchEBO);glBufferData(GL_ELEMENT_ARRAY_BUFFER,idx.size()*sizeof(unsigned),idx.data(),GL_STATIC_DRAW);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,x));glEnableVertexAttribArray(0);glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(V),(void*)offsetof(V,r));glEnableVertexAttribArray(1);notchIC=(int)idx.size();glBindVertexArray(0);
}

static void DrwSph(const glm::mat4&vp,const glm::vec3&p,float,float,float){
    GLint l=glGetUniformLocation(shaderP,"uMVP");glUniformMatrix4fv(l,1,GL_FALSE,glm::value_ptr(vp*glm::translate(glm::mat4(1.f),p)));
    glBindVertexArray(sphVAO);glDrawElements(GL_TRIANGLES,sphIC,GL_UNSIGNED_INT,0);
}
static void DrwCyl(const glm::mat4&vp,const glm::vec3&a,const glm::vec3&b,float,float,float){
    glm::vec3 mid=(a+b)*.5f;float len=glm::distance(a,b);glm::vec3 dir=glm::normalize(b-a);glm::quat rot=FromTo(glm::vec3(0,1,0),dir);
    glm::mat4 m=vp*glm::translate(glm::mat4(1.f),mid)*glm::mat4_cast(rot)*glm::scale(glm::mat4(1.f),glm::vec3(1,len,1));
    GLint l=glGetUniformLocation(shaderP,"uMVP");glUniformMatrix4fv(l,1,GL_FALSE,glm::value_ptr(m));
    glBindVertexArray(cylVAO);glDrawElements(GL_TRIANGLES,cylIC,GL_UNSIGNED_INT,0);
}
static void DrwPhone(const glm::mat4&vp,const glm::vec3&p,const glm::quat&q,float,float,float){
    glm::mat4 base=vp*glm::translate(glm::mat4(1.f),p)*glm::mat4_cast(q)*glm::scale(glm::mat4(1.f),glm::vec3(1,1,-1));
    GLint l=glGetUniformLocation(shaderP,"uMVP");glUniformMatrix4fv(l,1,GL_FALSE,glm::value_ptr(base));
    glBindVertexArray(phoneVAO);glDrawElements(GL_TRIANGLES,phoneIC,GL_UNSIGNED_INT,0);
    // Notch at top-center of screen face: local offset (+Z=screen, +Y=top)
    glm::mat4 notchM=base*glm::translate(glm::mat4(1.f),glm::vec3(0,.034f,.0055f))*glm::scale(glm::mat4(1.f),glm::vec3(1,1,1));
    glUniformMatrix4fv(l,1,GL_FALSE,glm::value_ptr(notchM));
    glBindVertexArray(notchVAO);glDrawElements(GL_TRIANGLES,notchIC,GL_UNSIGNED_INT,0);
}

// ─── Forward declarations for functions defined after MB ────────────────────
static glm::mat4 Vw();
static glm::mat4 Pj();

// ─── Ray-AABB intersection (slab test) ─────────────────────────────────────
static bool HitAABB(const glm::vec3&ro,const glm::vec3&rd,const glm::vec3&bmin,const glm::vec3&bmax,float&tmin){
    float t1=(bmin.x-ro.x)/rd.x,t2=(bmax.x-ro.x)/rd.x,tn=std::min(t1,t2),tf=std::max(t1,t2);
    float ty1=(bmin.y-ro.y)/rd.y,ty2=(bmax.y-ro.y)/rd.y;tn=std::max(tn,std::min(ty1,ty2));tf=std::min(tf,std::max(ty1,ty2));
    float tz1=(bmin.z-ro.z)/rd.z,tz2=(bmax.z-ro.z)/rd.z;tn=std::max(tn,std::min(tz1,tz2));tf=std::min(tf,std::max(tz1,tz2));
    if(tn<=tf&&tf>0){tmin=tn;return true;}return false;
}

static void MB(GLFWwindow*w,int b,int a,int mods){
    if(ImGui::GetIO().WantCaptureMouse)return;
    if(b==GLFW_MOUSE_BUTTON_LEFT&&a==GLFW_PRESS){
        // Ray from mouse NDC
        double mx,my;glfwGetCursorPos(w,&mx,&my);
        float ndcx=2.f*float(mx)/float(WIN_W)-1.f;
        float ndcy=1.f-2.f*float(my)/float(WIN_H);
        glm::mat4 invVP=glm::inverse(Pj()*Vw());
        glm::vec4 rn=invVP*glm::vec4(ndcx,ndcy,.5f,1.f);rn/=rn.w;
        glm::vec4 rf=invVP*glm::vec4(ndcx,ndcy,1.f,1.f);rf/=rf.w;
        glm::vec3 ro=glm::vec3(rn),rd=glm::normalize(glm::vec3(rf)-ro);

        float bestT=1e9f;int hit=-1;
        for(int d=0;d<5;++d){
            float hs=.08f; // phone half-size for AABB
            glm::vec3 p=phoneWorldPos[d];
            glm::vec3 bmin=p-glm::vec3(hs),bmax=p+glm::vec3(hs);
            float t;if(HitAABB(ro,rd,bmin,bmax,t)&&t<bestT){bestT=t;hit=d;}
        }
        selDev=hit;
        if(selDev<0){md=true;glfwGetCursorPos(w,&lmx,&lmy);} // no hit → orbit
    }
    if(b==GLFW_MOUSE_BUTTON_LEFT&&a==GLFW_RELEASE){md=false;if(selDev>=0)selDev=-1;}
}
static void CP(GLFWwindow*,double x,double y){if(!md)return;double dx=x-lmx,dy=y-lmy;lmx=x;lmy=y;camY+=float(dx*.3);camP+=float(dy*.3);if(camP>89)camP=89;else if(camP<-89)camP=-89;}
static void SC(GLFWwindow*,double,double yo){if(ImGui::GetIO().WantCaptureMouse)return;camD-=float(yo*.3);if(camD<.5f)camD=.5f;if(camD>20)camD=20;}
static glm::mat4 Vw(){float yr=glm::radians(camY),pr=glm::radians(camP);glm::vec3 e;e.x=camT.x+camD*cosf(pr)*sinf(yr);e.y=camT.y+camD*sinf(pr);e.z=camT.z+camD*cosf(pr)*cosf(yr);return glm::lookAt(e,camT,glm::vec3(0,1,0));}
static glm::mat4 Pj(){return glm::perspective(glm::radians(60.f),float(WIN_W)/float(WIN_H),.01f,100.f);}

static void AxRow(const char*lbl,int d,int ax,const ImVec4&col){
    ImGui::TextColored(col,"%s <- ",lbl);ImGui::SameLine();ImGui::PushItemWidth(55);
    char tag[32];snprintf(tag,sizeof(tag),"##s%da%d",d,ax);ImGui::Combo(tag,&src[d][ax],kSrc,3);ImGui::SameLine();ImGui::PushItemWidth(45);
    snprintf(tag,sizeof(tag),"##g%da%d",d,ax);ImGui::Combo(tag,&sgn[d][ax],kSgn,2);
}

struct Joint {glm::vec3 pos; glm::quat rot;};
static void SolveLeg(const glm::vec3&hip,glm::quat qTh,glm::quat qSh,Joint&knee,Joint&ankle){
    glm::vec3 dn(0,-1,0);glm::vec3 td=glm::vec3(glm::mat4_cast(qTh)*glm::vec4(dn,0));knee.pos=hip+td*TH_L;knee.rot=qTh;
    glm::vec3 sd=glm::vec3(glm::mat4_cast(qSh)*glm::vec4(dn,0));ankle.pos=knee.pos+sd*SH_L;ankle.rot=qSh;
}

int main(){
    init_console();
    std::thread t0(udp_hips),t1(udp_lthigh),t2(udp_rthigh),t3(udp_lshin),t4(udp_rshin);

    if(!glfwInit()){std::cerr<<"GLFW fail\n";running.store(false);t0.join();t1.join();t2.join();t3.join();t4.join();return-1;}
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow*w=glfwCreateWindow(WIN_W,WIN_H,"Project Frankentracker - Full Skeleton",0,0);
    if(!w){std::cerr<<"Win fail\n";glfwTerminate();running.store(false);t0.join();t1.join();t2.join();t3.join();t4.join();return-1;}
    glfwMakeContextCurrent(w);glfwSwapInterval(1);
    if(!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)){std::cerr<<"glad fail\n";glfwDestroyWindow(w);glfwTerminate();running.store(false);t0.join();t1.join();t2.join();t3.join();t4.join();return-1;}
    std::cout<<"[MAIN] OpenGL "<<GLVersion.major<<"."<<GLVersion.minor<<" | "<<glGetString(GL_RENDERER)<<"\n";
    glfwSetMouseButtonCallback(w,MB);glfwSetCursorPosCallback(w,CP);glfwSetScrollCallback(w,SC);

    IMGUI_CHECKVERSION();ImGui::CreateContext();ImGuiIO&io=ImGui::GetIO();(void)io;ImGui::StyleColorsDark();ImGui_ImplGlfw_InitForOpenGL(w,true);ImGui_ImplOpenGL3_Init("#version 330");

    const char*vsR=R"(#version 330 core
layout(location=0)in vec3 aP;layout(location=1)in vec3 aC;uniform mat4 uMVP;out vec3 vC;void main(){gl_Position=uMVP*vec4(aP,1);vC=aC;})";
    const char*fsR=R"(#version 330 core
in vec3 vC;out vec4 fC;void main(){fC=vec4(vC,1);})";
    GLuint vs=CompS(GL_VERTEX_SHADER,vsR),fs=CompS(GL_FRAGMENT_SHADER,fsR);shaderP=glCreateProgram();glAttachShader(shaderP,vs);glAttachShader(shaderP,fs);glLinkProgram(shaderP);GLint ok;glGetProgramiv(shaderP,GL_LINK_STATUS,&ok);if(!ok){char l[512];glGetProgramInfoLog(shaderP,512,0,l);std::cerr<<"[SHADER]"<<l<<"\n";}glDeleteShader(vs);glDeleteShader(fs);

    BuildGeo();std::cout<<"[MAIN] Entering render loop...\n";int frm=0;uint64_t lp[5]={};

    while(!glfwWindowShouldClose(w)){frm++;glfwPollEvents();

        float rq[5][4]={{qX0.load(),qY0.load(),qZ0.load(),qW0.load()},{qX1.load(),qY1.load(),qZ1.load(),qW1.load()},{qX2.load(),qY2.load(),qZ2.load(),qW2.load()},{qX3.load(),qY3.load(),qZ3.load(),qW3.load()},{qX4.load(),qY4.load(),qZ4.load(),qW4.load()}};
        uint64_t pk[5]={pkt0.load(),pkt1.load(),pkt2.load(),pkt3.load(),pkt4.load()};
        for(int i=0;i<5;++i){rq[i][3]=std::clamp(rq[i][3],-1.f,1.f);if(pk[i]>0)hasData[i]=true;}

        glm::quat q[5];for(int i=0;i<5;++i){q[i]=BuildQuat(i,rq[i][0],rq[i][1],rq[i][2],rq[i][3]);}

        uint64_t ps[5];for(int i=0;i<5;++i){ps[i]=pk[i]-lp[i];if(frm%60==0)lp[i]=pk[i];}

        glm::vec3 hip(0,1.0f,0);
        glm::vec3 lhip=hip+glm::vec3(-HIP_W,0,0), rhip=hip+glm::vec3(HIP_W,0,0);
        Joint lknee,lankle,rknee,rankle;
        SolveLeg(lhip,q[1],q[3],lknee,lankle);
        SolveLeg(rhip,q[2],q[4],rknee,rankle);

        // Store phone world positions for raycasting
        phoneWorldPos[0]=hip+glm::vec3(0,.15f,0);
        phoneWorldPos[1]=lknee.pos+glm::vec3(-.1f,.05f,0);
        phoneWorldPos[2]=rknee.pos+glm::vec3(.1f,.05f,0);
        phoneWorldPos[3]=lankle.pos+glm::vec3(-.1f,.05f,0);
        phoneWorldPos[4]=rankle.pos+glm::vec3(.1f,.05f,0);
        for(int i=0;i<5;++i)phoneWorldQuat[i]=q[i];

        // Render 3D
        glClearColor(.12f,.12f,.14f,1);glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);glEnable(GL_DEPTH_TEST);
        glm::mat4 vp=Pj()*Vw();glUseProgram(shaderP);
        GLint ml=glGetUniformLocation(shaderP,"uMVP");glUniformMatrix4fv(ml,1,GL_FALSE,glm::value_ptr(vp));
        glBindVertexArray(gridVAO);glDrawArrays(GL_LINES,0,gridC);glBindVertexArray(axisVAO);glDrawArrays(GL_LINES,0,axisC);

        DrwSph(vp,hip,1,1,1); DrwCyl(vp,lhip,rhip,.6f,.6f,.6f);
        DrwSph(vp,lhip,.8f,.8f,1); DrwCyl(vp,lhip,lknee.pos,.3f,.8f,.3f); DrwSph(vp,lknee.pos,1,1,0); DrwCyl(vp,lknee.pos,lankle.pos,.3f,.5f,.9f); DrwSph(vp,lankle.pos,0,1,1);
        DrwSph(vp,rhip,.8f,.8f,1); DrwCyl(vp,rhip,rknee.pos,.3f,.8f,.3f); DrwSph(vp,rknee.pos,1,1,0); DrwCyl(vp,rknee.pos,rankle.pos,.3f,.5f,.9f); DrwSph(vp,rankle.pos,0,1,1);

        // Virtual phones (with notch)
        DrwPhone(vp,phoneWorldPos[0],q[0],.4f,.4f,.9f);
        DrwPhone(vp,phoneWorldPos[1],q[1],.3f,.9f,.3f);
        DrwPhone(vp,phoneWorldPos[2],q[2],.9f,.5f,.3f);
        DrwPhone(vp,phoneWorldPos[3],q[3],.4f,.6f,1);
        DrwPhone(vp,phoneWorldPos[4],q[4],.9f,.3f,.6f);

        glBindVertexArray(0);glUseProgram(0);

        // ImGui
        ImGui_ImplOpenGL3_NewFrame();ImGui_ImplGlfw_NewFrame();ImGui::NewFrame();

        // Selection popup near mouse cursor
        if(selDev>=0){
            double pmx,pmy;glfwGetCursorPos(w,&pmx,&pmy);
            ImGui::SetNextWindowPos(ImVec2((float)pmx+15,(float)pmy+10),ImGuiCond_Always);
            ImGui::SetNextWindowBgAlpha(.75f);
            ImGui::Begin("Device##sel",0,ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_AlwaysAutoResize|ImGuiWindowFlags_NoMove);
            ImGui::TextColored(ImVec4(1,1,.4f,1),"%s [%d]",devNames[selDev],selDev);
            ImGui::Separator();
            ImGui::Text("Axis Quick Map:");
            if(ImGui::Button("Invert X",ImVec2(80,22))){sgn[selDev][0]=-sgn[selDev][0];}
            ImGui::SameLine();
            if(ImGui::Button("Invert Y",ImVec2(80,22))){sgn[selDev][1]=-sgn[selDev][1];}
            if(ImGui::Button("Invert Z",ImVec2(80,22))){sgn[selDev][2]=-sgn[selDev][2];}
            ImGui::SameLine();
            if(ImGui::Button("Swap Y/Z",ImVec2(80,22))){int t=src[selDev][1];src[selDev][1]=src[selDev][2];src[selDev][2]=t;}
            if(ImGui::Button("Rotate 90 X",ImVec2(80,22))){int t=src[selDev][1];src[selDev][1]=src[selDev][2];src[selDev][2]=t;sgn[selDev][2]=-sgn[selDev][2];}
            ImGui::SameLine();
            if(ImGui::Button("Rotate 90 Y",ImVec2(80,22))){int t=src[selDev][0];src[selDev][0]=src[selDev][2];src[selDev][2]=t;sgn[selDev][0]=-sgn[selDev][0];}
            if(ImGui::Button("Reset Axes",ImVec2(160,22))){src[selDev][0]=0;src[selDev][1]=1;src[selDev][2]=2;sgn[selDev][0]=1;sgn[selDev][1]=1;sgn[selDev][2]=1;}
            ImGui::Separator();
            ImGui::Text("Calibrated q: %.3f %.3f %.3f %.3f",q[selDev].x,q[selDev].y,q[selDev].z,q[selDev].w);
            ImGui::End();
        }

        // Axis panels
        static const ImVec4 cols5[5]={{1,.6f,.6f,1},{.4f,1,.4f,1},{1,.8f,.4f,1},{.4f,.6f,1,1},{1,.4f,1,1}};
        for(int d=0;d<5;++d){
            ImGui::SetNextWindowPos(ImVec2(float(WIN_W)-250,10+d*155.f),ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(240,143),ImGuiCond_Always);
            ImGui::SetNextWindowBgAlpha(.6f);
            ImGui::Begin((std::string(devNames[d])+" Axis Map").c_str(),0,ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoCollapse);
            ImGui::TextColored(cols5[d],"%s",devNames[d]);
            AxRow("WX",d,0,ImVec4(1,.4f,.4f,1));AxRow("WY",d,1,ImVec4(.4f,1,.4f,1));AxRow("WZ",d,2,ImVec4(.4f,.4f,1,1));
            ImGui::Text("%dq: %.2f %.2f %.2f %.2f",d,q[d].x,q[d].y,q[d].z,q[d].w);
            ImGui::End();
        }

        // HUD
        ImGui::SetNextWindowPos(ImVec2(10,10),ImGuiCond_Always);ImGui::SetNextWindowBgAlpha(.5f);
        ImGui::Begin("HUD",0,ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_AlwaysAutoResize);
        ImGui::Text("Frankentracker - Full Skeleton");ImGui::Separator();
        ImGui::Text("FPS:%.1f Frm:%d",io.Framerate,frm);
        for(int i=0;i<5;++i)ImGui::Text("%s pkt:%llu (~%llu/s)",devNames[i],(unsigned long long)pk[i],(unsigned long long)ps[i]);
        ImGui::Separator();
        ImGui::Text("Hip:(%.2f,%.2f,%.2f) LKnee:(%.2f,%.2f,%.2f) LAnkle:(%.2f,%.2f,%.2f)",hip.x,hip.y,hip.z,lknee.pos.x,lknee.pos.y,lknee.pos.z,lankle.pos.x,lankle.pos.y,lankle.pos.z);
        ImGui::Text("RKnee:(%.2f,%.2f,%.2f) RAnkle:(%.2f,%.2f,%.2f)",rknee.pos.x,rknee.pos.y,rknee.pos.z,rankle.pos.x,rankle.pos.y,rankle.pos.z);
        ImGui::Separator();
        if(ImGui::Button("CALIBRATE (Standing Pose)",ImVec2(220,30))){
            for(int d=0;d<5;++d){
                float x=rq[d][0],y=rq[d][1],z=rq[d][2],w=rq[d][3];float m=sqrtf(x*x+y*y+z*z+w*w);if(m>1e-4f){x/=m;y/=m;z/=m;w/=m;}else{x=y=z=0;w=1;}
                calOff[d]=glm::inverse(glm::quat(w,x,y,z));
            }
            std::cout<<"[CALIBRATE] All 5 offsets captured.\n";
        }
        ImGui::Separator();ImGui::TextColored(ImVec4(.5f,.5f,.5f,1),"Click phone to map | L-drag:orbit | ESC:quit");
        ImGui::End();

        ImGui::Render();ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());glfwSwapBuffers(w);
        if(frm%300==0)std::cout<<"[MAIN] Frm "<<frm<<" FPS="<<int(io.Framerate)<<" pkts="<<pk[0]<<" "<<pk[1]<<" "<<pk[2]<<" "<<pk[3]<<" "<<pk[4]<<"\n";
        if(glfwGetKey(w,GLFW_KEY_ESCAPE)==GLFW_PRESS)glfwSetWindowShouldClose(w,GLFW_TRUE);
    }

    std::cout<<"[MAIN] Shutting down...\n";
    ImGui_ImplOpenGL3_Shutdown();ImGui_ImplGlfw_Shutdown();ImGui::DestroyContext();
    glDeleteProgram(shaderP);glDeleteVertexArrays(1,&gridVAO);glDeleteBuffers(1,&gridVBO);glDeleteVertexArrays(1,&axisVAO);glDeleteBuffers(1,&axisVBO);glDeleteVertexArrays(1,&sphVAO);glDeleteBuffers(1,&sphVBO);glDeleteBuffers(1,&sphEBO);glDeleteVertexArrays(1,&cylVAO);glDeleteBuffers(1,&cylVBO);glDeleteBuffers(1,&cylEBO);glDeleteVertexArrays(1,&phoneVAO);glDeleteBuffers(1,&phoneVBO);glDeleteBuffers(1,&phoneEBO);glDeleteVertexArrays(1,&notchVAO);glDeleteBuffers(1,&notchVBO);glDeleteBuffers(1,&notchEBO);
    glfwDestroyWindow(w);glfwTerminate();
    running.store(false);t0.join();t1.join();t2.join();t3.join();t4.join();
    return 0;
}