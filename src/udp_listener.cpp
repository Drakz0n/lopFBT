// UDP listener — 5-device non-blocking I/O
#include "udp_listener.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <windows.h>
#include <chrono>
#include <iostream>
#include <cstring>
#include <thread>

std::atomic<float> qX0{0},qY0{0},qZ0{0},qW0{1}, qX1{0},qY1{0},qZ1{0},qW1{1},
                  qX2{0},qY2{0},qZ2{0},qW2{1}, qX3{0},qY3{0},qZ3{0},qW3{1},
                  qX4{0},qY4{0},qZ4{0},qW4{1};
std::atomic<uint64_t> pkt0{0},pkt1{0},pkt2{0},pkt3{0},pkt4{0};
std::atomic<bool> running{true};

void init_console() {
#ifdef _WIN32
    HANDLE h=GetStdHandle(STD_INPUT_HANDLE);
    if(h!=INVALID_HANDLE_VALUE){DWORD m;if(GetConsoleMode(h,&m))SetConsoleMode(h,m&~ENABLE_QUICK_EDIT_MODE);}
#endif
}

static void listen_port(unsigned short port,
    std::atomic<float>&ox,std::atomic<float>&oy,std::atomic<float>&oz,std::atomic<float>&ow,
    std::atomic<uint64_t>&op,const char*label)
{
    WSADATA wsa;if(WSAStartup(MAKEWORD(2,2),&wsa)){std::cerr<<"[UDP:"<<label<<"] WSAStartup fail\n";return;}
    SOCKET s=socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
    if(s==INVALID_SOCKET){std::cerr<<"[UDP:"<<label<<"] socket fail:"<<WSAGetLastError()<<"\n";WSACleanup();return;}
    u_long nb=1;ioctlsocket(s,FIONBIO,&nb);
    sockaddr_in a{};a.sin_family=AF_INET;a.sin_port=htons(port);a.sin_addr.s_addr=INADDR_ANY;
    if(bind(s,(sockaddr*)&a,sizeof(a))==SOCKET_ERROR){std::cerr<<"[UDP:"<<label<<"] bind "<<port<<" fail:"<<WSAGetLastError()<<"\n";closesocket(s);WSACleanup();return;}
    std::cout<<"[UDP:"<<label<<"] Listening port "<<port<<"\n";
    char buf[1024];sockaddr_in c{};int cl=sizeof(c);bool warned=false;
    while(running.load(std::memory_order_relaxed)){
        fd_set rs;FD_ZERO(&rs);FD_SET(s,&rs);timeval tv{0,100000};
        int sel=select(0,&rs,nullptr,nullptr,&tv);
        if(sel==SOCKET_ERROR){std::cerr<<"[UDP:"<<label<<"] select err:"<<WSAGetLastError()<<"\n";continue;}
        if(sel==0)continue;
        int bytes=recvfrom(s,buf,sizeof(buf),0,(sockaddr*)&c,&cl);
        if(bytes==SOCKET_ERROR){int e=WSAGetLastError();
            if(e==WSAEWOULDBLOCK){std::this_thread::sleep_for(std::chrono::milliseconds(1));continue;}
            if(e==WSAEMSGSIZE){bytes=(int)sizeof(buf);}else{std::cerr<<"[UDP:"<<label<<"] recvfrom err:"<<e<<"\n";continue;}}
        if(bytes<16)continue;
        if(bytes!=16&&!warned){std::cout<<"[UDP:"<<label<<"] pkt size="<<bytes<<" (expected 16)\n";warned=true;}
        float in[4];std::memcpy(in,buf,16);
        ox.store(in[0],std::memory_order_relaxed);oy.store(in[1],std::memory_order_relaxed);
        oz.store(in[2],std::memory_order_relaxed);ow.store(in[3],std::memory_order_relaxed);
        op.fetch_add(1,std::memory_order_relaxed);
    }
    closesocket(s);WSACleanup();
    std::cout<<"[UDP:"<<label<<"] Done. pkts="<<op.load()<<"\n";
}

void udp_hips()  {listen_port(6969,qX0,qY0,qZ0,qW0,pkt0,"Hips");}
void udp_lthigh(){listen_port(6970,qX1,qY1,qZ1,qW1,pkt1,"LThigh");}
void udp_rthigh(){listen_port(6971,qX2,qY2,qZ2,qW2,pkt2,"RThigh");}
void udp_lshin() {listen_port(6972,qX3,qY3,qZ3,qW3,pkt3,"LShin");}
void udp_rshin() {listen_port(6973,qX4,qY4,qZ4,qW4,pkt4,"RShin");}