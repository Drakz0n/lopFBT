// UDP listener — dual-device, non-blocking I/O
#include "udp_listener.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX

#include <winsock2.h>
#include <windows.h>

#include <chrono>
#include <iostream>
#include <cstring>
#include <thread>

// ─── Global state definitions ───────────────────────────────────────────────
// Device 0 — Thigh (port 6969)
std::atomic<float>  qX0{0.0f}, qY0{0.0f}, qZ0{0.0f}, qW0{1.0f};
std::atomic<uint64_t> packetCount0{0};

// Device 1 — Shin (port 6970)
std::atomic<float>  qX1{0.0f}, qY1{0.0f}, qZ1{0.0f}, qW1{1.0f};
std::atomic<uint64_t> packetCount1{0};

// Shared shutdown
std::atomic<bool> running{true};

// ─── Console helper ─────────────────────────────────────────────────────────
void init_console() {
#ifdef _WIN32
    HANDLE hStdin = GetStdHandle(STD_INPUT_HANDLE);
    if (hStdin != INVALID_HANDLE_VALUE) {
        DWORD mode;
        if (GetConsoleMode(hStdin, &mode)) {
            SetConsoleMode(hStdin, mode & ~ENABLE_QUICK_EDIT_MODE);
        }
    }
#endif
}

// ─── Single-device listener (internal helper) ──────────────────────────────
static void listen_on_port(
    unsigned short port,
    std::atomic<float>&  outX, std::atomic<float>&  outY,
    std::atomic<float>&  outZ, std::atomic<float>&  outW,
    std::atomic<uint64_t>& outPkt,
    const char* label)
{
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2,2), &wsa) != 0) {
        std::cerr << "[UDP:" << label << "] WSAStartup failed" << std::endl;
        return;
    }

    SOCKET sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock == INVALID_SOCKET) {
        std::cerr << "[UDP:" << label << "] socket() failed: " << WSAGetLastError() << std::endl;
        WSACleanup();
        return;
    }

    // Non-blocking
    u_long nb = 1;
    if (ioctlsocket(sock, FIONBIO, &nb) == SOCKET_ERROR) {
        std::cerr << "[UDP:" << label << "] ioctlsocket(FIONBIO) failed: " << WSAGetLastError() << std::endl;
        closesocket(sock);
        WSACleanup();
        return;
    }

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(port);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR) {
        std::cerr << "[UDP:" << label << "] bind(" << port << ") failed: " << WSAGetLastError() << std::endl;
        closesocket(sock);
        WSACleanup();
        return;
    }

    std::cout << "[UDP:" << label << "] Listening on port " << port << " (non-blocking)" << std::endl;

    char       buf[1024];
    sockaddr_in client{};
    int         clientLen = sizeof(client);
    bool        sizeWarned = false;

    while (running.load(std::memory_order_relaxed)) {
        fd_set readSet;
        FD_ZERO(&readSet);
        FD_SET(sock, &readSet);

        timeval tv;
        tv.tv_sec  = 0;
        tv.tv_usec = 100 * 1000;  // 100 ms

        int sel = select(0, &readSet, nullptr, nullptr, &tv);
        if (sel == SOCKET_ERROR) {
            std::cerr << "[UDP:" << label << "] select() error: " << WSAGetLastError() << std::endl;
            continue;
        }
        if (sel == 0) continue;  // timeout, loop

        int bytes = recvfrom(sock, buf, sizeof(buf), 0,
                             reinterpret_cast<sockaddr*>(&client), &clientLen);
        if (bytes == SOCKET_ERROR) {
            int err = WSAGetLastError();
            if (err == WSAEWOULDBLOCK) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            // WSAEMSGSIZE (10040): datagram larger than buffer, but truncated data is valid
            if (err == WSAEMSGSIZE) {
                bytes = static_cast<int>(sizeof(buf)); // read what we could
            } else {
                std::cerr << "[UDP:" << label << "] recvfrom error: " << err << std::endl;
                continue;
            }
        }

        if (bytes < 16) continue;   // too small to contain a quaternion

        if (bytes != 16 && !sizeWarned) {
            std::cout << "[UDP:" << label << "] Packet size is " << bytes
                      << " bytes (expected 16). Reading first 16 as quaternion." << std::endl;
            sizeWarned = true;
        }

        float incoming[4];
        std::memcpy(incoming, buf, sizeof(incoming));

        outX.store(incoming[0], std::memory_order_relaxed);
        outY.store(incoming[1], std::memory_order_relaxed);
        outZ.store(incoming[2], std::memory_order_relaxed);
        outW.store(incoming[3], std::memory_order_relaxed);

        outPkt.fetch_add(1, std::memory_order_relaxed);
    }

    closesocket(sock);
    WSACleanup();
    std::cout << "[UDP:" << label << "] Shut down. Packets: " << outPkt.load() << std::endl;
}

// ─── Public entry points ────────────────────────────────────────────────────
void udp_listener_thigh() {
    listen_on_port(6969, qX0, qY0, qZ0, qW0, packetCount0, "Thigh");
}

void udp_listener_shin() {
    listen_on_port(6970, qX1, qY1, qZ1, qW1, packetCount1, "Shin");
}