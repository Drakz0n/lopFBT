#pragma once

#include <atomic>
#include <cstdint>

// ─── 5-device quaternion state ─────────────────────────────────────────────
// Device 0 — Hips/Waist (S23 Ultra, port 6969)
extern std::atomic<float> qX0, qY0, qZ0, qW0;
extern std::atomic<uint64_t> pkt0;

// Device 1 — Left Thigh (Huawei P30 Lite A, port 6970)
extern std::atomic<float> qX1, qY1, qZ1, qW1;
extern std::atomic<uint64_t> pkt1;

// Device 2 — Right Thigh (Xiaomi 12, port 6971)
extern std::atomic<float> qX2, qY2, qZ2, qW2;
extern std::atomic<uint64_t> pkt2;

// Device 3 — Left Shin (Samsung S20, port 6972)
extern std::atomic<float> qX3, qY3, qZ3, qW3;
extern std::atomic<uint64_t> pkt3;

// Device 4 — Right Shin (Galaxy Z Flip 5, port 6973)
extern std::atomic<float> qX4, qY4, qZ4, qW4;
extern std::atomic<uint64_t> pkt4;

// Shutdown signal (shared)
extern std::atomic<bool> running;

void init_console();
void udp_hips();      // :6969
void udp_lthigh();    // :6970
void udp_rthigh();    // :6971
void udp_lshin();     // :6972
void udp_rshin();     // :6973