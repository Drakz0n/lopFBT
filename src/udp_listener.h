#pragma once

#include <atomic>
#include <cstdint>

// ─── Dual-device quaternion state ──────────────────────────────────────────
// Device 0 = Thigh (Samsung S23 Ultra, port 6969)
extern std::atomic<float> qX0, qY0, qZ0, qW0;
extern std::atomic<uint64_t> packetCount0;

// Device 1 = Shin (Samsung S20, port 6970)
extern std::atomic<float> qX1, qY1, qZ1, qW1;
extern std::atomic<uint64_t> packetCount1;

// Shutdown signal (shared)
extern std::atomic<bool> running;

// Disable Windows console Quick Edit mode
void init_console();

// Background UDP listeners (non-blocking, independent sockets)
void udp_listener_thigh();   // binds :6969
void udp_listener_shin();    // binds :6970