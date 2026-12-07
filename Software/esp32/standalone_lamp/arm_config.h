#pragma once

#include <array>

namespace lamp {
using Raw = std::array<int, 4>;
using Angles = std::array<float, 4>;

// Snapshot of config/arm.json, workspace.json and tracking-surface.json.
constexpr Raw nominalHome{2048, 2085, 2078, 1282};
inline Raw home=nominalHome;
constexpr Raw minimum{1024, 1061, 1078, 235};
constexpr Raw maximum{3072, 3034, 3030, 2347};
constexpr Raw sign{-1, -1, -1, 1};
constexpr Angles geometricZero{0, 90, 0, 0};
constexpr float links[]{149.91f, 120.25f, 58.96f};
constexpr int counts = 4096;
constexpr float shoulderHeight = 100.f;
constexpr float tableZ = 0.f;
constexpr float floorClearance = 10.f;
constexpr float linkClearance = 10.f;
constexpr float tableRadius = 450.f;
constexpr float sphereRadius = 450.f;
constexpr float deskDistance = 300.f;
constexpr float sphereDistance = 300.f;
constexpr float deskTilt = 45.f;
constexpr float deskBeamAzimuth = 0.f;
constexpr int speedRaw = 455;
constexpr int acceleration = 10;
}  // namespace lamp
