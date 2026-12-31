// The little of HLSL that UE/TankSim/Shaders/ShotCloud.ush uses, for a C++ compiler.

#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <vector>

struct float2 { float x, y; float2() : x(0), y(0) {} float2(float X, float Y) : x(X), y(Y) {} };
struct float3 { float x, y, z; float3() : x(0), y(0), z(0) {} float3(float X, float Y, float Z) : x(X), y(Y), z(Z) {} };
struct float4 { float x, y, z, w; float4() : x(0), y(0), z(0), w(0) {} float4(float X, float Y, float Z, float W) : x(X), y(Y), z(Z), w(W) {} };
struct int3 { int x, y, z; };

inline float min(float A, float B) { return A < B ? A : B; }
inline float max(float A, float B) { return A > B ? A : B; }
inline int min(int A, int B) { return A < B ? A : B; }
inline int max(int A, int B) { return A > B ? A : B; }
inline float clamp(float X, float A, float B) { return min(max(X, A), B); }
using std::abs;
using std::exp;
using std::floor;
using std::log;
using std::sin;
using std::sqrt;

inline float2 operator+(float2 A, float2 B) { return {A.x + B.x, A.y + B.y}; }
inline float2 operator-(float2 A, float2 B) { return {A.x - B.x, A.y - B.y}; }
inline float2 operator*(float2 A, float B) { return {A.x * B, A.y * B}; }
inline float2 min(float2 A, float2 B) { return {min(A.x, B.x), min(A.y, B.y)}; }
inline float2 max(float2 A, float2 B) { return {max(A.x, B.x), max(A.y, B.y)}; }
inline float3 operator+(float3 A, float3 B) { return {A.x + B.x, A.y + B.y, A.z + B.z}; }
inline float3 operator-(float3 A, float3 B) { return {A.x - B.x, A.y - B.y, A.z - B.z}; }
inline float3 operator*(float3 A, float B) { return {A.x * B, A.y * B, A.z * B}; }
inline float dot(float3 A, float3 B) { return A.x * B.x + A.y * B.y + A.z * B.z; }
inline float length(float3 A) { return std::sqrt(dot(A, A)); }
inline float3 cross(float3 A, float3 B) { return {A.y * B.z - A.z * B.y, A.z * B.x - A.x * B.z, A.x * B.y - A.y * B.x}; }
inline float4 operator+(float4 A, float4 B) { return {A.x + B.x, A.y + B.y, A.z + B.z, A.w + B.w}; }
inline float4 operator-(float4 A, float4 B) { return {A.x - B.x, A.y - B.y, A.z - B.z, A.w - B.w}; }
inline float4 operator*(float4 A, float B) { return {A.x * B, A.y * B, A.z * B, A.w * B}; }
inline float4 min(float4 A, float4 B) { return {min(A.x, B.x), min(A.y, B.y), min(A.z, B.z), min(A.w, B.w)}; }
inline float4 max(float4 A, float4 B) { return {max(A.x, B.x), max(A.y, B.y), max(A.z, B.z), max(A.w, B.w)}; }
template <class T> T lerp(T A, T B, float X) { return A + (B - A) * X; }
inline void InterlockedAdd(int& To, int More) { std::atomic_ref<int>(To).fetch_add(More); }
