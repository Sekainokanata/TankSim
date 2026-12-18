// Tiny test helpers (no framework needed).
#pragma once
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) { ++g_pass; } else { ++g_fail; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
#define REPORT(...) do { std::printf(__VA_ARGS__); std::printf("\n"); } while (0)

// max |a-b| / max|b|
inline double relErr(const std::vector<double>& a, const std::vector<double>& b) {
    double m = 0, d = 0;
    size_t n = a.size() < b.size() ? a.size() : b.size();
    for (size_t i = 0; i < n; ++i) { m = std::fmax(m, std::fabs(b[i])); d = std::fmax(d, std::fabs(a[i] - b[i])); }
    if (a.size() != b.size()) return 1e9;
    return m > 0 ? d / m : d;
}
inline int finish(const char* name) {
    std::printf("%s: %d passed, %d failed\n", name, g_pass, g_fail);
    return g_fail ? 1 : 0;
}
