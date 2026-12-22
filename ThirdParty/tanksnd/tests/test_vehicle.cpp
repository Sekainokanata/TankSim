// The whole vehicle (tanksnd_vehicle_*): sounds outside and inside, the fan stage goes to both parts,
// three frames give the same samples as one, no allocation while running.
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <string>
#include <vector>

#include "check.hpp"
#include "tanksnd/tanksnd_c.h"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"   // replaced global new/delete below
#endif
static std::atomic<long> g_allocs{0};
void* operator new(std::size_t n) {
    ++g_allocs;
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

constexpr int N = TANKSND_BLOCK;

// stands in for the host's engine: a 12-cylinder-like buzz at the drivetrain's speed
struct Host {
    double ph = 0;
    std::vector<float> a = std::vector<float>(N), b = std::vector<float>(N), c = std::vector<float>(N);
    void run(const double* omega) {
        for (int k = 0; k < N; ++k) {
            ph = std::fmod(ph + omega[k] * 3 / 48000, 6.283185307179586);
            a[size_t(k)] = float(2 * std::sin(ph)); b[size_t(k)] = float(2 * std::sin(ph + 1)); c[size_t(k)] = float(0.1 * std::sin(2 * ph));
        }
    }
};
static double rms(const std::vector<float>& x, size_t from) {
    double e = 0;
    for (size_t i = from; i < x.size(); ++i) e += double(x[i]) * x[i];
    return std::sqrt(e / double(x.size() - from));
}

int main() {
    char err[256] = "";
    const std::string root = TANKSND_ROOT;
    tanksnd_data* D = tanksnd_data_load((root + "/data").c_str(), err, sizeof err);
    CHECK(D != nullptr, "data load: %s", err);
    if (!D) return finish("test_vehicle");
    tanksnd_vehicle* V = tanksnd_vehicle_create(D, 1, 1500, 7, err, sizeof err);
    tanksnd_vehicle* W = tanksnd_vehicle_create(D, 1, 1500, 7, err, sizeof err);
    CHECK(V && W, "create: %s", err);
    if (!V || !W) return finish("test_vehicle");
    CHECK(tanksnd_vehicle_create(nullptr, 0, 800, 1, err, sizeof err) == nullptr && err[0], "error is reported");
    CHECK(tanksnd_vehicle_emitter_count(V) >= 15, "emitters %d", tanksnd_vehicle_emitter_count(V));

    tanksnd_vehicle_input in{};
    in.driver.throttle = 0.5;
    tanksnd_vehicle_listener out{};
    out.pos[1] = 10; out.pos[2] = 1.6; out.left[0] = 1;          // 10 m to the left, looking at the tank
    const int NB = 380;
    std::vector<float> yl(size_t(NB * N)), yr(yl.size()), zl(yl.size()), zr(yl.size());
    Host h, h3[3];
    // one frame, in turn
    const long a0 = g_allocs.load();
    for (int b = 0; b < NB; ++b) {
        if (b == 200) tanksnd_vehicle_set_fan_stage(V, 2);
        tanksnd_vehicle_begin(V, 0, &in);
        h.run(tanksnd_vehicle_engine_omega(V, 0));
        tanksnd_vehicle_render(V, 0, h.a.data(), h.b.data(), h.c.data(), &out, &yl[size_t(b * N)], &yr[size_t(b * N)]);
    }
    const long al = g_allocs.load() - a0;
    CHECK(al == 0, "no allocation while running (%ld)", al);
    CHECK(tanksnd_vehicle_fan_stage(V) == 2 && tanksnd_drivetrain_fan_stage(tanksnd_vehicle_drivetrain(V)) == 2,
          "the fan stage reaches the drivetrain and the fans");
    // three frames in flight: render is two blocks behind begin
    double ph = 0;
    for (int b = 0; b < NB + 2; ++b) {
        if (b == 200) tanksnd_vehicle_set_fan_stage(W, 2);
        if (b < NB) tanksnd_vehicle_begin(W, b % 3, &in);
        if (b >= 1 && b <= NB) {
            Host& q = h3[(b - 1) % 3];
            q.ph = ph; q.run(tanksnd_vehicle_engine_omega(W, (b - 1) % 3)); ph = q.ph;
        }
        if (b >= 2) {
            const int f = (b - 2) % 3;
            tanksnd_vehicle_render(W, f, h3[f].a.data(), h3[f].b.data(), h3[f].c.data(), &out, &zl[size_t((b - 2) * N)], &zr[size_t((b - 2) * N)]);
        }
    }
    CHECK(std::memcmp(yl.data(), zl.data(), yl.size() * 4) == 0 && std::memcmp(yr.data(), zr.data(), yr.size() * 4) == 0,
          "three frames give the same samples as one");
    bool fin = true;
    for (float x : yl) fin = fin && std::isfinite(x);
    REPORT("outside at 10 m: left %.3g Pa, right %.3g Pa", rms(yl, 24000), rms(yr, 24000));
    CHECK(fin && rms(yl, 24000) > 0.01 && rms(yl, 24000) < 20, "outside level");

    // the head: the nearer ear is louder and earlier with the tank on the left side
    {
        out.left[0] = 0; out.left[1] = -1;                          // looking backwards: the tank is on the left ear's side
        std::vector<float> l(size_t(100 * N)), r(l.size());
        for (int b = 0; b < 100; ++b) {
            tanksnd_vehicle_begin(V, 0, &in);
            h.run(tanksnd_vehicle_engine_omega(V, 0));
            tanksnd_vehicle_render(V, 0, h.a.data(), h.b.data(), h.c.data(), &out, &l[size_t(b * N)], &r[size_t(b * N)]);
        }
        CHECK(rms(l, 5000) > 1.1 * rms(r, 5000), "the ear on the tank's side is louder (%.3g / %.3g)", rms(l, 5000), rms(r, 5000));
    }

    // inside without a bank stays outside; the forces are there for the interior's points
    {
        out.inside = 1;
        std::vector<float> l(N), r(N);
        tanksnd_vehicle_begin(V, 0, &in);
        h.run(tanksnd_vehicle_engine_omega(V, 0));
        tanksnd_vehicle_render(V, 0, h.a.data(), h.b.data(), h.c.data(), &out, l.data(), r.data());
        CHECK(rms(l, 0) > 0, "no interior: the outdoor sound goes on");
        CHECK(tanksnd_vehicle_interior_dry(V, "arm1_L") && tanksnd_vehicle_interior_dry(V, "engine_mount_fw0")
              && !tanksnd_vehicle_interior_dry(V, "nonsense"), "interior points");
    }
    tanksnd_vehicle_destroy(V);
    tanksnd_vehicle_destroy(W);
    tanksnd_data_free(D);
    return finish("test_vehicle");
}
