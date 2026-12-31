// Slopes and hills between source and listener (API 17, src/terrain.cpp).
//   level heights                 = the path without heights
//   an even slope                 = the image source of that plane, computed here
//   a thin ridge without ground   = Kurze & Anderson's formula for a thin screen; Fresnel's knife edge as the upper bound
//   eleven grounds, 50 to 600 m   = tests/ref/terrain.json: Python twin of the model, and a parabolic equation
//                                   (tools/tank_propagation_sound/scripts/terrain_check.py)
//   driving behind a hill         : no clicks, no allocation, time
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <new>

#include "check.hpp"
#include "tanksnd/dsp.hpp"
#include "tanksnd/fft.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/propagation.hpp"

using namespace tanksnd;

static long g_news = 0;
void* operator new(std::size_t n) { ++g_news; if (void* p = std::malloc(n ? n : 1)) return p; throw std::bad_alloc(); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

static const double BAND[] = {63, 125, 250, 500, 1000, 2000, 4000};
static constexpr int NB = 7, SEG = 16384;
using Levels = std::vector<double>;

static std::vector<double> noise(size_t n) {
    std::vector<double> out(n);
    uint64_t s = 7;
    for (double& v : out) { s = s * 6364136223846793005ULL + 1442695040888963407ULL; v = double(s >> 11) / double(1ULL << 53) * 2 - 1; }
    return out;
}
// the four tones of terrain_check.py share a third octave in quarters
static Levels bandLevels(const double* x) {
    static RealFft fft(SEG);
    static std::vector<cplx> X(size_t(SEG / 2 + 1));
    fft.forward(x, X.data());
    Levels out;
    for (double b : BAND) {
        double e = 0;
        for (int i = 1; i < SEG / 2; ++i) { const double f = i * FS / SEG; if (f >= b * std::pow(2.0, -1.0 / 6) && f < b * std::pow(2.0, 1.0 / 6)) e += std::norm(X[size_t(i)]); }
        out.push_back(10 * std::log10(e));
    }
    return out;
}

struct Case { double d = 100, zs = 1.9, zl = 1.6; std::vector<float> h; bool reflection = true, hull = false; std::string ground = "grass"; };
// levels over the free field at the straight distance, air absorption taken out
static Levels level(const PropagationParams& P, const Case& c) {
    static const std::vector<double> all = noise(500 * 256);
    const std::vector<double> x(all.begin(), all.begin() + (90 + std::lround(c.d / 340 * 188)) * 256);
    PropagationPath path;
    path.init(P, {0, 0, c.zs}, "omni");
    PropagationEnv env;
    env.ground = P.groundIndex(c.ground); env.bodyScreen = c.hull; env.reflection = c.reflection;
    path.setEnvironment(env);
    path.setTerrain(c.h.data(), int(c.h.size()));
    const std::array<double, 3> L = {c.d, 0, c.zl};
    path.reset({}, L);
    std::vector<double> y(x.size());
    for (size_t i = 0; i + 256 <= x.size(); i += 256) path.process(x.data() + i, 256, {}, L, y.data() + i);
    const double rise = c.h.empty() ? 0 : double(c.h.back()) - c.h.front(), R = std::hypot(c.d, c.zl + rise - c.zs);
    // the same stretch of the source: delay and latency taken off
    const long from = long(y.size()) - SEG, at = from - PropagationPath::latency() - std::lround(R / prop::soundSpeed(15) * FS);
    const Levels a = bandLevels(y.data() + from), b = bandLevels(x.data() + std::max(at, 0L));
    Levels out;
    for (size_t i = 0; i < NB; ++i) out.push_back(a[i] - b[i] + 20 * std::log10(R) + R * prop::airAlphaDb(BAND[i], 15, 70, 101.325));
    return out;
}
static std::vector<float> ground(double d, const std::function<double(double)>& z, int n = 129) {
    std::vector<float> h;
    for (int i = 0; i < n; ++i) h.push_back(float(z(d * i / (n - 1))));
    return h;
}

int main() {
    const std::string root = TANKSND_ROOT;
    PropagationParams P;
    P.load(Json::load(root + "/data/propagation.json"));
    const double c = prop::soundSpeed(15), floorDb = -P.maxDb;
    auto floored = [&](double v) { return 10 * std::log10(std::pow(10.0, v / 10) + std::pow(10.0, floorDb / 10)); };

    // ---- level ground, and a slope as seen from a tank that stands on it
    double e = 0;
    for (double d : {11.0, 100.0, 600.0}) for (bool hull : {false, true}) {
        Case k; k.d = d; k.hull = hull; k.zl = d < 20 ? 4 : 1.6;
        const Levels a = level(P, k);
        k.h = {5.f, 5.f};
        const Levels b = level(P, k);
        for (size_t i = 0; i < NB; ++i) e = std::max(e, std::fabs(a[i] - b[i]));
    }
    REPORT("level heights against no heights, 11 to 600 m: at most %.3f dB", e);
    CHECK(e < 0.1, "level ground changes nothing");

    // ---- even slopes: image source by hand
    e = 0;
    for (double slope : {-0.3, 0.1, 0.3}) for (double d : {30.0, 150.0, 500.0}) for (const char* g : {"grass", "concrete"}) {
        Case k; k.d = d; k.ground = g;
        k.h = ground(d, [&](double x) { return slope * x; });
        const Levels a = level(P, k);
        const double n = std::sqrt(1 + slope * slope), zs = k.zs / n, zl = k.zl / n, R1 = std::hypot(d, slope * d + k.zl - k.zs), R2 = std::sqrt(R1 * R1 + 4 * zs * zl);
        const auto& G = P.grounds[size_t(P.groundIndex(g))];
        for (size_t i = 0; i < 5; ++i) {
            double en = 0;
            for (int q = 0; q < 64; ++q) {
                const double f = BAND[i] * std::pow(2.0, (q + 0.5) / 192 - 1.0 / 6);
                const cplx Q = prop::groundQ(f, (zs + zl) / R2, R2, G.sigma, G.layerM, c);
                en += std::norm(1.0 + Q * (R1 / R2) * std::polar(1.0, -2 * PI * f * (R2 - R1) / c)) / 64;
            }
            e = std::max(e, std::fabs(floored(a[i]) - floored(10 * std::log10(en))));
        }
    }
    REPORT("even slopes of -30, 10, 30 %%, 30 to 500 m, grass and concrete, against the image source: at most %.2f dB", e);
    CHECK(e < 1.5, "even slope");

    // ---- thin ridge, no reflections
    double lo = 1e9, hi = -1e9;
    for (double top : {3.0, 6.0, 12.0}) {
        Case k; k.d = 128; k.reflection = false;
        k.h = ground(k.d, [&](double x) { return x == 64 ? top : 0.0; });
        const Levels a = level(P, k);
        const double hid = 2 * top * top * 128 / (64.0 * 64);        // times f / c: how far the ridge stands out of the line of the feet
        const double delta = std::hypot(64, top - k.zs) + std::hypot(64, top - k.zl) - std::hypot(k.d, k.zs - k.zl);
        for (size_t i = 0; i < 5; ++i) {
            const double N = 2 * delta * BAND[i] / c, v = std::sqrt(2 * PI * N), w = std::sqrt(2 * N) - 0.1;
            const double screen = 5 + 20 * std::log10(v / std::tanh(v)), knife = 6.9 + 20 * std::log10(std::sqrt(w * w + 1) + w);
            REPORT("  thin ridge %4.1f m, %4.0f Hz, N = %5.2f: %5.1f dB (screen %5.1f, knife edge %5.1f)", top, BAND[i], N, a[i], screen, knife);
            if (screen > 17 || hid * BAND[i] / c < 4) continue;     // the floor; a bump on the ground rather than a ridge
            lo = std::min(lo, -a[i] - screen); hi = std::max(hi, -a[i] - knife);
        }
    }
    CHECK(lo > -1.5 && hi < 1.5, "thin ridge between the two formulas: %.1f under the screen, %.1f over the knife edge", lo, hi);

    // ---- grounds against the Python twin and the parabolic equation
    {
        const Json T = Json::load(root + "/tests/ref/terrain.json");
        const auto zl = T["listeners"].numArray();
        double sq = 0, twin = 0, tw2 = 0;
        int n = 0;
        for (size_t q = 0; q < T["cases"].size(); ++q) {
            const Json& J = T["cases"][q];
            Case k; k.d = J["distance"].num(); k.zs = T["source"].num(); k.zl = zl[size_t(J["listener"].num())];
            for (double v : J["heights"].numArray()) k.h.push_back(float(v));
            const Levels a = level(P, k);
            const auto pe = J["pe"].numArray(), mo = J["model"].numArray();
            for (size_t i = 0; i < pe.size(); ++i, ++n) {
                const double d = floored(a[i]) - floored(pe[i]), t = floored(a[i]) - floored(mo[i]);
                sq += d * d; tw2 += t * t;
                if (std::fabs(t) > twin) { twin = std::fabs(t); if (t > 1.5 || t < -1.5) REPORT("  %s %g m, %.0f Hz: %.1f, Python %.1f, reference %.1f", J["ground"].str().c_str(), k.d, BAND[i], a[i], mo[i], pe[i]); }
            }
        }
        REPORT("%d bands on 11 grounds: %.2f dB rms from the Python twin (at most %.2f), %.2f dB rms from the parabolic equation", n, std::sqrt(tw2 / n), twin, std::sqrt(sq / n));
        CHECK(std::sqrt(tw2 / n) < 0.5, "Python twin");
        CHECK(std::sqrt(sq / n) < 4.0, "parabolic equation");
    }

    // ---- camera close behind on uneven ground
    {
        Case k; k.d = 11; k.zl = 4; k.hull = true;
        const Levels a = level(P, k);
        k.h = ground(k.d, [](double x) { return 0.15 * std::sin(x * 0.9); });
        const Levels b = level(P, k);
        double w = 0;
        for (size_t i = 0; i < NB; ++i) w = std::max(w, std::fabs(a[i] - b[i]));
        REPORT("camera 11 m behind, ground +-15 cm: at most %.1f dB in a third octave", w);
        CHECK(w < 3, "small at the camera");
    }

    // ---- passing behind a hill at 10 m/s, heights new at every block / at 10 Hz: a 200 Hz hum stays a hum
    for (int every : {0, 1, 19}) {
        PropagationPath path;
        path.init(P, {0, 0, 1.9}, "omni");
        auto hill = [](double x, double y) { return 12 * std::exp(-(x - 100) * (x - 100) / 900 - (y - 60) * (y - 60) / 1600); };
        auto at = [](double t) { return std::array<double, 3>{220, 10 * t, 1.7}; };
        std::vector<float> h(129);
        auto look = [&](double t) { const auto L = at(t); for (int i = 0; i <= 128; ++i) h[size_t(i)] = float(hill(L[0] * i / 128, L[1] * i / 128)); path.setTerrain(h.data(), 129); };
        if (every) look(0);
        path.reset({}, at(0));
        double x[256], y[256], s1 = 0, s2 = 0, most = 0, whole = 0, least = 1e9, loud = 0;
        const int blocks = 10 * 188;
        const long news = g_news;
        const auto t0 = std::chrono::steady_clock::now();
        for (int b = 0; b < blocks; ++b) {
            for (int i = 0; i < 256; ++i) x[i] = std::sin(2 * PI * 200 * (b * 256 + i) / FS);
            const double t = (b + 1) * 256 / FS;
            if (every && b % every == 0) look(t);
            path.process(x, 256, {}, at(t), y);
            double en = 0;
            for (double v : y) { const double q = v - 2 * std::cos(2 * PI * 200 / FS) * s1 + s2; s2 = s1; s1 = v; if (b > 250) most = std::max(most, std::fabs(q)); en += v * v; }
            if (b > 250) { whole = std::max(whole, en); const double l = std::sqrt(en / 128); least = std::min(least, l); loud = std::max(loud, l); }
        }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / blocks;
        REPORT("passing behind a hill, heights every %2d blocks: level falls by %4.1f dB, largest break in the hum %.1e of its peak, %.3f ms a block, %ld allocations",
               every, 20 * std::log10(loud / least), most / std::sqrt(whole / 128), ms, g_news - news);
        CHECK(most / std::sqrt(whole / 128) < 1e-3, "no clicks");
        CHECK(g_news == news, "no allocation");
    }
    return finish("test_terrain");
}
