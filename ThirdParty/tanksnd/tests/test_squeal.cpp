// Squeal of the tracks (API 18, src/squeal.cpp).
//   one mode: grows or dies as the linear theory says, then swings about as fast as it slides
//   one contact, many modes: tests/ref/squeal.json, the same equations with much shorter steps (squeal_check.py)
//   one track: dry, wet and mud, straight and turning, standing; no allocation, time
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <new>
#include <string>

#include "check.hpp"
#include "tanksnd/fft.hpp"
#include "tanksnd/propagation.hpp"
#include "tanksnd/squeal.hpp"

using namespace tanksnd;

static long g_news = 0;
void* operator new(std::size_t n) { ++g_news; if (void* p = std::malloc(n ? n : 1)) return p; throw std::bad_alloc(); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

static std::vector<double> run(SquealContact& c, const FallingFriction& mu, double N, double v0, double seconds) {
    std::vector<double> out(size_t(seconds * FS), 0.0), n(BLOCK, N), v(BLOCK, v0);
    for (size_t i = 0; i + BLOCK <= out.size(); i += BLOCK) c.process(mu, 1.0, n.data(), v.data(), BLOCK, 1.0, &out[i]);
    return out;
}
static double rmsOf(const std::vector<double>& x, size_t from, size_t to) {
    double e = 0;
    for (size_t i = from; i < to; ++i) e += x[i] * x[i];
    return std::sqrt(e / double(to - from));
}

int main() {
    const std::string root = TANKSND_ROOT;
    FallingFriction mu;
    // ---- one mode: growth rate of a small swing = (N g^2 |mu'| - eta w) / 2
    for (double N : {400.0, 1500.0, 4000.0}) {
        const double v0 = 0.2, f = 1000, eta = 0.02, g = 0.3;
        SquealContact c;
        c.init({{f, eta, g, 1.0}});
        run(c, mu, N, v0, 0.01);                                                     // the start gives it a push
        const double rate = (-N * g * g * mu.slope(v0, 1) - eta * 2 * PI * f) / 2;
        SquealContact d;
        d.init({{f, eta, g, 1.0}});
        const auto x = run(d, mu, N, v0, 3.0);
        const double end = rmsOf(x, x.size() - 24064, x.size() - 64) * g * std::sqrt(2.0);
        REPORT("one mode, %4.0f N: linear rate %6.1f 1/s, swings %.4f m/s against %.2f m/s of sliding", N, rate, end, v0);
        CHECK((rate > 0) == (end > 0.05 * v0), "grows only with a positive rate");
        if (rate > 0) CHECK(end > 0.9 * v0 && end < 1.6 * v0, "swings as fast as it slides");
        if (rate < 0) {
            const double had = rmsOf(x, 2400, 4800) / rmsOf(x, 7200, 9600), want = std::exp(-rate * 0.1);
            CHECK(std::fabs(std::log(had / want)) < 0.15 * std::log(want), "dies as fast as it should: %.2f against %.2f", had, want);
        }
    }
    // ---- many modes against the fine solution
    {
        const Json J = Json::load(root + "/tests/ref/squeal.json");
        for (size_t k = 0; k < J["cases"].size(); ++k) {
            const Json& C = J["cases"][k];
            const auto f = C["f"].numArray(), e = C["eta"].numArray(), g = C["gain"].numArray();
            std::vector<SquealContact::Mode> m;
            for (size_t i = 0; i < f.size(); ++i) m.push_back({f[i], e[i], g[i], 1.0});
            SquealContact c;
            c.init(m);
            const auto x = run(c, mu, C["N"].num(), C["v0"].num(), 1.0);
            const double rms = rmsOf(x, 24000, 47800), want = C["rms"].num(), off = 20 * std::log10((rms + 1e-5) / (want + 1e-5));
            RealFft fft(16384);
            std::vector<cplx> X(8193);
            fft.forward(&x[30000], X.data());
            double a = 0, b = 0;
            for (int i = 1; i < 8192; ++i) { a += std::norm(X[size_t(i)]) * i * FS / 16384; b += std::norm(X[size_t(i)]); }
            REPORT("%-15s %6.0f N %.2f m/s: %.2e m/s, %+.1f dB from the fine solution, centre %4.0f Hz (%4.0f)",
                   C["point"].str().c_str(), C["N"].num(), C["v0"].num(), rms, off, a / b, C["centre"].num());
            CHECK(std::fabs(off) < 3, "level");
        }
    }
    // ---- one track
    const Json T = Json::load(root + "/data/track.json");
    auto track = [&](TrackSqueal::State st, double v0, double v1, double yaw, double pull, double seconds = 4, bool steady = true, uint64_t seed = 3) {
        TrackSqueal t;
        t.init(T, 0, seed);
        t.setPatches(!steady);
        t.set(st, 0);
        std::vector<float> o[TrackSqueal::PLACES];
        float* out[TrackSqueal::PLACES];
        for (auto& x : o) x.assign(BLOCK, 0.f);
        for (int p = 0; p < TrackSqueal::PLACES; ++p) out[p] = o[p].data();
        std::vector<double> v(BLOCK);
        const int blocks = int(seconds * FS / BLOCK);
        double e = 0;
        const long before = g_news;
        const auto t0 = std::chrono::steady_clock::now();
        for (int b = 0; b < blocks; ++b) {
            for (auto& x : o) std::fill(x.begin(), x.end(), 0.f);
            for (int k = 0; k < BLOCK; ++k) v[size_t(k)] = v0 + (v1 - v0) * std::min((b + double(k) / BLOCK) / (blocks * 0.5), 1.0);
            TrackSqueal::Input in;
            in.speed = v.data(); in.yawRate = yaw; in.pull = pull;
            t.process(in, BLOCK, out);
            if (b >= blocks * 3 / 4) for (const auto& x : o) for (float y : x) e += double(y) * y;
        }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / blocks;
        CHECK(g_news == before, "no allocation");
        const double L = 10 * std::log10(e / (double(blocks) / 4 * BLOCK) / 4e-10 + 1e-3);
        REPORT("%s, %4.1f km/h, yaw %.1f rad/s, pull %5.0f N: %5.1f dB at 1 m, %.3f ms a block", st == TrackSqueal::Dry ? "dry" : st == TrackSqueal::Wet ? "wet" : st == TrackSqueal::Mud ? "mud" : "off", v1 * 3.6, yaw, pull, L, ms);
        return L;
    };
    const double straight = track(TrackSqueal::Dry, 2.78, 2.78, 0, 12000), fast = track(TrackSqueal::Dry, 7.5, 7.5, 0, 14000), turn = track(TrackSqueal::Dry, 0.8, 0.8, 0.25, 25000);
    const double wet = track(TrackSqueal::Wet, 0.8, 0.8, 0.25, 25000), mud = track(TrackSqueal::Mud, 0.8, 0.8, 0.25, 25000);
    CHECK(turn > straight && straight > 60, "loudest when turning");
    CHECK(fast < turn, "less when fast");
    CHECK(wet < turn - 3 && mud < turn - 25, "water and mud take it away");
    CHECK(track(TrackSqueal::Off, 0.8, 0.8, 0.25, 25000) < 0, "off is silent");
    CHECK(track(TrackSqueal::Dry, 1, 0, 0, 0) < 20, "silent when it stands");
    // ---- it comes and goes (API 19): one track in the turn, 30 s, level of every 50 ms
    {
        double depth[2] = {}, mean[2] = {};
        for (int steady = 0; steady < 2; ++steady) {
            TrackSqueal t;
            t.init(T, 0, 3);
            t.setPatches(!steady);
            t.set(TrackSqueal::Dry, 0);
            std::vector<float> o[TrackSqueal::PLACES];
            float* out[TrackSqueal::PLACES];
            for (int p = 0; p < TrackSqueal::PLACES; ++p) { o[p].assign(BLOCK, 0.f); out[p] = o[p].data(); }
            const std::vector<double> v(BLOCK, 0.7);
            TrackSqueal::Input in;
            in.speed = v.data(); in.yawRate = 0.19; in.pull = 25000;
            std::vector<double> level;
            double e = 0, all = 0;
            for (int b = 0; b < 5600; ++b) {
                for (auto& x : o) std::fill(x.begin(), x.end(), 0.f);
                t.process(in, BLOCK, out);
                if (b < 200) continue;
                for (int k = 0; k < BLOCK; ++k) { double p = 0; for (const auto& x : o) p += x[size_t(k)]; e += p * p; }
                if (b % 9 == 8) { level.push_back(10 * std::log10(e / (9 * BLOCK) / 4e-10 + 1e-3)); all += e; e = 0; }
            }
            std::sort(level.begin(), level.end());
            depth[steady] = level[level.size() * 95 / 100] - level[level.size() / 5];
            mean[steady] = 10 * std::log10(all / double(level.size() * 9 * BLOCK) / 4e-10);
            REPORT("%s: %.1f dB on average, %.1f dB between the loud and the quiet moments", steady ? "steady" : "in patches", mean[steady], depth[steady]);
        }
        CHECK(depth[0] > 2 * depth[1] && depth[0] > 5, "comes and goes");
        CHECK(mean[0] < mean[1] - 3 && mean[0] > mean[1] - 13, "less on average");
    }
    return finish("test_squeal");
}
