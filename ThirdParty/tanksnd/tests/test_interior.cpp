// Interior convolution against the Python render (tools/ref_interior.py, tests/ref/interior/):
// 5 sources at the driver's ears, hatches closed, a fade to open, an input that stops and
// starts again, and the headset filter. Compared per 4096-sample segment (level and
// FFT-binned third-octave bands 50 Hz - 16 kHz) within 0.1 dB, plus the waveform.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <fstream>
#include <new>
#include <thread>
#include <chrono>

#include "check.hpp"
#include "tanksnd/fft.hpp"
#include "tanksnd/interior.hpp"
#include "tanksnd/json.hpp"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
#endif
static std::atomic<long> g_allocs{0};
void* operator new(std::size_t n) {
    ++g_allocs;
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

using namespace tanksnd;

static std::vector<double> lcgNoise(size_t n, uint64_t seed) {
    std::vector<double> v(n);
    uint64_t s = seed;
    for (size_t i = 0; i < n; ++i) {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        v[i] = double(s >> 11) / 9007199254740992.0 * 2.0 - 1.0;
    }
    return v;
}

static std::vector<float> readF32(const std::string& p) {
    std::ifstream f(p, std::ios::binary | std::ios::ate);
    std::vector<float> v(size_t(f.tellg()) / 4);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(v.data()), std::streamsize(v.size() * 4));
    return v;
}

struct Cmp { double seg = 0, band = 0, wave = 0; };

// a, b: [n][2]
static Cmp compare(const std::vector<float>& a, const std::vector<float>& b, size_t n) {
    Cmp c;
    const int L = 4096;
    RealFft f(L);
    std::vector<double> xa(L), xb(L);
    std::vector<std::complex<double>> Xa(L / 2 + 1), Xb(L / 2 + 1);
    double m = 0, d = 0;
    for (size_t i = 0; i < 2 * n; ++i) { m = std::max(m, std::fabs(double(b[i]))); d = std::max(d, std::fabs(double(a[i]) - b[i])); }
    c.wave = d / m;
    double top = 0;
    for (size_t i = 0; i < 2 * n; ++i) top = std::max(top, double(b[i]) * b[i]);
    for (int e = 0; e < 2; ++e)
        for (size_t s0 = 0; s0 + L <= n; s0 += L) {
            double pa = 0, pb = 0;
            for (int i = 0; i < L; ++i) { xa[i] = a[(s0 + i) * 2 + e]; xb[i] = b[(s0 + i) * 2 + e]; pa += xa[i] * xa[i]; pb += xb[i] * xb[i]; }
            if (pb < 1e-12 * top * L) continue;                     // silent segment (gaps)
            c.seg = std::max(c.seg, std::fabs(10 * std::log10(pa / pb)));
            f.forward(xa.data(), Xa.data()); f.forward(xb.data(), Xb.data());
            for (int j = -13; j <= 12; ++j) {
                double fc = 1000 * std::pow(2.0, j / 3.0), lo = fc / std::pow(2.0, 1 / 6.0), hi = fc * std::pow(2.0, 1 / 6.0);
                double qa = 0, qb = 0;
                for (int k = 0; k <= L / 2; ++k) {
                    double fk = k * 48000.0 / L;
                    if (fk >= lo && fk < hi) { qa += std::norm(Xa[k]); qb += std::norm(Xb[k]); }
                }
                if (qb <= 0 || qb < 1e-10 * pb * L) continue;
                c.band = std::max(c.band, std::fabs(10 * std::log10(qa / qb)));
            }
        }
    return c;
}

int main() {
    const std::string dir = std::string(TANKSND_ROOT) + "/tests/ref/interior";
    Json M = Json::load(dir + "/scenes.json");
    const size_t n = size_t(M["n"].num());
    InteriorBank bank;
    bank.load(dir, "driver", {}, false);
    CHECK(bank.repCount() == 5 && bank.stateCount() == 2, "bank: %d reps %d states", bank.repCount(), bank.stateCount());
    CHECK(bank.stage2Partitions() == 14, "14 stage-2 partitions");
    CHECK(bank.repForSource("engine_block") == 3, "source -> rep");
    const int closed = bank.stateIndex("closed"), open = bank.stateIndex("open");
    std::vector<std::vector<float>> sig(5, std::vector<float>(n));
    for (int i = 0; i < 5; ++i) {
        auto x = lcgNoise(n, uint64_t(M["seeds"][size_t(i)].num()));
        for (size_t t = 0; t < n; ++t) sig[size_t(i)][t] = float(M["gains"][size_t(i)].num() * x[t]);
    }
    const int nb = int(n / 256);
    long allocs = 0;
    auto run = [&](const char* scene, InteriorListener& L, auto&& perBlock) {
        std::vector<float> y(2 * n), l(256), r(256);
        for (int k = 0; k < nb; ++k) {
            const long a0 = g_allocs.load();
            perBlock(k);
            L.render(l.data(), r.data());
            allocs += g_allocs.load() - a0;
            for (int t = 0; t < 256; ++t) { y[(size_t(k) * 256 + t) * 2] = l[t]; y[(size_t(k) * 256 + t) * 2 + 1] = r[t]; }
        }
        auto ref = readF32(dir + "/" + M["scenes"][scene]["file"].str());
        Cmp c = compare(y, ref, n);
        REPORT("scene %-8s segment level max %.4f dB, band max %.4f dB, waveform rel err %.2e", scene, c.seg, c.band, c.wave);
        CHECK(c.seg < 0.1 && c.band < 0.1, "%s within 0.1 dB", scene);
        CHECK(c.wave < 1e-4, "%s waveform", scene);
    };
    {
        InteriorListener L; L.init(bank, closed);
        run("base", L, [&](int k) { for (int i = 0; i < 5; ++i) L.addInput(i, &sig[size_t(i)][size_t(k) * 256]); });
    }
    {
        InteriorListener L; L.init(bank, closed);
        run("fade", L, [&](int k) {
            if (k == 100) L.setState(open, 0.3);
            for (int i = 0; i < 5; ++i) L.addInput(i, &sig[size_t(i)][size_t(k) * 256]);
        });
        CHECK(L.state() == open && !L.fading(), "fade ended in open");
    }
    {
        InteriorListener L; L.init(bank, closed);
        run("gaps", L, [&](int k) { if (k < 30 || k >= 360) L.addInput(3, &sig[3][size_t(k) * 256]); });
    }
    {
        InteriorListener L; L.init(bank, closed);
        L.setHeadset(true, 1, false);
        run("headset", L, [&](int k) { for (int i = 0; i < 5; ++i) L.addInput(i, &sig[size_t(i)][size_t(k) * 256]); });
        // hiss alone: level of the intercom noise
        InteriorListener H; H.init(bank, closed);
        H.setHeadset(true, 7, true);
        std::vector<float> l(256), r(256);
        double e = 0; long cnt = 0;
        for (int k = 0; k < 400; ++k) {
            H.render(l.data(), r.data());
            if (k >= 40) for (float v : l) { e += double(v) * v; ++cnt; }
        }
        const double db = 10 * std::log10(e / cnt / 4e-10);
        REPORT("headset hiss alone: %.2f dB (params %.1f dB)", db, bank.hissDb());
        CHECK(std::fabs(db - bank.hissDb()) < 0.5, "hiss level");
    }
    // ---- crew positions (2026-12-18): driver -> commander fade, only the current crew computed
    InteriorBank cmd;
    cmd.load(dir, "commander", {}, false);
    const InteriorBank* crews[2] = {&bank, &cmd};
    {
        InteriorListener L; L.init(crews, 2, 0, closed);
        run("crew", L, [&](int k) {
            if (k == 100) L.setCrew(1, 0.3);
            for (int i = 0; i < 5; ++i) L.addInput(i, &sig[size_t(i)][size_t(k) * 256]);
        });
        CHECK(L.crew() == 1 && L.state() == closed && !L.fading(), "crew fade ended on the commander, closed");
    }
    {   // two crews held, the first only: the same as a one-bank listener (the second costs nothing)
        InteriorListener L; L.init(crews, 2, 0, closed);
        run("base", L, [&](int k) { for (int i = 0; i < 5; ++i) L.addInput(i, &sig[size_t(i)][size_t(k) * 256]); });
    }
    {   // a crew change queued during a hatch fade, then back: ends on (driver, open)
        InteriorListener L; L.init(crews, 2, 0, closed);
        std::vector<float> l(256), r(256);
        for (int k = 0; k < 300; ++k) {
            if (k == 10) L.setState(open, 0.1);
            if (k == 12) L.setCrew(1, 0.1);
            if (k == 14) L.setCrew(0, 0.1);
            for (int i = 0; i < 5; ++i) L.addInput(i, &sig[size_t(i)][size_t(k) * 256]);
            L.render(l.data(), r.data());
        }
        CHECK(L.crew() == 0 && L.state() == open && !L.fading(), "queued: crew %d state %d", L.crew(), L.state());
    }
    {   // silent inputs are skipped and cost nothing; the output is unchanged
        InteriorListener A; A.init(bank, closed);
        InteriorListener B; B.init(bank, closed);
        std::vector<float> zero(256, 0.f), la(256), ra(256), lb(256), rb(256);
        double d = 0, m = 0; int skipped = 0;
        for (int k = 0; k < 200; ++k) {
            A.addInput(3, &sig[3][size_t(k) * 256]);
            B.addInput(3, &sig[3][size_t(k) * 256]);
            for (int i : {0, 1, 2, 4}) B.addInput(i, zero.data());
            A.render(la.data(), ra.data()); B.render(lb.data(), rb.data());
            skipped += B.skippedInputs();
            for (int t = 0; t < 256; ++t) { d = std::max(d, double(std::fabs(la[t] - lb[t]))); m = std::max(m, double(std::fabs(la[t]))); }
        }
        REPORT("silent inputs: %d blocks skipped, output difference %.2e of peak", skipped, d / m);
        CHECK(skipped == 4 * 200 && d == 0.0, "silent inputs skipped, output identical");
    }
    {   // worker thread: the output of the synchronous listener delayed by one block
        InteriorAsync S, T;
        S.init(crews, 2, 0, closed, false);
        T.init(crews, 2, 0, closed, true);
        std::vector<float> ls(256), rs(256), lt(256), rt(256), pl(256, 0.f), pr(256, 0.f);
        double d = 0, m = 0;
        long a0 = g_allocs.load();
        for (int k = 0; k < nb; ++k) {
            if (k == 100) { S.setCrew(1, 0.3); T.setCrew(1, 0.3); }
            if (k == 200) { S.setState(open, 0.3); T.setState(open, 0.3); }
            for (int i = 0; i < 5; ++i) { S.addInput(i, &sig[size_t(i)][size_t(k) * 256]); T.addInput(i, &sig[size_t(i)][size_t(k) * 256]); }
            S.render(ls.data(), rs.data());
            T.render(lt.data(), rt.data());
            for (int t = 0; t < 256; ++t) {
                d = std::max(d, double(std::fabs(lt[t] - pl[t])) + std::fabs(rt[t] - pr[t]));
                m = std::max(m, double(std::fabs(pl[t])));
            }
            pl = ls; pr = rs;
            // Wait for the worker, not for a fixed time: its wake-up can take 2 ms or more (see
            // InteriorAsync::render), so a fixed 1.5 ms made this check depend on the scheduler.
            const auto t0 = std::chrono::steady_clock::now();
            while (T.busy() && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(2))
                std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        const long al = g_allocs.load() - a0;
        REPORT("worker thread: max difference to the synchronous output one block earlier %.2e of peak, "
               "overruns %ld, allocations %ld, latency %d block", d / m, T.overruns(), al, T.latencyBlocks());
        CHECK(T.overruns() == 0 && d == 0.0, "threaded = synchronous delayed by one block");
        CHECK(al == 0, "worker thread: no allocation in the audio calls");
        CHECK(T.crew() == 1 && T.state() == open, "threaded: crew and state applied");
    }
    {   // no pacing (faster than real time): late blocks are silent and counted, nothing blocks
        InteriorAsync T;
        T.init(crews, 2, 0, closed, true);
        std::vector<float> l(256), r(256);
        bool fin = true;
        const auto t0 = std::chrono::steady_clock::now();
        for (int k = 0; k < nb; ++k) {
            for (int i = 0; i < 5; ++i) T.addInput(i, &sig[size_t(i)][size_t(k) * 256]);
            T.render(l.data(), r.data());
            for (int t = 0; t < 256; ++t) fin &= std::isfinite(l[t]) && std::isfinite(r[t]);
        }
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / nb;
        T.stop();
        REPORT("worker thread unpaced: %ld of %d blocks late (silent), %.1f us per audio-thread call", T.overruns(), nb, us);
        CHECK(fin, "unpaced output finite");
    }
    REPORT("allocations in addInput/render: %ld", allocs);
    CHECK(allocs == 0, "no allocation in the audio calls");
    return finish("test_interior");
}
