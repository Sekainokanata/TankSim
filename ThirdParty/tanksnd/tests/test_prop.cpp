// Outdoor propagation against the Python prototype (tank_propagation_sound/tprop).
//   tests/ref/prop_core.json   building blocks (tools/ref_prop.py)
//   tests/ref/prop_scenes.json tprop.render.render(ears=False) for six scenes
// Scenes: the same deterministic noise through PropagationPath, block sizes 256 / 333 / 480,
// compared per 4096-sample segment (level and FFT-binned third-octave bands) within 0.1 dB
// (review 2026-12-17 T6), plus a 1024-sample excerpt of the waveform.
#include <cstdint>

#include "check.hpp"
#include "tanksnd/dsp.hpp"
#include "tanksnd/fft.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/propagation.hpp"

using namespace tanksnd;

static std::vector<double> lcgNoise(size_t n, uint64_t seed) {
    std::vector<double> out(n);
    uint64_t s = seed;
    for (size_t i = 0; i < n; ++i) {
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        out[i] = double(s >> 11) / double(1ULL << 53) * 2.0 - 1.0;
    }
    return out;
}

static double cerr(cplx a, cplx b) { return std::abs(a - b) / std::max(std::abs(b), 1e-300); }

int main() {
    const std::string root = TANKSND_ROOT;
    Json C = Json::load(root + "/tests/ref/prop_core.json");
    Json D = Json::load(root + "/data/propagation.json");
    PropagationParams P;
    P.load(D);

    // ---- FFT against a direct DFT
    {
        const int n = 64;
        RealFft fft(n);
        std::vector<double> x(n), y(n);
        for (int i = 0; i < n; ++i) x[i] = std::sin(0.37 * i * i) + 0.1 * i;
        std::vector<cplx> X(n / 2 + 1);
        fft.forward(x.data(), X.data());
        double e = 0;
        for (int k = 0; k <= n / 2; ++k) {
            cplx s = 0;
            for (int t = 0; t < n; ++t) s += x[t] * std::polar(1.0, -2 * 3.141592653589793 * k * t / n);
            e = std::max(e, std::abs(s - X[k]));
        }
        fft.inverse(X.data(), y.data());
        double e2 = 0;
        for (int i = 0; i < n; ++i) e2 = std::max(e2, std::fabs(y[i] - x[i]));
        REPORT("fft 64: forward max err %.2e, round trip %.2e", e, e2);
        CHECK(e < 1e-11 && e2 < 1e-12, "fft");
    }
    // ---- special functions
    {
        double e = 0;
        const Json& W = C["wofz"];
        for (size_t i = 0; i < W.size(); ++i) {
            auto v = W[i].numArray();
            e = std::max(e, cerr(faddeeva({v[0], v[1]}), {v[2], v[3]}));
        }
        REPORT("faddeeva: max rel err %.2e (%zu points)", e, W.size());
        CHECK(e < 1e-9, "faddeeva");
        double ej = 0;
        for (size_t i = 0; i < C["j1"].size(); ++i) {
            auto v = C["j1"][i].numArray();
            ej = std::max(ej, std::fabs(besselJ1(v[0]) - v[1]));
        }
        REPORT("J1: max abs err %.2e", ej);
        CHECK(ej < 1e-7, "J1");
    }
    auto f = C["f"].numArray();
    const double c15 = C["c15"].num();
    CHECK(std::fabs(prop::soundSpeed(15.0) - c15) < 1e-12, "sound speed");
    {
        double e = 0;
        for (auto& kv : C["alpha"].items()) {
            const double t = std::stod(kv.first.substr(0, kv.first.find('_')));
            const double h = std::stod(kv.first.substr(kv.first.find('_') + 1));
            auto a = kv.second.numArray();
            for (size_t i = 0; i < f.size(); ++i) e = std::max(e, std::fabs(prop::airAlphaDb(f[i], t, h, 101.325) / a[i] - 1));
        }
        REPORT("air absorption: max rel err %.2e", e);
        CHECK(e < 1e-10, "alpha");
    }
    {
        double ez = 0, eq = 0;
        for (const char* g : {"grass", "snow", "concrete"}) {
            const auto& G = P.grounds[size_t(P.groundIndex(g))];
            const Json& Z = C["zsurf"][g];
            for (size_t i = 0; i < f.size(); ++i) {
                auto z = Z[i].numArray();
                ez = std::max(ez, cerr(prop::surfaceImpedance(f[i], G.sigma, G.layerM, c15), {z[0], z[1]}));
            }
            const Json& Q = C["q"][g];
            for (size_t r = 0; r < Q.size(); ++r) {
                const double sp = Q[r]["sin_psi"].num(), R2 = Q[r]["R2"].num();
                for (size_t i = 0; i < f.size(); ++i) {
                    auto q = Q[r]["q"][i].numArray();
                    eq = std::max(eq, cerr(prop::groundQ(f[i], sp, R2, G.sigma, G.layerM, c15), {q[0], q[1]}));
                }
            }
        }
        REPORT("surface impedance: max rel err %.2e, ground Q: %.2e", ez, eq);
        CHECK(ez < 1e-10 && eq < 1e-8, "ground");
    }
    {
        double e = 0;
        const Json& G = C["directivity"];
        for (size_t r = 0; r < G.size(); ++r) {
            const prop::Directivity* d = P.directivityOf(G[r]["kind"].str());
            auto dv = G[r]["dir"].numArray(), ref = G[r]["gain"].numArray();
            std::vector<double> g(f.size());
            directivityGain(*d, d->axis, {dv[0], dv[1], dv[2]}, f.data(), int(f.size()), c15, g.data());
            for (size_t i = 0; i < f.size(); ++i) e = std::max(e, std::fabs(20 * std::log10(g[i] / ref[i])));
        }
        REPORT("directivity: max err %.2e dB", e);
        CHECK(e < 1e-5, "directivity");
    }
    {
        auto fc = C["fc"].numArray();
        double e = 0, ep = 0;
        std::vector<double> a(fc.size());
        for (size_t r = 0; r < C["body"].size(); ++r) {
            const Json& B = C["body"][r];
            auto S = B["S"].numArray(), L = B["L"].numArray(), pu = B["pushed"].numArray(), ref = B["att"].numArray();
            auto sv = prop::pushOut({S[0], S[1], S[2]}, P.boxes);
            for (int i = 0; i < 3; ++i) ep = std::max(ep, std::fabs(sv[i] - pu[i]));
            prop::bodyAttenuationDb(sv, {L[0], L[1], L[2]}, P.boxes, fc.data(), int(fc.size()), c15, P.maxDb, a.data());
            double er = 0;
            for (size_t i = 0; i < fc.size(); ++i) er = std::max(er, std::fabs(a[i] - ref[i]));
            if (er > 1e-6) REPORT("  body case %zu: max err %.3e dB (ref at 1 kHz %.2f)", r, er, ref[100]);
            e = std::max(e, er);
        }
        REPORT("body screening: max err %.2e dB, push_out %.1e m", e, ep);
        CHECK(e < 1e-6 && ep < 1e-12, "body screening");
        auto w = C["walls"][0].numArray();
        std::vector<prop::Wall> walls = {{w[0], w[1], w[2], w[3], w[4]}};
        double ew = 0;
        for (size_t r = 0; r < C["wall"].size(); ++r) {
            const Json& B = C["wall"][r];
            auto S = B["S"].numArray(), L = B["L"].numArray(), ref = B["att"].numArray();
            prop::wallAttenuationDb({S[0], S[1], S[2]}, {L[0], L[1], L[2]}, walls, fc.data(), int(fc.size()), c15, 20.0, a.data());
            for (size_t i = 0; i < fc.size(); ++i) ew = std::max(ew, std::fabs(a[i] - ref[i]));
        }
        REPORT("wall screening: max err %.2e dB", ew);
        CHECK(ew < 1e-6, "wall screening");
    }

    // ---- scenes
    Json SC = Json::load(root + "/tests/ref/prop_scenes.json");
    const int SEG = int(SC["seg"].num()), LAT = prop::LATENCY;
    CHECK(int(SC["latency"].num()) == LAT, "latency in the reference");
    auto bands = SC["bands"].numArray();
    RealFft fseg(SEG);
    std::vector<cplx> X(size_t(SEG / 2 + 1));
    for (size_t s = 0; s < SC["scenes"].size(); ++s) {
        const Json& S = SC["scenes"][s];
        const std::string name = S["name"].str();
        const int n = int(S["n"].num()), block = int(S["block"].num());
        auto pos = S["pos"].numArray(), tr = S["traj"].numArray(), lis = S["lis"].numArray();
        PropagationPath path;
        path.init(P, {pos[0], pos[1], pos[2]}, S["kind"].str());
        PropagationEnv env;
        const Json& cd = S["cond"];
        env.ground = P.groundIndex(cd["ground"].str());
        env.tempC = cd.get("temp_c", 15.0);
        env.rh = cd.get("rh", 70.0);
        if (cd.has("body_screen")) env.bodyScreen = cd["body_screen"].boolean();
        if (cd.has("reflection")) env.reflection = cd["reflection"].boolean();
        for (size_t w = 0; w < S["walls"].size(); ++w) {
            auto v = S["walls"][w].numArray();
            env.walls.push_back({v[0], v[1], v[2], v[3], v[4]});
        }
        path.setEnvironment(env);
        auto poseAt = [&](double t) {
            VehiclePose p; p.x = tr[0] + t * tr[2] * std::cos(tr[3]); p.y = tr[1] + t * tr[2] * std::sin(tr[3]); p.yaw = tr[3];
            return p;
        };
        const std::array<double, 3> L = {lis[0], lis[1], lis[2]};
        path.reset(poseAt(0.0), L);
        auto x = lcgNoise(size_t(n + 48000), uint64_t(S["seed"].num()));
        std::vector<double> y(size_t(n + LAT + block));
        for (int i = 0; i + block <= int(y.size()); i += block)
            path.process(x.data() + i, block, poseAt(double(i + block) / FS), L, y.data() + i);
        // compare
        const Json& segs = S["segments"];
        double eLev = 0, eBand = 0;
        for (size_t k = 0; k < segs.size(); ++k) {
            const int st = int(segs[k]["start"].num());
            const double* q = y.data() + st + LAT;
            double en = 0;
            for (int i = 0; i < SEG; ++i) en += q[i] * q[i];
            eLev = std::max(eLev, std::fabs(10 * std::log10(en / segs[k]["energy"].num())));
            fseg.forward(q, X.data());
            auto rb = segs[k]["bands"].numArray();
            for (size_t b = 0; b < bands.size(); ++b) {
                const double lo = bands[b] * std::pow(2.0, -1.0 / 6), hi = bands[b] * std::pow(2.0, 1.0 / 6);
                double eb = 0;
                for (int i = 0; i <= SEG / 2; ++i) {
                    const double fi = double(i) * FS / SEG;
                    if (fi >= lo && fi < hi) eb += std::norm(X[size_t(i)]);
                }
                eBand = std::max(eBand, std::fabs(10 * std::log10(eb / rb[b])));
            }
        }
        const int e0 = int(S["excerpt_start"].num());
        auto ex = S["excerpt"].numArray();
        std::vector<double> mine(y.begin() + e0 + LAT, y.begin() + e0 + LAT + long(ex.size()));
        const double ew = relErr(mine, ex);
        REPORT("scene %-22s block %3d: segment level max %.4f dB, band max %.4f dB, waveform rel err %.2e",
               name.c_str(), block, eLev, eBand, ew);
        CHECK(eLev < 0.1 && eBand < 0.1, "scene %s within 0.1 dB", name.c_str());
        CHECK(ew < 1e-3, "scene %s waveform", name.c_str());
    }
    return finish("test_prop");
}
