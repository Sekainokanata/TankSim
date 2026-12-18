// Hull BEM directivity lookup against tools/hull_lookup.py (tests/ref/hull.json),
// and the hull gain inside PropagationPath (on / off, finite, low-band effect only).
#include <algorithm>

#include "check.hpp"
#include "tanksnd/hull.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/propagation.hpp"

using namespace tanksnd;

int main() {
    const std::string root = TANKSND_ROOT;
    HullDirectivity H;
    H.load(Json::load(root + "/data/hull.json"));
    Json R = Json::load(root + "/tests/ref/hull.json");
    auto f = R["f"].numArray();
    double eb = 0, eg = 0;
    std::vector<double> band(size_t(H.bandCount())), g(f.size());
    for (size_t k = 0; k < R["queries"].size(); ++k) {
        const Json& Q = R["queries"][k];
        const int s = H.sourceIndex(Q["src"].str());
        auto L = Q["L"].numArray();
        H.bandDb(s, {L[0], L[1], L[2]}, Q["turret"].num(), band.data());
        H.gainDb(band.data(), f.data(), int(f.size()), g.data());
        auto rb = Q["band"].numArray(), rg = Q["gain"].numArray();
        for (size_t i = 0; i < rb.size(); ++i) eb = std::max(eb, std::fabs(band[i] - rb[i]));
        for (size_t i = 0; i < rg.size(); ++i) eg = std::max(eg, std::fabs(g[i] - rg[i]));
    }
    REPORT("hull lookup: %zu queries, band max err %.2e dB, gain max err %.2e dB", R["queries"].size(), eb, eg);
    CHECK(eb < 1e-9 && eg < 1e-9, "hull lookup matches the Python rule");
    double ep = 0;
    for (auto& kv : R["positions"].items())
        for (auto& sv : kv.second.items()) {
            auto p = H.sourcePosition(H.sourceIndex(sv.first), std::stod(kv.first));
            auto r = sv.second.numArray();
            for (int i = 0; i < 3; ++i) ep = std::max(ep, std::fabs(p[size_t(i)] - r[size_t(i)]));
        }
    REPORT("source positions with the turret: max err %.2e m", ep);
    CHECK(ep < 1e-9, "turret positions");

    // PropagationPath with the hull gain: 31.5 Hz tone, exhaust_L, listener behind at 30 m
    PropagationParams P;
    P.load(Json::load(root + "/data/propagation.json"));
    auto run = [&](bool hull, double hz) {
        PropagationPath path;
        const int s = H.sourceIndex("exhaust_L");
        path.init(P, H.sourcePosition(s, 0), "exhaust");
        if (hull) path.setHull(&H, s);
        PropagationEnv env;
        env.ground = P.groundIndex("grass");
        env.bodyScreen = false;          // the box screening is crossed over to the table: compare the table alone
        path.setEnvironment(env);
        VehiclePose pose;
        const std::array<double, 3> L = {-31.3, 3.0, 1.6};
        path.reset(pose, L);
        std::vector<double> x(256 * 188), y(256 * 188);
        for (size_t i = 0; i < x.size(); ++i) x[i] = std::sin(2 * 3.141592653589793 * hz * double(i) / 48000);
        for (size_t i = 0; i < x.size(); i += 256) path.process(x.data() + i, 256, pose, L, y.data() + i);
        double e = 0;
        for (size_t i = 24000; i < y.size(); ++i) e += y[i] * y[i];
        return 10 * std::log10(e);
    };
    std::array<double, 3> Lv = {-31.3, 3.0, 1.6};
    std::vector<double> b(size_t(H.bandCount()));
    H.bandDb(H.sourceIndex("exhaust_L"), Lv, 0, b.data());
    const double d31 = run(true, 31.5) - run(false, 31.5), d4k = run(true, 4000) - run(false, 4000);
    // a 31.5 Hz tone sits between the FFT bins at 23.4 and 46.9 Hz (2048 points), so it takes the
    // table interpolated over the 25 .. 50 Hz bands
    const double lo = std::min({b[0], b[1], b[2], b[3]}), hi = std::max({b[0], b[1], b[2], b[3]});
    REPORT("path with hull table: 31.5 Hz %+.2f dB (table 25..50 Hz %+.2f .. %+.2f dB), 4 kHz %+.3f dB", d31, lo, hi, d4k);
    CHECK(d31 > lo - 0.1 && d31 < hi + 0.1, "hull gain at 31.5 Hz");
    CHECK(std::fabs(d4k) < 1e-6, "no hull gain above the crossover");
    return finish("test_hull");
}
