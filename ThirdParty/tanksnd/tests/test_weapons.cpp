// Weapon events against tank_weapon_sound (tools/ref_weapons.py -> tests/ref/weapons/):
// energy budget, hand-off radius, directivity tables, blast / precursor / shock values,
// recoil summary, and the band-limited waveforms (event levels within 0.1 dB, waveform).
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <new>
#include <vector>

#include "check.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/weapons.hpp"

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
using namespace tanksnd::weap;

static double rel(double a, double b) { return std::fabs(a - b) / std::max(std::fabs(b), 1e-30); }
static double db(double e) { return 10 * std::log10(std::max(e, 1e-30)); }

int main() {
    const std::string root = TANKSND_ROOT, ref = root + "/tests/ref/weapons/";
    Weapons W;
    W.load(Json::load(root + "/data/weapons.json"));
    Json R = Json::load(ref + "scenes.json");

    // energy budget and hand-off
    double eb = 0;
    for (auto& kv : R["budget"].items()) {
        EnergyBudget e = W.energyBudget(W.ammoIndex(kv.first));
        const Json& r = kv.second;
        eb = std::max({eb, rel(e.E_blast, r["E_blast"].num()), rel(e.E_precursor, r["E_precursor"].num()),
                       rel(e.E_rest, r["E_rest"].num()), rel(e.r_star_doc, r["r_star_doc"].num())});
    }
    REPORT("energy budget: max rel err %.2e", eb);
    CHECK(eb < 1e-12, "energy budget");
    double eh = 0;
    for (size_t i = 0; i < R["handoff"].size(); ++i)
        eh = std::max(eh, rel(W.handoffRadius(R["handoff"][i][0].num()), R["handoff"][i][1].num()));
    REPORT("hand-off radius: max rel err %.2e", eh);
    CHECK(eh < 1e-9, "hand-off radius");
    double ed = 0;
    for (size_t i = 0; i < R["directivity"].size(); ++i) {
        const Json& g = R["directivity"][i];
        ed = std::max(ed, std::fabs(W.directivityDb(g[0].num(), g[1].num(), Weapons::BLAST) - g[2].num()));
        ed = std::max(ed, std::fabs(W.directivityDb(g[0].num(), g[1].num(), Weapons::MG34) - g[3].num()));
    }
    REPORT("directivity: max err %.2e dB", ed);
    CHECK(ed < 1e-9, "directivity tables");

    // recoil
    double er = 0;
    for (auto& kv : R["recoil"].items()) {
        RecoilSummary s = W.recoil(W.ammoIndex(kv.first));
        const Json& r = kv.second;
        er = std::max({er, rel(s.vRecoil, r["v_recoil"].num()), rel(s.Fbuffer, r["F_buffer_const"].num()),
                       rel(s.maxX, r["max_x"].num()), std::fabs(s.tRecoilEnd - r["t_recoil_end"].num()) * 48000});
        if (!r["t_battery"].isNull()) {
            er = std::max(er, std::fabs(s.tBattery - r["t_battery"].num()) * 48000);
            er = std::max(er, rel(s.vBattery, r["v_battery"].num()));
        } else {
            CHECK(s.tBattery < 0, "recoil %s: no return to battery", kv.first.c_str());
        }
    }
    REPORT("recoil: max err %.2e (relative, or samples for the times)", er);
    CHECK(er < 1e-6, "recoil summary");

    // shots
    std::vector<float> y;
    y.reserve(300000);
    double worstLev = 0, worstWave = 0, worstPar = 0;
    long allocs = 0;
    const Json& S = R["scenes"];
    for (size_t k = 0; k < S.size(); ++k) {
        const Json& sc = S[k];
        auto Lv = sc["listener"].numArray(), bv = sc["bore"].numArray();
        Vec3 L{{Lv[0], Lv[1], Lv[2]}}, bore{{bv[0], bv[1], bv[2]}};
        const int n = int(sc["n"].num());
        const int ai = W.ammoIndex(sc["ammo"].str());
        y.assign(size_t(n), 0.0f);
        const long a0 = g_allocs.load();
        Shot sh = W.mainGunShot(ai, W.muzzle(), bore, L, sc["t_shot"].num());
        for (int e = 0; e < sh.count; ++e) W.render(sh.ev[e], y.data(), n);
        allocs += g_allocs.load() - a0;
        // values
        const Json& B = sc["blast"];
        const Json& Pp = sc["precursor"];
        double ep = std::max({rel(sh.rBlast, sc["r"].num()), rel(sh.tBlast - sc["t_shot"].num(), sc["arrival"].num()),
                              rel(sh.blast.peakPa, B["peak_pa"].num()), rel(sh.blast.T, B["T_s"].num()),
                              rel(sh.blast.rHandoff, B["r_handoff"].num()), rel(sh.blast.rise, B["rise_s"].num()),
                              std::fabs(sh.blast.dirDb - B["dir_db"].num()),
                              rel(sh.precursor.peakPa, Pp["peak_pa"].num()), rel(sh.precursor.T, Pp["T_s"].num())});
        const bool hasShock = !sc["shock"].isNull();
        CHECK(sh.shock.valid == hasShock, "%s: shock present in both", sc["name"].str().c_str());
        if (hasShock && sh.shock.valid) {
            const Json& Q = sc["shock"];
            ep = std::max({ep, rel(sh.shock.tArr, Q["t_arr"].num()), rel(sh.shock.M, Q["M"].num()),
                           rel(sh.shock.b, Q["b"].num()), rel(sh.shock.dp, Q["dp"].num()), rel(sh.shock.T, Q["T"].num())});
        }
        worstPar = std::max(worstPar, ep);
        // waveform
        std::vector<float> r(static_cast<size_t>(n));
        std::ifstream f(ref + "y_" + sc["name"].str() + ".f32", std::ios::binary);
        f.read(reinterpret_cast<char*>(r.data()), std::streamsize(n * 4));
        double pk = 0, dmax = 0;
        for (int i = 0; i < n; ++i) { pk = std::max(pk, double(std::fabs(r[size_t(i)]))); dmax = std::max(dmax, double(std::fabs(y[size_t(i)] - r[size_t(i)]))); }
        // level of each event window (start .. start + seg) and of the whole shot
        double lev = 0;
        const Json& EV = sc["events"];
        for (size_t e = 0; e <= EV.size(); ++e) {
            int a = 0, b = n;
            if (e < EV.size()) {
                a = std::max(0, int(EV[e][1].num() * 48000) - 200);
                b = std::min(n, int((EV[e][1].num() + EV[e][2].num()) * 48000) + 200);
            }
            double sy = 0, sr = 0;
            for (int i = a; i < b; ++i) { sy += double(y[size_t(i)]) * y[size_t(i)]; sr += double(r[size_t(i)]) * r[size_t(i)]; }
            lev = std::max(lev, std::fabs(db(sy) - db(sr)));
        }
        int ipk = 0;
        double pky = 0;
        for (int i = 0; i < n; ++i) if (std::fabs(y[size_t(i)]) > pky) { pky = std::fabs(y[size_t(i)]); ipk = i; }
        lev = std::max(lev, std::fabs(20 * std::log10(pky / pk)));
        (void)ipk;
        REPORT("%-22s r %7.1f m  blast %8.1f Pa  shock %s  level err %.4f dB  wave err %.2e of peak",
               sc["name"].str().c_str(), sh.rBlast, sh.blast.peakPa, sh.shock.valid ? "yes" : "no ", lev, dmax / pk);
        worstLev = std::max(worstLev, lev);
        worstWave = std::max(worstWave, dmax / pk);
    }
    REPORT("shots: values max rel err %.2e, levels max err %.4f dB, waveform max err %.2e of peak", worstPar, worstLev, worstWave);
    CHECK(worstPar < 1e-6, "blast, precursor and shock values");
    CHECK(worstLev < 0.1, "event levels within 0.1 dB");
    CHECK(worstWave < 1e-4, "waveforms");
    REPORT("allocations in mainGunShot/render: %ld", allocs);
    CHECK(allocs == 0, "no allocation per shot");
    return finish("test_weapons");
}
