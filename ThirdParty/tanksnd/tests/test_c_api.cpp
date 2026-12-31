// C interface: every part runs, gives finite non-silent output, matches the
// C++ classes exactly, and the *_process calls do not allocate.
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <vector>

#include "check.hpp"
#include "tanksnd/auxiliary.hpp"
#include "tanksnd/drivetrain.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/rng.hpp"
#include <string>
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

struct Bufs {
    std::vector<std::vector<float>> b;
    std::vector<float*> p;
    explicit Bufs(int n) : b(size_t(n), std::vector<float>(TANKSND_BLOCK)), p(size_t(n)) {
        for (int i = 0; i < n; ++i) p[size_t(i)] = b[size_t(i)].data();
    }
};
static double energy(const Bufs& o) {
    double e = 0;
    for (auto& v : o.b) for (float x : v) e += double(x) * x;
    return e;
}
static bool finite(const Bufs& o) {
    for (auto& v : o.b) for (float x : v) if (!std::isfinite(x)) return false;
    return true;
}

int main() {
    char err[256] = "";
    const std::string dir = std::string(TANKSND_ROOT) + "/data";
    CHECK(tanksnd_api_version() == TANKSND_API_VERSION, "version");
    CHECK(tanksnd_data_load("/nonexistent", err, sizeof err) == nullptr && err[0], "load error is reported");
    tanksnd_data* D = tanksnd_data_load(dir.c_str(), err, sizeof err);
    CHECK(D != nullptr, "data load: %s", err);
    if (!D) return finish("test_c_api");

    tanksnd_track* T = tanksnd_track_create(D, 0, 1);
    tanksnd_engine_standin* E = tanksnd_engine_standin_create(D, 9, 800, 1.0);
    tanksnd_intake* I = tanksnd_intake_create(D, TANKSND_STARTER_KIND_ELECTRIC, 9);
    tanksnd_drivetrain* V = tanksnd_drivetrain_create(D, 1, 800, 7);
    tanksnd_aux* A = tanksnd_aux_create(D, TANKSND_AUX_ALL, 1, 0);
    CHECK(T && E && I && V && A, "create");

    // same parts through the C++ classes, for an exact comparison
    tanksnd::Json jd = tanksnd::Json::load(dir + "/drivetrain.json");
    tanksnd::dt::DrivetrainParams PD; PD.load(jd);
    auto simC = std::make_unique<tanksnd::dt::DrivetrainSim>(); simC->init(PD, 1, 800);
    auto sndC = std::make_unique<tanksnd::dt::DrivetrainSound>(); sndC->init(PD, 7);
    auto blkC = std::make_unique<tanksnd::dt::DrivetrainBlock>();
    tanksnd::Json ja = tanksnd::Json::load(dir + "/auxiliary.json");
    tanksnd::auxil::AuxParams PA; PA.load(ja);
    auto auxC = std::make_unique<tanksnd::auxil::AuxSound>(); auxC->init(PA, tanksnd::auxil::AuxSound::PartAll, 1, 0);

    Bufs oT(tanksnd_track_source_count()), oI(tanksnd_intake_source_count()),
         oV(tanksnd_drivetrain_source_count()), oA(tanksnd_aux_source_count()),
         oV2(tanksnd_drivetrain_source_count()), oA2(tanksnd_aux_source_count());
    auto fr = std::make_unique<tanksnd_engine_frame>();
    std::vector<double> speed(TANKSND_BLOCK, 15 / 3.6), thr(TANKSND_BLOCK, -1.0), tgt(TANKSND_BLOCK, 800.0),
        w(TANKSND_BLOCK), pedal(TANKSND_BLOCK, 0.6);
    std::vector<int> st(TANKSND_BLOCK, TANKSND_STARTER_OFF), ign(TANKSND_BLOCK, 1);
    double eT = 0, eI = 0, eV = 0, eA = 0, dV = 0, dA = 0;
    bool fin = true;
    double v1min = 1e9, v1max = -1e9;
    long allocs = 0;
    const int NB = 400;   // ~2.1 s
    const bool fanStart1 = tanksnd_drivetrain_fan_stage(V) == 1 && tanksnd_aux_fan_stage(A) == 1;
    for (int b = 0; b < NB; ++b) {
        const long a0 = g_allocs.load();
        if (b == 200) {      // API 5: cooling fan stage 1 -> 2 while running, the same in both
            tanksnd_drivetrain_set_fan_stage(V, 2); tanksnd_aux_set_fan_stage(A, 2);
            simC->setFanStage(2); auxC->setFanStage(2);
        }
        tanksnd_track_process(T, speed.data(), nullptr, TANKSND_BLOCK, oT.p.data());
        tanksnd_engine_standin_process(E, thr.data(), st.data(), ign.data(), tgt.data(), TANKSND_BLOCK, fr.get());
        tanksnd_intake_process(I, fr.get(), oI.p.data());
        tanksnd_driver_input di = {0.3, b < 40 ? 1.0 : 0.0, 0, 0, TANKSND_STEER_NONE};
        tanksnd_drivetrain_process(V, &di, oV.p.data());
        const double* om = tanksnd_drivetrain_engine_omega(V);
        for (int k = 0; k < TANKSND_BLOCK; ++k) w[size_t(k)] = om[k];
        const double* vl = tanksnd_drivetrain_v1_load(V);
        const double* tps = tanksnd_drivetrain_propshaft_torque(V);
        for (int k = 0; k < TANKSND_BLOCK; ++k) {
            v1min = std::fmin(v1min, vl[k]); v1max = std::fmax(v1max, vl[k]);
            fin = fin && std::isfinite(tps[k]);
        }
        tanksnd_aux_input ai = {};
        ai.engine_rad_per_sec = w.data();
        ai.pedal = pedal.data();
        tanksnd_aux_process(A, &ai, oA.p.data());
        allocs += g_allocs.load() - a0;

        tanksnd::dt::DriverInput in; in.throttle = 0.3; in.pedal = b < 40 ? 1.0 : 0.0;
        simC->processBlock(in, *blkC);
        sndC->process(*blkC, oV2.p.data());
        tanksnd::auxil::AuxInput ac; ac.engineRadPerSec = w.data(); ac.pedal = pedal.data();
        auxC->process(ac, oA2.p.data());
        for (size_t s = 0; s < oV.b.size(); ++s) for (int k = 0; k < TANKSND_BLOCK; ++k)
            dV = std::fmax(dV, std::fabs(double(oV.b[s][size_t(k)]) - oV2.b[s][size_t(k)]));
        for (size_t s = 0; s < oA.b.size(); ++s) for (int k = 0; k < TANKSND_BLOCK; ++k)
            dA = std::fmax(dA, std::fabs(double(oA.b[s][size_t(k)]) - oA2.b[s][size_t(k)]));
        fin = fin && finite(oT) && finite(oI) && finite(oV) && finite(oA);
        if (b >= 100) { eT += energy(oT); eI += energy(oI); eV += energy(oV); eA += energy(oA); }
    }
    REPORT("energy track %.3g intake %.3g drivetrain %.3g aux %.3g; heap allocations in process calls: %ld",
           eT, eI, eV, eA, allocs);
    REPORT("C vs C++: drivetrain max diff %.3g, aux max diff %.3g; gear %d, engine %.0f rpm",
           dV, dA, tanksnd_drivetrain_gear(V), tanksnd_drivetrain_engine_omega(V)[0] * 60 / (2 * 3.141592653589793));
    REPORT("v1 load over the run: %.3f .. %.3f", v1min, v1max);
    CHECK(fanStart1 && tanksnd_drivetrain_fan_stage(V) == 2 && tanksnd_aux_fan_stage(A) == 2,
          "fan stage starts at 1 and switches to 2 while running");
    CHECK(fin, "outputs finite");
    CHECK(v1min >= 0 && v1max <= 1 && v1max > 0, "v1 load inside 0..1 and not zero");
    CHECK(eT > 0 && eI > 0 && eV > 0 && eA > 0, "outputs not silent");
    CHECK(allocs == 0, "no allocation in process calls (%ld)", allocs);
    {   // API 6: forces and torque of the last block
        double stF = 0, sp = 0, te = 0, mo = 0;
        for (int k = 0; k < TANKSND_BLOCK; ++k) {
            for (int i = 0; i < 8; ++i) stF += std::fabs(tanksnd_track_station_force(T, i)[k]);
            sp += std::fabs(tanksnd_track_sprocket_force(T)[k]);
            te += std::fabs(tanksnd_drivetrain_engine_torque(V)[k]);
            mo += std::fabs(tanksnd_drivetrain_mount_force(V)[k]);
        }
        CHECK(stF > 0 && te > 0 && mo > 0 && std::isfinite(stF + sp + te + mo), "forces %.3g %.3g %.3g %.3g", stF, sp, te, mo);
        CHECK(tanksnd_track_station_force(T, 8) == nullptr, "station out of range");
    }
    CHECK(dV == 0 && dA == 0, "C interface gives the same samples as the C++ classes");
    double xyz[3];
    tanksnd_track_source_position(T, 0, xyz);
    CHECK(std::isfinite(xyz[0]), "position");
    CHECK(std::string(tanksnd_aux_source_name(0)) == "fan1_outlet", "aux name %s", tanksnd_aux_source_name(0));

    // ---- propagation: exhaust passing at 15 m, 256-sample blocks
    {
        const double pos[3] = {-4.9, 0.4, 1.6};
        tanksnd_prop* PR = tanksnd_prop_create(D, pos, TANKSND_PROP_EXHAUST, 2.0);
        CHECK(PR != nullptr, "prop create");
        if (PR) {
            tanksnd_prop_env env;
            tanksnd_prop_env_default(&env);
            env.ground = TANKSND_PROP_GROUND_CONCRETE;
            tanksnd_prop_set_env(PR, &env);
            const int hs = tanksnd_hull_source_index(D, "exhaust_L");
            CHECK(hs >= 0 && tanksnd_hull_band_count(D) == 11, "hull table present (%d)", hs);
            tanksnd_prop_set_hull(PR, D, hs, 0, 0);
            tanksnd_prop_set_turret(PR, 30.0);
            const double lis[3] = {0, 15, 1.6};
            double pose[3] = {-20, 0, 0};
            tanksnd_prop_reset(PR, pose, lis);
            std::vector<float> dry(TANKSND_BLOCK), out(TANKSND_BLOCK);
            uint64_t s = 7;
            double e = 0; bool fin2 = true;
            const long a0 = g_allocs.load();
            for (int b = 0; b < 400; ++b) {
                for (auto& v : dry) { s = s * 6364136223846793005ULL + 1442695040888963407ULL; v = float(double(s >> 11) / double(1ULL << 53) - 0.5); }
                pose[0] = -20 + 40.0 * (b + 1) * TANKSND_BLOCK / 48000.0 / 2.13;
                tanksnd_prop_process(PR, dry.data(), TANKSND_BLOCK, pose, lis, out.data());
                for (float v : out) { e += double(v) * v; fin2 = fin2 && std::isfinite(v); }
            }
            const long pa = g_allocs.load() - a0;
            REPORT("propagation: energy %.3g, distance %.2f m, delay %.4f s, latency %d, allocations %ld",
                   e, tanksnd_prop_distance(PR), tanksnd_prop_delay(PR), tanksnd_prop_latency(), pa);
            CHECK(fin2 && e > 0, "prop output finite and not silent");
            CHECK(pa == 0, "no allocation in tanksnd_prop_process (%ld)", pa);
            CHECK(tanksnd_prop_distance(PR) > 15.0 && tanksnd_prop_distance(PR) < 26.0, "prop distance");
            tanksnd_prop_destroy(PR);
        }
    }

    // ---- interior: the test bank of tools/ref_interior.py, driver, closed -> open
    {
        char e2[256] = {0};
        const std::string bank = std::string(TANKSND_ROOT) + "/tests/ref/interior";
        tanksnd_interior_bank* IB = tanksnd_interior_bank_load(bank.c_str(), "driver", nullptr, 0, e2, sizeof e2);
        CHECK(IB != nullptr, "interior bank: %s", e2);
        if (IB) {
            CHECK(tanksnd_interior_rep_count(IB) == 5, "interior reps");
            const int eb = tanksnd_interior_rep_for_source(IB, "engine_block");
            CHECK(eb >= 0 && std::string(tanksnd_interior_rep_id(IB, eb)) == "engine_block", "rep for source");
            tanksnd_interior* IL = tanksnd_interior_create(IB, tanksnd_interior_state_index(IB, "closed"));
            CHECK(IL != nullptr, "interior create");
            const int BLK = TANKSND_BLOCK;
            std::vector<float> x(BLK), l(BLK), r(BLK);
            tanksnd::Rng g(5);
            double en = 0; long al = 0; bool finite = true;
            for (int k = 0; k < 400; ++k) {
                for (auto& v : x) v = float(g.normal());
                const long a0 = g_allocs.load();
                if (k == 50) tanksnd_interior_set_state(IL, tanksnd_interior_state_index(IB, "open"), 0.3);
                if (k == 300) tanksnd_interior_set_headset(IL, 1, 3, 1);
                for (int i = 0; i < 5; ++i) tanksnd_interior_add_input(IL, i, x.data(), 1.f);
                tanksnd_interior_render(IL, l.data(), r.data());
                al += g_allocs.load() - a0;
                for (int t = 0; t < BLK; ++t) { finite &= std::isfinite(l[t]) && std::isfinite(r[t]); en += double(l[t]) * l[t]; }
            }
            REPORT("interior: energy %.3g, fading %d, allocations %ld", en, tanksnd_interior_fading(IL), al);
            CHECK(finite && en > 0, "interior output finite and not silent");
            CHECK(al == 0, "interior: no allocation (%ld)", al);
            CHECK(!tanksnd_interior_fading(IL), "interior fade done");
            tanksnd_interior_destroy(IL);
            tanksnd_interior_bank_free(IB);
        }
    }

    tanksnd_track_destroy(T); tanksnd_engine_standin_destroy(E); tanksnd_intake_destroy(I);
    tanksnd_drivetrain_destroy(V); tanksnd_aux_destroy(A); tanksnd_data_free(D);
    // ---- weapons: one shot at 100 m, drawn whole and in two halves (t_begin)
    {
        char e3[256] = {0};
        const std::string wj = std::string(TANKSND_ROOT) + "/data/weapons.json";
        tanksnd_weapons* W = tanksnd_weapons_load(wj.c_str(), e3, sizeof e3);
        CHECK(W != nullptr, "weapons: %s", e3);
        if (W) {
            int a = tanksnd_weapons_ammo_index(W, "Pzgr39");
            CHECK(a >= 0 && tanksnd_weapons_ammo_index(W, "nope") == -1, "ammo index");
            double mz[3], bore[3] = {1, 0, 0};
            tanksnd_weapons_muzzle(W, mz);
            double L[3] = {mz[0] + 94.0, mz[1] + 34.2, 1.6};
            tanksnd_shot_info info{};
            std::vector<float> whole(48000, 0.0f), parts(48000, 0.0f);
            const long a0 = g_allocs.load();
            int ok = tanksnd_weapons_shot(W, a, mz, bore, L, 0.02, &info);
            tanksnd_weapons_render(W, -1, whole.data(), 48000, 0.0, 1.0f);
            tanksnd_weapons_render(W, -1, parts.data(), 24000, 0.0, 1.0f);
            tanksnd_weapons_render(W, -1, parts.data() + 24000, 24000, 0.5, 1.0f);
            tanksnd_recoil_info rc{};
            tanksnd_weapons_recoil(W, a, &rc);
            const long wa = g_allocs.load() - a0;
            CHECK(ok == 1 && info.events == 3 && info.has_shock == 1, "shot with blast, precursor and shock");
            double pk = 0, d = 0;
            for (size_t i = 0; i < whole.size(); ++i) {
                pk = std::max(pk, double(std::fabs(whole[i])));
                d = std::max(d, double(std::fabs(whole[i] - parts[i])));
            }
            REPORT("weapons: r %.1f m, blast %.1f Pa at %.3f s, shock %.1f Pa at %.3f s, peak %.1f Pa, split err %.2e",
                   info.r_m, info.blast_peak_pa, info.t_blast_s, info.shock_dp_pa, info.t_shock_s, pk, d);
            CHECK(pk > 500 && d < 1e-3 * pk, "render by window matches the whole shot");
            CHECK(rc.v_recoil > 0 && rc.max_x_m > 0.3, "recoil info");
            CHECK(wa == 0, "weapons: %ld allocations in shot / render", wa);
            tanksnd_weapons_free(W);
        }
    }
    return finish("test_c_api");
}
