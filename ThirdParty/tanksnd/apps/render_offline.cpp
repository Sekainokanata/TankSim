// Offline renderer of the C++ library: the same scenarios as the Python
// prototypes, written as WAV (listening mix, with the same simple
// propagation stand-in as the Python render) and optionally as raw float32
// per-source files (pressure at 1 m) for the comparison tests.
//
//   tanksnd_render track --ground concrete --kmh 15 --dur 8 --seed 15 --wav out.wav [--raw dir]
//   tanksnd_render track --ramp 0.5 40 --dur 14 ...      speed ramp in km/h
//   tanksnd_render track --bump 1.4 0.20 0.7 ...          cosine bump (x0, height, length in m)
//   tanksnd_render estart electric|inertia|idle|blip [--uniforms u.json] [--rclosed r] [--raw dir] [--wav out.wav]
//       start-to-idle with the stand-in engine (scenarios of estart/scenarios.py,
//       commands generated online: release at first rpm > 450 + 0.15 s / 0.3 s)
//   tanksnd_render drivetrain 01_launch|02_shift_1-2-3|03_turn|04_brake|05_idle_neutral|06_pivot|07_reverse
//       [--raw dir] [--wav out.wav]   scenarios of dtsound/scenarios.py (baked into
//       data/drivetrain.json): the chain runs from t = 0, the sound layer starts at
//       pre - lead (as scenarios.cut), the clip is written from pre on.
//   tanksnd_render aux fan_stage1_idle|...|smoke_fan_on_off|all_aux_idle [--raw dir] [--wav out.wav]
//   (drivetrain and aux) --fan-switch t stage [t stage ...]: cooling fan stage 1/2 at time t (s)
//   (drivetrain) --fans t 0|1 [t 0|1 ...]: their clutch out / in
//       auxiliary units, the scenes of tank_aux_sound/scenarios.py (baked into
//       data/auxiliary.json, inputs rebuilt here exactly as scene_list() does)
//   (more modules: see --help)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "tanksnd/auxiliary.hpp"
#include "tanksnd/drivetrain.hpp"
#include "tanksnd/engine_start.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/track.hpp"
#include "wav.hpp"

using namespace tanksnd;

struct Args {
    std::map<std::string, std::vector<std::string>> kv;
    std::string cmd;
    bool has(const std::string& k) const { return kv.count(k) != 0; }
    std::string s(const std::string& k, const std::string& d) const { return has(k) ? kv.at(k)[0] : d; }
    double d(const std::string& k, double dd, int i = 0) const { return has(k) ? std::atof(kv.at(k)[i].c_str()) : dd; }
};

static Args parse(int argc, char** argv) {
    Args a;
    if (argc > 1) a.cmd = argv[1];
    std::string key;
    for (int i = 2; i < argc; ++i) {
        if (std::strncmp(argv[i], "--", 2) == 0 && !(argv[i][2] >= '0' && argv[i][2] <= '9')) { key = argv[i] + 2; a.kv[key]; }
        else if (!key.empty()) a.kv[key].push_back(argv[i]);
    }
    return a;
}

// --fan-switch t1 stage1 [t2 stage2 ...]: cooling fan stage switches (s, 1|2), applied at the
// first block that starts at or after t (as tanksnd_*_set_fan_stage between blocks; review v4)
static std::vector<std::pair<double, int>> fanSwitches(const Args& a, const char* key = "fan-switch") {
    std::vector<std::pair<double, int>> v;
    if (a.has(key))
        for (size_t i = 0; i + 1 < a.kv.at(key).size(); i += 2)
            v.push_back({a.d(key, 0, int(i)), int(a.d(key, 1, int(i + 1)))});
    std::stable_sort(v.begin(), v.end(), [](auto& x, auto& y) { return x.first < y.first; });
    return v;
}

static std::string dataDir(const Args& a) {
    if (a.has("data")) return a.s("data", "");
    const char* e = std::getenv("TANKSND_DATA");
    return e ? e : "data";
}

static void finishWav(const Args& a, std::vector<float>& st, double defaultFade = 0.25) {
    size_t n = st.size() / 2;
    size_t fade = size_t(defaultFade * FS);
    for (size_t i = 0; i < n && fade > 0; ++i) {
        double w = 1.0;
        if (i < fade) w = double(i) / double(fade - 1);
        if (i >= n - fade) w = std::min(w, double(n - 1 - i) / double(fade - 1));
        st[2 * i] *= float(w); st[2 * i + 1] *= float(w);
    }
    double peak = 1e-12;
    for (float x : st) peak = std::max(peak, double(std::fabs(x)));
    double gain = a.has("gain") ? a.d("gain", 1.0) : std::pow(10.0, -1.0 / 20) / peak;
    double ms = 0; for (float x : st) ms += double(x) * x; ms /= double(st.size());
    std::printf("listening mix: peak %.4f Pa, Leq %.1f dB, gain %.2f dBFS/Pa\n", peak, 10 * std::log10(ms / 4e-10), 20 * std::log10(gain));
    if (a.has("wav")) app::writeWav16(a.s("wav", "out.wav"), st, 2, gain);
}

static int runTrack(const Args& a) {
    Json J = Json::load(dataDir(a) + "/track.json");
    const double dur = a.d("dur", 8.0);
    const int N = int(dur * FS);
    std::vector<double> speed(N);
    if (a.has("ramp")) { double k0 = a.d("ramp", 0.5, 0), k1 = a.d("ramp", 40, 1);
        for (int i = 0; i < N; ++i) speed[i] = (k0 + (k1 - k0) * i / double(N - 1)) / 3.6; }
    else for (int i = 0; i < N; ++i) speed[i] = a.d("kmh", 15) / 3.6;
    Ground g = Ground::Concrete;
    if (!groundFromName(a.s("ground", "concrete"), g)) { std::fprintf(stderr, "unknown ground\n"); return 2; }
    const uint64_t seed = uint64_t(a.d("seed", 1));
    const bool bump = a.has("bump");
    const double bx0 = a.d("bump", 1.4, 0), bh = bump ? a.d("bump", 0.2, 1) : 0, bl = bump ? a.d("bump", 0.7, 2) : 1;
    const std::string rawDir = a.s("raw", "");
    const Json& P = J["params"];
    // common vehicle frame: 10 m to the left of the left track centre (Y = 1.411 + 10), as tsound/render.py
    double lx[3] = {P.get("listener.x", -1.8), 0.5 * J["geometry"]["track_gap_m"].num() + P.get("listener.distance"),
                    P.get("listener.height")};
    std::vector<float> stereo(size_t(N) * 2, 0.0f);
    auto t0 = std::chrono::steady_clock::now();
    double cpu = 0;
    for (int side = 0; side < 2; ++side) {
        auto ts = std::make_unique<TrackSide>();
        ts->init(J, side, seed);
        ts->setGround(g);
        ts->setGrouped(a.has("grouped"));
        std::vector<app::Emitter> em(TrackSide::COUNT);
        for (int s = 0; s < TrackSide::COUNT; ++s) {
            auto p = ts->sourcePosition(s);
            double pp[3] = {p[0], p[1], p[2]};
            em[s].init(pp, lx, side == 1, P.get("listener.far_side_lowpass"), P.get("listener.far_side_gain"));
        }
        std::vector<std::vector<float>> raw(TrackSide::COUNT, std::vector<float>(rawDir.empty() ? 0 : N));
        std::vector<std::vector<float>> blk(TrackSide::COUNT, std::vector<float>(BLOCK));
        std::vector<float*> outp(TrackSide::COUNT);
        for (int s = 0; s < TrackSide::COUNT; ++s) outp[s] = blk[s].data();
        const auto& X = J["geometry"]["stations_x"];
        std::vector<std::vector<double>> road(8, std::vector<double>(BLOCK));
        double sPos = 0;
        for (int o = 0; o < N; o += BLOCK) {
            int n = std::min(BLOCK, N - o);
            TrackInput in;
            in.speed = speed.data() + o;
            if (bump) {
                double sp = sPos;
                for (int j = 0; j < n; ++j) {
                    sp += speed[o + j] / FS;
                    for (int q = 0; q < 8; ++q) {
                        double u = (sp - (bx0 - X[size_t(q)].num())) / bl;
                        road[q][j] = (u > 0 && u < 1) ? bh * 0.5 * (1 - std::cos(2 * PI * u)) : 0.0;
                    }
                }
                for (int q = 0; q < 8; ++q) in.road[q] = road[q].data();
            }
            for (int j = 0; j < n; ++j) sPos += speed[o + j] / FS;
            auto c0 = std::chrono::steady_clock::now();
            ts->process(in, n, outp.data());
            cpu += std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count();
            for (int s = 0; s < TrackSide::COUNT; ++s) {
                em[s].run(blk[s].data(), n, stereo.data() + 2 * size_t(o));
                if (!rawDir.empty()) std::copy(blk[s].begin(), blk[s].begin() + n, raw[s].begin() + o);
            }
        }
        if (!rawDir.empty())
            for (int s = 0; s < TrackSide::COUNT; ++s)
                app::writeRaw(rawDir + "/" + (side ? "R_" : "L_") + TrackSide::sourceName(s) + ".f32", raw[s]);
        if (bump) std::printf("side %d max travel %.3f m\n", side, ts->maxTravel());
    }
    double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("track: %.1f s of sound, process() %.3f s for both sides (%.2f %% of real time), total %.2f s\n",
                dur, cpu, 100 * cpu / dur, wall);
    finishWav(a, stereo);
    return 0;
}

static int runEstart(const Args& a) {
    std::string sc = a.s("scene", "electric");
    Json root = Json::load(dataDir(a) + "/engine_start.json");
    EngineStartParams P; P.load(root);
    double dur = 13.0, warm = 0.0, omega0 = 0.0; uint64_t seed = 4;
    IntakeStartSound::StarterKind kind = IntakeStartSound::Electric;
    if (sc == "inertia") { dur = 56.0; seed = 7; kind = IntakeStartSound::Inertia; }
    else if (sc == "idle") { dur = 14.0; seed = 9; warm = 1.0; omega0 = 800 * 2 * PI / 60; }
    else if (sc == "blip") { dur = 9.0; seed = 9; warm = 1.0; omega0 = 800 * 2 * PI / 60; }
    dur = a.d("dur", dur);
    std::vector<double> uni;
    if (a.has("uniforms")) uni = Json::load(a.s("uniforms", "")).numArray();
    EngineStandin eng; eng.init(P, seed, omega0, 0.0, warm, uni.empty() ? nullptr : &uni);
    IntakeStartSound snd; snd.init(P, kind, seed);
    if (a.has("rclosed")) snd.setFixedThrottleReflection(a.d("rclosed", 0.92));
    const long long n = (long long)std::llround(dur * FS);
    auto secs = [](double x) { return (long long)std::llround(x * FS); };
    long long rel = -1, catchS = -1;
    std::vector<std::vector<float>> raw(IntakeStartSound::COUNT, std::vector<float>(size_t(n)));
    std::vector<float> rpmTr((size_t)n), strTr((size_t)n), stereo((size_t)(2 * n), 0.f);
    EngineFrame fr;
    double thr[BLOCK], tgt[BLOCK]; int st[BLOCK], ign[BLOCK];
    float* outp[IntakeStartSound::COUNT];
    std::vector<std::vector<float>> blk(IntakeStartSound::COUNT, std::vector<float>(BLOCK));
    for (int s = 0; s < IntakeStartSound::COUNT; ++s) outp[s] = blk[s].data();
    double cpuE = 0, cpuS = 0;
    long long nEv = 0, firstFired = -1;
    const double relDelay = sc == "inertia" ? 0.3 : 0.15;
    for (long long o = 0; o < n; o += BLOCK) {
        int m = int(std::min<long long>(BLOCK, n - o));
        for (int j = 0; j < m; ++j) {
            long long i = o + j; double t = double(i) / FS;
            tgt[j] = P.idleRpm;
            if (sc == "electric") {
                thr[j] = (rel >= 0 && i >= rel + secs(2.0)) ? -1.0 : P.throttleStart;
                st[j] = (t > 0.8 && !(rel >= 0 && i >= rel)) ? STARTER_ELECTRIC : STARTER_OFF;
                ign[j] = 1;
            } else if (sc == "inertia") {
                thr[j] = (rel >= 0 && i >= rel + secs(2.0)) ? -1.0 : P.throttleStart;
                st[j] = STARTER_OFF;
                if (t >= 0.6 && t < 45.6) st[j] = STARTER_INERTIA_SPIN;
                if (t >= 46.0) st[j] = STARTER_INERTIA_ENGAGE;
                if (rel >= 0 && i >= rel) st[j] = STARTER_OFF;
                ign[j] = t > 45.6 ? 1 : 0;
            } else {
                thr[j] = -1.0; st[j] = STARTER_OFF; ign[j] = 1;
                if (sc == "blip" && t > 4.0 && t < 5.6) {
                    double ramp = std::min(std::max((t - 4.0) / 0.25, 0.0), 1.0) * std::min(std::max((5.6 - t) / 0.15, 0.0), 1.0);
                    thr[j] = 0.008 + 0.055 * ramp;
                }
            }
        }
        auto c0 = std::chrono::steady_clock::now();
        eng.process(thr, st, ign, tgt, m, fr);
        auto c1 = std::chrono::steady_clock::now();
        snd.process(fr, outp);
        auto c2 = std::chrono::steady_clock::now();
        cpuE += std::chrono::duration<double>(c1 - c0).count();
        cpuS += std::chrono::duration<double>(c2 - c1).count();
        for (int j = 0; j < m; ++j) {
            long long i = o + j;
            if (catchS < 0 && fr.rpm[j] > 450) { catchS = i; rel = i + secs(relDelay); }
            rpmTr[size_t(i)] = float(fr.rpm[j]); strTr[size_t(i)] = float(fr.starterRpm[j]);
        }
        for (int e = 0; e < fr.nEv; ++e) { ++nEv; if (firstFired < 0 && fr.evFired[e]) firstFired = o + fr.evSample[e]; }
        for (int s = 0; s < IntakeStartSound::COUNT; ++s) {
            std::copy(blk[s].begin(), blk[s].begin() + m, raw[s].begin() + o);
            const double pan = s <= IntakeStartSound::Hiss ? 0.55 : s == IntakeStartSound::ExhaustStandin ? 0.25 : 0.5;
            for (int j = 0; j < m; ++j) {
                double x = blk[s][j] / 8.0;      // 8 m, as the Python listening files
                stereo[size_t(2 * (o + j))] += float(x * std::cos(pan * PI / 2));
                stereo[size_t(2 * (o + j) + 1)] += float(x * std::sin(pan * PI / 2));
            }
        }
    }
    double peak = 0; for (float v : rpmTr) peak = std::max(peak, double(v));
    double fin = 0; long long c1s = std::min<long long>(n, secs(1.0)); for (long long i = n - c1s; i < n; ++i) fin += rpmTr[size_t(i)]; fin /= double(c1s);
    std::printf("estart %s: first firing %.3f s, peak %.0f rpm, final %.0f rpm, events %lld, max cylinder %.1f bar\n",
                sc.c_str(), firstFired / FS, peak, fin, nEv, eng.maxCylPressure() / 1e5);
    std::printf("estart: %.1f s of sound, engine stand-in %.2f %%, sound %.2f %% of real time\n", dur, 100 * cpuE / dur, 100 * cpuS / dur);
    if (a.has("raw")) {
        std::string d = a.s("raw", ".");
        for (int s = 0; s < IntakeStartSound::COUNT; ++s) app::writeRaw(d + "/" + IntakeStartSound::sourceName(s) + ".f32", raw[s]);
        app::writeRaw(d + "/trace_rpm.f32", rpmTr);
        app::writeRaw(d + "/trace_starter_rpm.f32", strTr);
    }
    finishWav(a, stereo, 0.3);
    return 0;
}

static double pw(const Json& pts, double t) {
    size_t n = pts.size();
    if (t <= pts[0][0].num()) return pts[0][1].num();
    for (size_t i = 0; i + 1 < n; ++i) {
        double t0 = pts[i][0].num(), v0 = pts[i][1].num(), t1 = pts[i + 1][0].num(), v1 = pts[i + 1][1].num();
        if (t <= t1) return v0 + (v1 - v0) * (t - t0) / std::max(t1 - t0, 1e-9);
    }
    return pts[n - 1][1].num();
}

static int runDrivetrain(const Args& a) {
    using namespace tanksnd::dt;
    std::string sc = a.s("scene", "01_launch");
    Json root = Json::load(dataDir(a) + "/drivetrain.json");
    DrivetrainParams P; P.load(root);
    const Json& S = root["scenarios"][sc];
    const double pre = S["pre"].num(), lead = S["lead"].num(), dur = S["duration"].num();
    const int nBlocks = int(std::ceil(dur * FS / BLOCK));
    const long long n = (long long)nBlocks * BLOCK;
    const long long k0 = (long long)((pre - lead) * FS);        // scenarios.cut
    const long long kClip = k0 + (long long)(lead * FS);
    DrivetrainSim sim; sim.init(P, int(S["gear0"].num()), S["rpm0"].num());
    DrivetrainSound snd; snd.init(P, 7);
    snd.countForcesAfter((long long)(lead * FS));
    std::vector<std::vector<float>> fdump;
    if (std::getenv("TANKSND_FORCE_DUMP")) snd.dumpForces(&fdump);
    std::vector<std::pair<double, int>> shifts;
    for (size_t i = 0; i < S["shifts"].size(); ++i) shifts.push_back({S["shifts"][i][0].num(), int(S["shifts"][i][1].num())});
    std::vector<std::pair<double, Steer>> steers;
    for (size_t i = 0; i < S["steer"].size(); ++i) {
        std::string c = S["steer"][i][1].str();
        Steer v = c == "LB" ? Steer::LB : c == "LC" ? Steer::LC : c == "RB" ? Steer::RB : c == "RC" ? Steer::RC : Steer::None;
        steers.push_back({S["steer"][i][0].num(), v});
    }
    std::stable_sort(shifts.begin(), shifts.end(), [](auto& x, auto& y) { return x < y; });
    size_t si = 0;
    auto fsw = fanSwitches(a), fcl = fanSwitches(a, "fans"); size_t fi = 0, ci = 0;
    const long long nClip = n - kClip;
    std::vector<std::vector<float>> raw(DrivetrainSound::COUNT, std::vector<float>(size_t(std::max(0LL, nClip))));
    // traces every 48 samples (1 ms) for the test
    static const int TR[] = {R_W0, R_W2, R_W3, R_W5, R_W6, R_VX, R_WPSI, R_T_MC, R_T_DOG, R_T_HL, R_T_BL, R_T_ST1, R_T_SYNC};
    const int nTr = int(sizeof(TR) / sizeof(TR[0]));
    std::vector<std::vector<float>> tr((size_t)nTr);
    std::vector<float> hydLog, gearLog;
    std::vector<float> v1T, v1Rpm, v1L;          // full rate: T_eng, rpm, v1 load (tools/check_v1_load.py)
    std::string evText;
    long long nRatchet = 0;
    DrivetrainBlock blk;
    std::vector<std::vector<float>> ob(DrivetrainSound::COUNT, std::vector<float>(BLOCK));
    float* outp[DrivetrainSound::COUNT];
    for (int s = 0; s < DrivetrainSound::COUNT; ++s) outp[s] = ob[s].data();
    const double dtB = BLOCK / FS;
    double cpuC = 0, cpuS = 0;
    for (int b = 0; b < nBlocks; ++b) {
        double t = b * dtB;
        while (si < shifts.size() && shifts[si].first <= t) sim.requestGear(shifts[si++].second);
        while (fi < fsw.size() && fsw[fi].first <= t) sim.setFanStage(fsw[fi++].second);
        while (ci < fcl.size() && fcl[ci].first <= t) sim.setFans(fcl[ci++].second != 0);
        DriverInput in;
        for (auto& st : steers) if (st.first <= t) in.steer = st.second;
        in.throttle = pw(S["throttle"], t + dtB);
        in.pedal = pw(S["pedal"], t + dtB);
        in.brakeL = in.brakeR = pw(S["brake"], t + dtB);
        in.liftInShift = S.has("lift_in_shift") && S["lift_in_shift"].num() > 0.5;
        auto c0 = std::chrono::steady_clock::now();
        sim.processBlock(in, blk);
        auto c1 = std::chrono::steady_clock::now();
        const long long o = (long long)b * BLOCK;
        if (o + BLOCK > k0) {
            int from = int(std::max(0LL, k0 - o));
            snd.process(blk, outp, from);
            for (int s = 0; s < DrivetrainSound::COUNT; ++s)
                for (int k = from; k < BLOCK; ++k) {
                    long long i = o + k - kClip;
                    if (i >= 0) raw[s][size_t(i)] = ob[s][k];
                }
        }
        auto c2 = std::chrono::steady_clock::now();
        cpuC += std::chrono::duration<double>(c1 - c0).count();
        cpuS += std::chrono::duration<double>(c2 - c1).count();
        for (int k = 0; k < BLOCK; ++k)
            if ((o + k) % 48 == 0)
                for (int q = 0; q < nTr; ++q) tr[size_t(q)].push_back(float(blk.rec.v[TR[q]][k]));
        hydLog.push_back(float(blk.hyd)); gearLog.push_back(float(blk.gear));
        if (a.has("raw"))
            for (int k = 0; k < BLOCK; ++k) {
                v1T.push_back(float(blk.rec.v[R_T_ENG][k]));
                v1Rpm.push_back(float(blk.rec.v[R_W0][k] * 60.0 / (2 * PI)));
                v1L.push_back(float(blk.v1Load[k]));
            }
        for (int e = 0; e < blk.nEv; ++e) {
            if (blk.ev[e].type == Ev::Ratchet) { ++nRatchet; continue; }
            char line[160];
            std::snprintf(line, sizeof line, "%.6f %s %.6g\n", double(o + blk.ev[e].sample) / FS, evName(blk.ev[e].type), blk.ev[e].value);
            evText += line;
        }
    }
    const double clipS = double(nClip) / FS;
    std::printf("drivetrain %s: %.1f s simulated, clip %.1f s, ratchet ticks %lld, final %.0f rpm, %.2f km/h, gear %d\n",
                sc.c_str(), n / FS, clipS, nRatchet, sim.chain().w(0) * 60 / (2 * PI), sim.chain().st[S_OM + 7] * 3.6, sim.gear());
    std::printf("drivetrain: chain + sequencer %.2f %% of real time, sound layer %.2f %% (over the %.1f s it ran)\n",
                100 * cpuC / (n / FS), 100 * cpuS / (double(n - k0) / FS), double(n - k0) / FS);
    for (int s = 0; s < DrivetrainSound::COUNT; ++s) {
        double ms = 0; for (float x : raw[s]) ms += double(x) * x;
        std::printf("  %-14s rms %.4g Pa*m\n", DrivetrainSound::sourceName(s), std::sqrt(ms / std::max<double>(1, double(raw[s].size()))));
    }
    if (a.has("raw")) {
        std::string d = a.s("raw", ".");
        for (int s = 0; s < DrivetrainSound::COUNT; ++s) app::writeRaw(d + "/" + DrivetrainSound::sourceName(s) + ".f32", raw[s]);
        for (int q = 0; q < nTr; ++q) app::writeRaw(d + "/trace_" + recName(TR[q]) + ".f32", tr[size_t(q)]);
        app::writeRaw(d + "/trace_hyd.f32", hydLog);
        app::writeRaw(d + "/trace_gear.f32", gearLog);
        app::writeRaw(d + "/v1_T_eng.f32", v1T);
        app::writeRaw(d + "/v1_rpm.f32", v1Rpm);
        app::writeRaw(d + "/v1_load.f32", v1L);
        std::vector<std::pair<std::string, double>> fr; snd.forceStats(fr);
        FILE* g = std::fopen((d + "/forces_rms.txt").c_str(), "w");
        if (g) { for (auto& x : fr) std::fprintf(g, "%s %.9g\n", x.first.c_str(), x.second); std::fclose(g); }
        for (size_t i = 0; i < fdump.size(); ++i) {
            std::string nm = fr[i].first;
            for (auto& ch : nm) if (ch == '/' || ch == '*') ch = '_';
            app::writeRaw(d + "/F_" + nm + ".f32", fdump[i]);
        }
        FILE* f = std::fopen((d + "/events.txt").c_str(), "w");
        if (f) { std::fprintf(f, "# ratchet %lld\n%s", nRatchet, evText.c_str()); std::fclose(f); }
    }
    // listening stand-in: exterior, ~10 m ahead-left of the bow (render.mix "exterior")
    std::vector<float> stereo(size_t(2 * std::max(0LL, nClip)), 0.f);
    // common vehicle frame: drivetrain.yaml positions.ear_exterior (old frame (8, 6, 1.6) + Y 1.411)
    const double ear[3] = {8.0, 7.411, 1.6};
    auto emit = [&](const std::vector<float>& x, const double p[3], bool lp, double fc, double g) {
        app::Emitter e; e.init(p, ear, lp, fc, g);
        e.run(x.data(), int(x.size()), stereo.data());
    };
    double pos[3];
    for (int s : {DrivetrainSound::FinalDriveL, DrivetrainSound::FinalDriveR, DrivetrainSound::HullFront}) {
        DrivetrainSound::sourcePosition(s, pos); emit(raw[size_t(s)], pos, false, 0, 1);
    }
    // interior sources leak out through the hull and the open hatches (dtsound/render.py mix:
    // INTERIOR = gearbox .. main clutch + couplings, low-passed 700 Hz, -35 dB, at (-1.0, 0, 1.9))
    std::vector<float> leak(raw[0].size(), 0.f);
    for (int s : {DrivetrainSound::GearboxCase, DrivetrainSound::SteeringCase, DrivetrainSound::BrakeL,
                  DrivetrainSound::BrakeR, DrivetrainSound::Linkage, DrivetrainSound::Hydraulics,
                  DrivetrainSound::MainClutch, DrivetrainSound::CouplingL, DrivetrainSound::CouplingR})
        for (size_t i = 0; i < leak.size(); ++i) leak[i] += raw[size_t(s)][i];
    const double pl[3] = {-1.0, 0.0, 1.9};   // common vehicle frame
    emit(leak, pl, true, 700.0, std::pow(10.0, -35 / 20.0));
    finishWav(a, stereo, 0.05);
    return 0;
}

// numpy.interp (xp increasing, clamped at the ends)
static double npInterp(double x, const std::vector<double>& xp, const std::vector<double>& fp) {
    if (xp.size() == 1 || x <= xp[0]) return fp[0];
    if (x >= xp.back()) return fp.back();
    size_t j = size_t(std::upper_bound(xp.begin(), xp.end(), x) - xp.begin()) - 1;
    const double slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    return slope * (x - xp[j]) + fp[j];
}

static int runAux(const Args& a) {
    using namespace tanksnd::auxil;
    std::string sc = a.s("scene", "all_aux_idle");
    Json root = Json::load(dataDir(a) + "/auxiliary.json");
    AuxParams P; P.load(root);
    const Json& S = root["scenes"][sc];
    if (S.isNull()) { std::printf("aux: unknown scene %s\n", sc.c_str()); return 2; }
    const std::string kind = S["kind"].str();
    const long long n = (long long)std::llround(S["dur"].num() * FS);
    const int nBlocks = int((n + BLOCK - 1) / BLOCK);
    const int parts = kind == "fan" ? AuxSound::PartFans : kind == "gen" ? AuxSound::PartGenerator
                    : kind == "turret" ? AuxSound::PartTraverse : kind == "smoke" ? AuxSound::PartSmokeFan
                    : AuxSound::PartAll;
    const int stage = S.has("stage") ? int(S["stage"].num()) : 1;
    // ---- inputs, exactly as scenarios.scene_list / run_scene build them
    std::vector<double> rx = S["rpm"][0].numArray(), ry = S["rpm"][1].numArray();
    std::vector<double> we(size_t(nBlocks) * BLOCK, 0.0), ped(we.size(), 0.0), hand(we.size(), 0.0), clutch(we.size(), 1.0);
    const double RPM = 2 * PI / 60;
    std::vector<double> hx, hy;
    if (S.has("hand_rpm")) { hx = S["hand_rpm"][0].numArray(); hy = S["hand_rpm"][1].numArray(); }
    double hsum = 0;
    for (long long i = 0; i < n; ++i) {
        const double t = double(i) / FS;
        const double rpm = rx.size() == 1 ? ry[0] : npInterp(t, rx, ry);
        we[size_t(i)] = rpm * RPM;
        if (S.has("pedal"))
            for (size_t q = 0; q < S["pedal"].size(); ++q) {
                const Json& g = S["pedal"][q];
                const double t0 = g[0].num(), t1 = g[1].num();
                const bool inc = g[3].num() != 0;
                if ((inc ? t >= t0 : t > t0) && t < t1) ped[size_t(i)] = g[2].num();
            }
        if (!hx.empty()) { hsum += npInterp(t, hx, hy) / 60 * 2 * PI; hand[size_t(i)] = hsum / FS; }
        if (S.has("clutch_off") && t > S["clutch_off"][0].num() && t < S["clutch_off"][1].num()) clutch[size_t(i)] = 0.0;
    }
    if (n > 0) {   // scenarios.smooth(pedal, 0.05): lfilter with zi = x[0] * a
        OnePoleLP sm; sm.a = std::exp(-1 / (root["pedal_tau"].num() * FS)); sm.y = ped[0];
        for (long long i = 0; i < n; ++i) ped[size_t(i)] = sm.tick(ped[size_t(i)]);
    }
    const double manual = S.has("manual") ? S["manual"].num() : 0.0;
    std::vector<double> man(BLOCK, manual);
    std::vector<double> smoke(we.size(), 0.0);         // smoke fan switch: (t >= a) & (t < b)
    if (S.has("switch_on"))
        for (long long i = 0; i < n; ++i) {
            const double t = double(i) / FS;
            smoke[size_t(i)] = (t >= S["switch_on"][0].num() && t < S["switch_on"][1].num()) ? 1.0 : 0.0;
        }
    std::vector<float> trSmoke;
    std::vector<std::pair<long long, AuxInput::PinKind>> pins;
    if (S.has("events"))
        for (size_t q = 0; q < S["events"].size(); ++q)
            pins.push_back({(long long)std::llround(S["events"][q][0].num() * FS),
                            S["events"][q][1].str() == "snap" ? AuxInput::Snap : AuxInput::Release});

    AuxSound snd; snd.init(P, parts, stage, uint64_t(a.d("seed", 0)));
    std::vector<std::vector<float>> raw(AuxSound::COUNT, std::vector<float>(size_t(n)));
    std::vector<std::vector<float>> ob(AuxSound::COUNT, std::vector<float>(BLOCK));
    float* outp[AuxSound::COUNT];
    for (int s = 0; s < AuxSound::COUNT; ++s) outp[s] = ob[s].data();
    std::vector<std::vector<float>> trFan(4), trMech(TraverseMechanics::NOUT);
    double cpu = 0;
    auto fsw = fanSwitches(a); size_t fi = 0;
    if (S.has("stage_switch"))          // scene's own switches (fan_stage_switch_2000rpm, review v4)
        for (size_t q = 0; q < S["stage_switch"].size(); ++q)
            fsw.push_back({S["stage_switch"][q][0].num(), int(S["stage_switch"][q][1].num())});
    std::stable_sort(fsw.begin(), fsw.end(), [](auto& x, auto& y) { return x.first < y.first; });
    for (int b = 0; b < nBlocks; ++b) {
        const long long o = (long long)b * BLOCK;
        while (fi < fsw.size() && fsw[fi].first <= double(o) / FS) snd.setFanStage(fsw[fi++].second);
        AuxInput in;
        in.engineRadPerSec = &we[size_t(o)];
        if (S.has("clutch_off")) in.fanClutch[0] = in.fanClutch[1] = &clutch[size_t(o)];
        in.pedal = &ped[size_t(o)];
        in.manual = man.data();
        in.handAngle = &hand[size_t(o)];
        if (S.has("switch_on")) in.smokeFan = &smoke[size_t(o)];
        for (auto& pe : pins)
            if (pe.first >= o && pe.first < o + BLOCK && in.nPin < 4) in.pin[in.nPin++] = {int(pe.first - o), pe.second};
        auto c0 = std::chrono::steady_clock::now();
        snd.process(in, outp);
        cpu += std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count();
        for (int s = 0; s < AuxSound::COUNT; ++s)
            for (int k = 0; k < BLOCK && o + k < n; ++k) raw[size_t(s)][size_t(o + k)] = ob[size_t(s)][size_t(k)];
        for (int k = 0; k < BLOCK; ++k) {
            if ((o + k) % 48 != 0 || o + k >= n) continue;
            if (parts & AuxSound::PartFans)
                for (int s = 0; s < 2; ++s) {
                    trFan[size_t(s)].push_back(float(snd.fans().sideW(s)[k]));
                    trFan[size_t(2 + s)].push_back(float(snd.fans().slip(s)[k]));
                }
            if (parts & AuxSound::PartTraverse)
                for (int q = 0; q < TraverseMechanics::NOUT; ++q) trMech[size_t(q)].push_back(float(snd.traverse().trace(q)[k]));
            if (kind == "smoke") trSmoke.push_back(float(snd.smokeFan().nrev()[k]));
        }
    }
    std::printf("aux %s (%s): %.1f s, %.2f %% of real time\n", sc.c_str(), kind.c_str(), n / FS, 100 * cpu / (n / FS));
    for (int s = 0; s < AuxSound::COUNT; ++s) {
        double ms = 0; for (float x : raw[size_t(s)]) ms += double(x) * x;
        ms /= std::max<double>(1, double(n));
        if (ms > 0) std::printf("  %-17s %6.1f dB re 20 uPa at 1 m\n", AuxSound::sourceName(s), 10 * std::log10(ms / 4e-10));
    }
    if (parts & AuxSound::PartTraverse) std::printf("  grit events %lld\n", snd.traverse().gritCount());
    if (a.has("raw")) {
        std::string d = a.s("raw", ".");
        for (int s = 0; s < AuxSound::COUNT; ++s) app::writeRaw(d + "/" + AuxSound::sourceName(s) + ".f32", raw[size_t(s)]);
        static const char* FN[4] = {"side_w0", "side_w1", "slip0", "slip1"};
        static const char* MN[TraverseMechanics::NOUT] = {"th_t", "w_t", "th_w", "w_w", "p", "q_relief", "T_c", "e", "T_drive"};
        if (parts & AuxSound::PartFans) for (int q = 0; q < 4; ++q) app::writeRaw(d + "/trace_" + FN[q] + ".f32", trFan[size_t(q)]);
        if (parts & AuxSound::PartTraverse)
            for (int q = 0; q < TraverseMechanics::NOUT; ++q) app::writeRaw(d + "/trace_" + MN[q] + ".f32", trMech[size_t(q)]);
        if (kind == "smoke") app::writeRaw(d + "/trace_smoke_nrev.f32", trSmoke);
        std::vector<std::pair<std::string, double>> fr; snd.forceStats(fr);
        FILE* g = std::fopen((d + "/forces_rms.txt").c_str(), "w");
        if (g) {
            for (auto& x : fr) std::fprintf(g, "%s %.9g\n", x.first.c_str(), x.second);
            if (parts & AuxSound::PartGenerator)
                for (long long e : snd.generator().relayEdges()) std::fprintf(g, "#relay %lld\n", e);
            std::fclose(g);
        }
    }
    // listening stand-in: one listener 10 m behind (fans, generator) or beside (traverse)
    std::vector<float> stereo(size_t(2 * n), 0.f);
    // common vehicle frame (auxsound/render.py EARS): rear (-13, 4, 1.6), side (-1.25, 9.411, 1.6)
    const double earRear[3] = {-13.0, 4.0, 1.6}, earSide[3] = {-1.25, 9.411, 1.6};
    const double* ear = (kind == "turret" || kind == "smoke") ? earSide : earRear;
    for (int s = 0; s < AuxSound::COUNT; ++s) {
        double pos[3]; snd.sourcePosition(s, pos);
        app::Emitter e; e.init(pos, ear, false, 0, 1);
        e.run(raw[size_t(s)].data(), int(n), stereo.data());
    }
    finishWav(a, stereo, 0.05);
    return 0;
}

#include <xmmintrin.h>
#include <pmmintrin.h>
int main(int argc, char** argv) {
    if (std::getenv("TANKSND_FTZ")) { _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON); _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON); }
    Args a = parse(argc, argv);
    if (a.cmd == "track") return runTrack(a);
    if (a.cmd == "drivetrain") { if (!a.has("scene") && argc > 2 && argv[2][0] != '-') a.kv["scene"].push_back(argv[2]); return runDrivetrain(a); }
    if (a.cmd == "aux") { if (!a.has("scene") && argc > 2 && argv[2][0] != '-') a.kv["scene"].push_back(argv[2]); return runAux(a); }
    if (a.cmd == "estart") { if (!a.has("scene") && argc > 2 && argv[2][0] != '-') a.kv["scene"].push_back(argv[2]); return runEstart(a); }
    std::printf("usage: tanksnd_render track|... [options]  (see the comment at the top of render_offline.cpp)\n");
    return a.cmd.empty() ? 0 : 2;
}
