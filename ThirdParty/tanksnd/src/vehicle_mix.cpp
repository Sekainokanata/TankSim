// The whole vehicle in one object (C API 6, tanksnd_vehicle_*): the parts of this library plus the
// host's engine sound, put together as the Python scenes do it.
//   outside  tank_propagation_sound tprop.sources / scripts/make_full_mix.py, ears of tprop.ear
//   guns     weapons.cpp at the listener, data/gun_shot.* (API 8), coax.* (API 11), bow_mg.* (API 15),
//            echo.cpp; where the projectiles arrive (API 14) impact.cpp
//   inside   tank_interior_sound isound.sources (the structure-borne forces, the engine block and, since
//            2026-12-23, the engine supports and the filtered gearbox mounts)
// Settings: data/vehicle_mix.json (tools/bake_vehicle_mix.py).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "tanksnd/dsp.hpp"
#include "tanksnd/rng.hpp"
#include "tanksnd/squeal.hpp"
#include "tanksnd/weapons.hpp"
#include "echo.hpp"
#include "impact.hpp"
#include "hand_run.hpp"
#include "start_run.hpp"
#include "vehicle_mix.hpp"

namespace tanksnd {
namespace {

constexpr int N = BLOCK;
using Buf = std::array<float, BLOCK>;

struct Destroy {
    void operator()(tanksnd_track* p) const { tanksnd_track_destroy(p); }
    void operator()(tanksnd_drivetrain* p) const { tanksnd_drivetrain_destroy(p); }
    void operator()(tanksnd_aux* p) const { tanksnd_aux_destroy(p); }
    void operator()(tanksnd_prop* p) const { tanksnd_prop_destroy(p); }
};
template <class T> using Handle = std::unique_ptr<T, Destroy>;

Sos sosOf(const Json& rows) {              // scipy sos rows [b0, b1, b2, 1, a1, a2] (empty: pass through)
    Sos s;
    if (rows.size() > s.s.size()) throw std::runtime_error("vehicle_mix.json: more than 8 sections");
    for (size_t i = 0; i < rows.size(); ++i) {
        const std::vector<double> r = rows[i].numArray();
        if (r.size() != 6) throw std::runtime_error("vehicle_mix.json: a section needs 6 numbers");
        s.s[i].b0 = r[0] / r[3]; s.s[i].b1 = r[1] / r[3]; s.s[i].b2 = r[2] / r[3]; s.s[i].a1 = r[4] / r[3]; s.s[i].a2 = r[5] / r[3];
    }
    s.n = int(rows.size());
    return s;
}

const char* wheelPart(double x) {          // isound.sources.track: which wheel point a source at X joins
    static const char* k[3] = {"front", "mid", "rear"};
    return k[std::clamp(int(-x / 1.4), 0, 2)];
}

// Combustion noise of the block into the engine bay (isound.sources.engine, 3): the sum of the 12
// cylinders' dp/dt, 150 Hz .. 5 kHz, held at the empirical level 30 log N + load law.
class EngineBlock {
public:
    void init(const Json& j, uint64_t seed) {
        rpm_ = j["rpm"].numArray(); load_ = j["load"].numArray(); rms_ = j["rms_pa_per_s"].numArray();
        step_ = j["step_deg"].num(); sig0_ = j["sigma_no_load"].num(); sig1_ = j["sigma_full_load"].num();
        ref_ = j["level_db_1m_2500rpm_full"].num();
        const Json& t = j["dpdphi"];
        for (size_t i = 0; i < t.size(); ++i) tab_.push_back(t[i].numArray());
        m_ = int(std::lround(720.0 / step_));
        if (tab_.size() != rpm_.size() * load_.size() || rms_.size() != tab_.size() || int(tab_[0].size()) != m_)
            throw std::runtime_error("vehicle_mix.json: engine_block size");
        cur_.assign(size_t(m_) + 1, 0.0);
        hp_ = butterHigh(2, j["hp_hz"].num()); lp_ = butterLow(2, j["lp_hz"].num());
        rng_.reseed(seed);
        amp_.fill(1.0);
    }
    void process(const double* omega, const double* load, float* out) {
        const double rpm = std::max(omega[N - 1], 0.0) * 30.0 / PI, ld = std::clamp(load[N - 1], 0.0, 1.0);
        int i, l; double fi, fl;
        seek(rpm_, rpm, i, fi); seek(load_, ld, l, fl);
        const size_t nl = load_.size(), a = size_t(i) * nl + size_t(l);
        const double w[4] = {(1 - fi) * (1 - fl), (1 - fi) * fl, fi * (1 - fl), fi * fl};
        const size_t row[4] = {a, a + 1, a + nl, a + nl + 1};
        const double *t0 = tab_[row[0]].data(), *t1 = tab_[row[1]].data(), *t2 = tab_[row[2]].data(), *t3 = tab_[row[3]].data();
        for (int k = 0; k < m_; ++k) cur_[size_t(k)] = w[0] * t0[k] + w[1] * t1[k] + w[2] * t2[k] + w[3] * t3[k];
        cur_[size_t(m_)] = cur_[0];
        double rms = 0;
        for (int q = 0; q < 4; ++q) rms += w[q] * rms_[row[q]];
        const double level = ref_ + 30 * std::log10(std::max(rpm, 300.0) / 2500.0) + 10 * std::log10(0.5 + 0.5 * std::max(ld, 0.05));
        const double g1 = 2e-5 * std::pow(10.0, level / 20) / std::max(rms, 1.0);
        if (g_ < 0) g_ = g1;
        const double dg = (g1 - g_) / N, sig = sig0_ + ld * (sig1_ - sig0_);
        for (int k = 0; k < N; ++k) {
            const double dps = omega[k] * 180.0 / PI;             // crank degrees per second
            th_ += dps / FS;
            if (th_ >= 720.0) th_ -= 720.0;
            double x = 0;
            for (int c = 0; c < 12; ++c) {
                double p = th_ + 60.0 * c;
                if (p >= 720.0) p -= 720.0;
                if (p < last_[size_t(c)]) amp_[size_t(c)] = 1 + sig * rng_.normal();     // a new cycle, at the gas exchange TDC
                last_[size_t(c)] = p;
                const double u = p / step_;
                const int q = std::min(int(u), m_ - 1);
                x += amp_[size_t(c)] * (cur_[size_t(q)] + (u - q) * (cur_[size_t(q) + 1] - cur_[size_t(q)]));
            }
            g_ += dg;
            out[k] = float(g_ * lp_.tick(hp_.tick(x * dps)));
        }
    }
private:
    static void seek(const std::vector<double>& v, double x, int& i, double& f) {
        i = 0;
        while (i + 2 < int(v.size()) && x >= v[size_t(i) + 1]) ++i;
        f = std::clamp((x - v[size_t(i)]) / (v[size_t(i) + 1] - v[size_t(i)]), 0.0, 1.0);
    }
    std::vector<double> rpm_, load_, rms_, cur_;
    std::vector<std::vector<double>> tab_;
    double step_ = 0.5, sig0_ = 0, sig1_ = 0, ref_ = 94, th_ = 0, g_ = -1;
    int m_ = 0;
    std::array<double, 12> amp_{}, last_{};
    Sos hp_, lp_;
    Rng rng_;
};

// Two ears around the head centre (tprop.ear, tprop.render): the arrival difference of points at
// +-a on the ear axis and the Brown & Duda head shadow.
class Head {
public:
    void init(const Json& j) {
        a_ = j["radius_m"].num(); amin_ = j["alpha_min"].num(); thmin_ = j["theta_min_deg"].num() * PI / 180;
        const double g = (C_AIR / a_) / FS;        // wc T / 2 with wc = 2 c / a
        b_ = g / (1 + g); a1_ = (g - 1) / (g + 1);
    }
    struct State { std::array<double, 64> h{}; int w = 0; double cos = 0, x1[2] = {}, y1[2] = {}; bool on = false; };
    void add(State& s, const float* x, double cosLeft, float* const* ear) const {
        if (!s.on) { s.cos = cosLeft; s.on = true; }
        const double dc = (cosLeft - s.cos) / N;
        double al0[2], dal[2];
        for (int e = 0; e < 2; ++e) {
            al0[e] = alpha(e ? -s.cos : s.cos);
            dal[e] = (alpha(e ? -cosLeft : cosLeft) - al0[e]) / N;
        }
        for (int k = 0; k < N; ++k) {
            s.h[size_t(s.w)] = x[k];
            s.cos += dc;
            for (int e = 0; e < 2; ++e) {
                const double d = 16.0 - (e ? -s.cos : s.cos) * a_ / C_AIR * FS;
                const int i = int(d);
                const double u = 1.0 - (d - i);                  // read between h[-(i+1)] and h[-i]
                const double y0 = at(s, i + 2), y1 = at(s, i + 1), y2 = at(s, i), y3 = at(s, i - 1);
                const double v = y1 + 0.5 * u * (y2 - y0 + u * (2 * y0 - 5 * y1 + 4 * y2 - y3 + u * (3 * (y1 - y2) + y3 - y0)));
                const double lp = b_ * (v + s.x1[e]) - a1_ * s.y1[e];
                s.x1[e] = v; s.y1[e] = lp;
                const double al = al0[e] + dal[e] * (k + 1);
                ear[e][k] += float(al * v + (1 - al) * lp);
            }
            s.w = (s.w + 1) & 63;
        }
    }
private:
    static double at(const State& s, int back) { return s.h[size_t((s.w - back) & 63)]; }
    double alpha(double c) const {
        const double th = std::min(std::acos(std::clamp(c, -1.0, 1.0)), thmin_);
        return (1 + amin_ / 2) + (1 - amin_ / 2) * std::cos(th / thmin_ * PI);
    }
    double a_ = 0.0875, amin_ = 0.1, thmin_ = 2.6, b_ = 0, a1_ = 0;
};

struct Tap { int sig = -1; float gain = 1; int group = 0; };   // sig = index into Frame::sig

// Everything begin hands to render. The host may keep several frames in flight, so that begin, its
// engine models and render of three consecutive blocks run on three threads.
struct Frame {
    std::vector<Buf> sig;                   // drivetrain, aux, track L, track R, engine (5), forces
    std::vector<float*> drv, aux, trk[2];   // the parts' output arrays, into sig
    std::array<double, BLOCK> omega{}, load{};
    std::array<double, BLOCK> pedal{}, smoke{}, fans{};          // for the auxiliaries
    int fanStage = 1;
    double pose[3] = {0, 0, 0}, turretDeg = 0;
    double accel[3] = {0, 0, 0};            // of the hull at the end of the block
    bool jump = false;
    int decided = -1;                       // tanksnd_vehicle_ignition
    std::array<int, 64> fired{};
    struct { bool on = false; int ammo = 0; double azimuth = 0, elevation = 0, delay = 0; } shot;
    enum { COAX = 0, BOW = 1, MGS = 2 };
    struct Mg { bool trigger = false; double azimuth = 0, elevation = 0, change = 0; };     // azimuth: of the bow gun alone
    std::array<Mg, MGS> mg{};
    static constexpr int HITS = 8;
    int hits = 0;
    std::array<Hit, HITS> hit{};
};

// One shot of the main gun while it sounds. The clock starts when the primer fires. Outside, the blast and
// the shock wave are worked out for the place of the listener when the shot is first heard there; the
// signals are the pressure at that place times the path length, put on the clock so that they arrive on
// time through the outdoor paths (which take off the length and the delay again).
struct Shot {
    static constexpr int DRAWN = int(1.1 * FS);
    bool on = false, ready = false;         // sounding; the outside is worked out
    long long t = 0;                        // clock at the start of the next block
    int ammo = 0;
    double pose[3] = {0, 0, 0}, turretDeg = 0;
    std::array<double, 3> muzzle{}, bore{};
    int late = 0;                           // samples added to everything outside, see prepare
    float jet = 0;                          // gain of the gas jet towards the listener
    struct Way { float gain = 1; int late = 0; };
    std::array<Way, 8> in{};                // of GunData::openings, against the shot that was baked
    bool echoed = false;                    // the surroundings have got it
    struct Path {
        Handle<tanksnd_prop> prop;
        std::array<double, 3> pos{};
        std::vector<float> dry;             // DRAWN samples from the clock's 0 + late
        Head::State head;
        bool on = false, running = false;
    } path[2];                              // 0 muzzle, 1 shock wave
};

// Asks the hills what they send back, a part in each block: all of it takes 0.5 ms, and the nearest of them answers
// after 90 ms.
struct Look {
    static constexpr int PARTS = 8;
    int part = PARTS;                       // the next one
    double from[3] = {}, to[3] = {}, bore[3] = {};
    int table = -1;                         // weap::Weapons::Table, -1: the same all round
    Echo::Answer answer{};
    Echo::Bands energy{};
    double delay = 0;                       // samples from the present block
    bool done() const { return part >= PARTS; }
    void go(const Echo& echo, const weap::Weapons& weapons) {
        echo.look(from, to, [&](const double* d) {
            if (table < 0) return 1.0;
            const double ct = std::clamp(d[0] * bore[0] + d[1] * bore[1] + d[2] * bore[2], -1.0, 1.0);
            return std::pow(10.0, weapons.directivityDb(ct, d[2], table) / 10);
        }, answer, part, PARTS);
        ++part;
    }
};

// An MG 34, beside the main gun or in the ball mount of the hull. It fires from the open bolt: the bolt waits at the rear, the trigger lets it run home, and
// after every round it stays at the rear if the trigger was let go meanwhile. After the last round of the belt it
// runs home on the empty chamber; then the belt is changed.
struct MachineGun {
    const MgData* data = nullptr;
    int hull = -1;                          // its muzzle in the tables of the hull
    Look look;
    weap::Weapons weapons;                  // with its trajectory: from the origin along x
    Rng rng;
    bool cycling = false, again = false;    // again: the bolt runs home for the next round
    bool changing = false, empty = false;   // a new belt is put in; the bolt has still to run home on the empty chamber
    double clock = 0, period = 1;           // samples since the last shot
    struct Voice { int part = 0, variant = 0; long long t = 0; bool on = false; };
    std::array<Voice, 32> voices;
    size_t next = 0;
    int last[MgData::PARTS] = {};
    std::vector<int> index;                 // of data->names in the interior bank
    std::vector<Buf> dry;                   // of data->names

    static constexpr int RING = 1 << 16, DRAWN = 1024, LATE = 240;          // LATE: the front of a blast is faster than sound
    struct Path {
        Handle<tanksnd_prop> prop;
        std::vector<float> ring;            // what is to be sent, from the present block on
        std::array<double, 3> pos{};
        Head::State head;
        int quiet = 1 << 20;                // blocks since the last round
        bool running = false;
    } path[2];                              // 0 muzzle, 1 shock wave
    size_t at = 0;                          // the present block in the rings
    std::array<float, DRAWN> drawn{};
    Echo::Bands energy{};
    int answered = 0;                       // rounds that may still use what the hills answer
    double due = 0;                         // of the round whose echo is not on its way yet, samples from the present block
    bool waits = false;

    void speak(int part, long long t) {
        const int of = data->variants[part];
        if (of < 1) return;
        int v = int(rng.uniform() * (of - 1));                              // any but the last one
        if (v >= last[part]) ++v;
        last[part] = v = std::min(v, of - 1);
        voices[next] = {part, v, t, true};
        next = (next + 1) % voices.size();
    }
    // a new belt lies in the gun after so many seconds, 0: it does
    void belt(double left) {
        if (left > 0 && !changing) {
            empty = true;
            speak(MgData::CHANGE, (long long)std::lround((data->change - left) * FS));
        } else if (left <= 0 && changing) {                                  // called off if much of it is still to come
            for (Voice& v : voices) if (v.on && v.part == MgData::CHANGE && v.t < (long long)((data->change - 0.5) * FS)) v.on = false;
        }
        changing = left > 0;
        if (!changing) empty = false;
    }
    // one block of the mechanism; returns the sample of a shot in it, or -1
    int cycle(bool trigger) {
        const double T = data->period * FS;
        if (changing) trigger = false;
        if (!cycling) {
            if (empty) { empty = false; speak(MgData::LOCK, (long long)std::lround(0.5 * T)); }
            if (!trigger) return -1;
            cycling = true; again = false; clock = data->sear * T; period = T;
        }
        if (!again && clock + N > 0.5 * T) {
            if (!trigger) {
                cycling = false;
                if (empty) { empty = false; speak(MgData::LOCK, (long long)std::lround(clock)); }
                return -1;
            }
            again = true;
            speak(MgData::LOCK, (long long)std::lround(clock));
        }
        int shot = -1;
        if (again && clock + N > period) {
            shot = std::clamp(int(std::ceil(period - clock)), 0, N - 1);
            clock -= period;
            period = T * std::max(0.5, 1 + data->jitter * rng.normal());
            again = false;
            speak(MgData::FIRE, -shot);
        }
        clock += N;
        return shot;
    }
    void draw(weap::Event e, int which, int shot) {
        e.tStart += shot / FS + LATE / FS - e.r / weapons.c();
        const int from = std::max(int(std::floor((e.tStart - 0.0045) * FS)), 0);
        if (from + DRAWN + N > RING) return;
        e.tStart -= from / FS;
        drawn.fill(0.f);
        weapons.render(e, drawn.data(), DRAWN, e.r);
        Path& p = path[which];
        for (size_t k = 0; k < size_t(DRAWN); ++k) p.ring[(at + size_t(from) + k) & (RING - 1)] += drawn[k];
        p.quiet = -(from + DRAWN) / N;
    }
};

struct Emitter {
    std::string name;
    std::array<double, 3> pos{};
    int hullSource = -1;
    std::vector<Tap> taps;
    double gain = 1;
    bool filtered = false;
    Sos lp;
    Handle<tanksnd_prop> prop;
    Head::State head;
    Buf dry{}, wet{};
    int quiet = 1 << 20;                    // blocks since the last sound
    bool running = false;
};
struct Point {                              // one point of the interior bank
    std::string rep;
    int index = -1;
    std::vector<Tap> taps;
    Buf dry{};
};

}  // namespace
}  // namespace tanksnd

using namespace tanksnd;

struct tanksnd_vehicle {
    Handle<tanksnd_drivetrain> drive;
    Handle<tanksnd_track> track[2];
    Handle<tanksnd_aux> aux;
    Frame frames[TANKSND_VEHICLE_FRAMES];
    int atDrv = 0, atAux = 0, atTrk[2] = {0, 0}, atEng = 0, nSig = 0;   // first index of each part in Frame::sig
    EngineBlock block;
    Head head;
    std::vector<Emitter> emitters;
    std::vector<Point> points;
    // structure-borne
    Sos mountHp;
    Biquad mountRoll;
    int engF[4] = {}, gbF[4] = {}, armF[2][8] = {}, barF[2][8] = {}, sprF[2] = {};     // Frame::sig indices
    double engG[4] = {}, gbG[4] = {}, armShare = 1, barShare = 0.5, sprShare = 0.25, trans = 0.3;
    // 2026-12-23: the gearbox mounts get the force above the cases' first wall mode only, each with its own
    // phase (isound.sources.mount_filters); the engine body's vibration through its supports
    // (isound.sources.engine_support_forces): the ring on the firewall and the two rear posts
    Sos gbHp, gbAp[4], supHp, supAp[2];
    int supF[3] = {};
    double supG[3] = {}, supA = 0, supX = 0;
    std::vector<int> stations;
    OnePoleLP stLp[2][8], spLp[2];
    Sos stopHp[2][8], noseHp[2];
    // state
    double pose[3] = {0, 0, 0}, trackY = 1.411, pedal = 0;
    std::array<double, BLOCK> v[2]{};
    bool apart = false;                     // tanksnd_vehicle_separate_auxiliaries
    int mask = TANKSND_GROUP_ALL, hullOn = 1, reflection = 1, ground = TANKSND_PROP_GROUND_SOIL;
    const tanksnd_data* data = nullptr;
    tanksnd_interior* interior = nullptr;
    double inside = 0;                      // 0 outside .. 1 inside
    struct Shake { Biquad f; double lever[3] = {}; };
    std::vector<Shake> shake;               // modes of the room driven by the hull's acceleration
    double shakeRho = 0, accel[3] = {};
    Sos shakeHp;
    bool started = false, restart = true, jump = true, hold = false;
    bool follow = false;                    // motion comes from the host (API 7)
    tanksnd_vehicle_motion motion{};
    Buf outE[2]{}, inE[2]{};
    // the main gun (API 8)
    const GunData* gun = nullptr;
    weap::Weapons weapons;
    Shot shots[2];
    decltype(Frame::shot) pending;
    std::vector<int> gunIndex;              // of GunData::inside in the interior bank
    int muzzleHull = -1;
    Buf gunDry{}, gunWet{};
    Echo echo;
    std::array<Look, 3> looks;              // for shots and bursts
    std::vector<Echo::Bands> shotEnergy;    // of each ammunition, blast and jet, mean over the directions
    std::array<Buf, Echo::SECTORS> echoes{};
    std::array<Head::State, Echo::SECTORS> echoHead;
    std::array<MachineGun, Frame::MGS> mgs; // API 11, 15
    std::array<Frame::Mg, Frame::MGS> mgNow;
    Impacts impacts;                        // API 14
    std::array<Head::State, Impacts::SLOTS> impactHead;
    std::array<double, 3> hatch{};          // where the sound of the outside is worked out, vehicle frame
    int waiting = 0;
    std::array<Hit, Frame::HITS> next{};
    std::vector<Echo::Bands> burstEnergy;   // of each ammunition, on the ground
    Buf hatchDry{};
    // the engine off and started (API 9)
    int engine = TANKSND_ENGINE_RUN;
    StartRun start;
    HandRun hand;                           // API 16
    TrackSqueal squeal[2];                  // API 18
    std::array<int, TrackSqueal::PLACES> squealAt{};
    double lastYaw = 0, yawRate = 0;
    std::array<float, 129> land{};          // API 17: heights of the ground from the vehicle to the listener
    bool hilly = false, landNew = false;
    double rise() const { return hilly ? double(land.back()) - land.front() : 0; }      // listener's ground over the vehicle's
    IntakeStartSound starterSound, handSound;
    EngineFrame startFrame;
    Buf starter{};

    int source(const std::string& part, const std::string& name) const {      // index into Frame::sig, -1 unknown
        auto find = [&](int count, const char* (*nm)(int), int at) {
            for (int i = 0; i < count; ++i) if (name == nm(i)) return at + i;
            return -1;
        };
        if (part == "drivetrain") return find(tanksnd_drivetrain_source_count(), tanksnd_drivetrain_source_name, atDrv);
        if (part == "aux") return find(tanksnd_aux_source_count(), tanksnd_aux_source_name, atAux);
        if (part == "track_L") return find(tanksnd_track_source_count(), tanksnd_track_source_name, atTrk[0]);
        if (part == "track_R") return find(tanksnd_track_source_count(), tanksnd_track_source_name, atTrk[1]);
        if (part == "engine") {
            static const char* k[5] = {"exhaust_L", "exhaust_R", "intake", "engine_block", "hand_starter"};
            for (int i = 0; i < 5; ++i) if (name == k[i]) return atEng + i;
        }
        return -1;
    }
    bool sourcePos(const std::string& part, const std::string& name, double p[3]) const {
        if (part == "drivetrain") {
            for (int i = 0; i < tanksnd_drivetrain_source_count(); ++i)
                if (name == tanksnd_drivetrain_source_name(i)) { tanksnd_drivetrain_source_position(i, p); return true; }
        } else if (part == "aux") {
            for (int i = 0; i < tanksnd_aux_source_count(); ++i)
                if (name == tanksnd_aux_source_name(i)) { tanksnd_aux_source_position(aux.get(), i, p); return true; }
        } else if (part == "track_L" || part == "track_R") {
            for (int i = 0; i < tanksnd_track_source_count(); ++i)
                if (name == tanksnd_track_source_name(i)) { tanksnd_track_source_position(track[part == "track_R"].get(), i, p); return true; }
        }
        return false;
    }
    static int partGroup(const std::string& part) {
        return part == "engine" ? TANKSND_GROUP_ENGINE : part == "drivetrain" ? TANKSND_GROUP_DRIVETRAIN
             : part == "aux" ? TANKSND_GROUP_AUX : TANKSND_GROUP_TRACK;
    }
    Tap tap(const Json& m, double gain = 1) const {
        Tap t;
        t.sig = source(m["part"].str(), m["source"].str());
        if (t.sig < 0) throw std::runtime_error("vehicle_mix.json: no source " + m["part"].str() + "/" + m["source"].str());
        t.group = partGroup(m["part"].str());
        t.gain = float(gain * (m.has("gain_db") ? std::pow(10.0, m["gain_db"].num() / 20) : 1.0));
        return t;
    }
    Point& point(const std::string& rep) {
        for (auto& p : points) if (p.rep == rep) return p;
        points.emplace_back();
        points.back().rep = rep;
        return points.back();
    }
    int force(const std::string& rep, int group) {
        Tap t; t.sig = nSig++; t.group = group;
        point(rep).taps.push_back(t);
        return t.sig;
    }

    void init(const tanksnd_data* d, int gear0, double rpm0, uint64_t seed) {
        const Json* jp = dataVehicleMix(d);
        if (!jp) throw std::runtime_error("no vehicle_mix.json in the data folder");
        const Json& J = *jp;
        data = d;
        drive.reset(tanksnd_drivetrain_create(d, gear0, rpm0, seed));
        aux.reset(tanksnd_aux_create(d, TANKSND_AUX_ALL, 1, seed + 1));
        for (int s = 0; s < 2; ++s) {
            track[s].reset(tanksnd_track_create(d, s, seed + 2 + uint64_t(s)));
            if (track[s]) { tanksnd_track_set_grouped(track[s].get(), 1); tanksnd_track_set_ground(track[s].get(), 2); }
            squeal[s].init(dataTrack(d), s, seed + 2);
        }
        if (!drive || !aux || !track[0] || !track[1]) throw std::runtime_error("a part could not be made");
        const char* const where[] = {"sprocket", "idler", "wheels_front", "wheels_mid", "wheels_rear"};
        for (int i = 0; i < tanksnd_track_source_count(); ++i)
            for (size_t p = 0; p < squealAt.size(); ++p) if (!std::strcmp(tanksnd_track_source_name(i), where[p])) squealAt[p] = i;
        atDrv = 0;
        atAux = atDrv + tanksnd_drivetrain_source_count();
        atTrk[0] = atAux + tanksnd_aux_source_count();
        atTrk[1] = atTrk[0] + tanksnd_track_source_count();
        atEng = atTrk[1] + tanksnd_track_source_count();
        nSig = atEng + 5;                       // the forces follow (force())
        block.init(J["engine_block"], seed + 4);
        head.init(J["head"]);
        trackY = J["track_y"].num();

        // ---- outside
        const Json& E = J["emitters"];
        emitters.resize(E.size());
        for (size_t i = 0; i < E.size(); ++i) {
            const Json& e = E[i];
            Emitter& m = emitters[i];
            m.name = e["name"].str();
            m.gain = e.has("gain_db") ? std::pow(10.0, e["gain_db"].num() / 20) : 1.0;
            if (e.has("lowpass_hz")) { m.filtered = true; m.lp = butterLow(2, e["lowpass_hz"].num()); }
            const Json& M = e["members"];
            for (size_t k = 0; k < M.size(); ++k) m.taps.push_back(tap(M[k], m.gain));
            if (e.has("by_x")) {
                const Json& B = e["by_x"];
                for (size_t k = 0; k < B.size(); ++k) {
                    double p[3];
                    sourcePos(B[k]["part"].str(), B[k]["source"].str(), p);
                    if (m.name.find(std::string("_") + wheelPart(p[0]) + "_") != std::string::npos) m.taps.push_back(tap(B[k], m.gain));
                }
            }
            if (e.has("pos")) {
                for (size_t k = 0; k < 3; ++k) m.pos[k] = e["pos"][k].num();
            } else {                            // one member's position, or the mean of all
                int n = 0;
                for (size_t k = 0; k < M.size(); ++k) {
                    if (e.has("pos_of") && M[k]["source"].str() != e["pos_of"].str()) continue;
                    double p[3];
                    if (!sourcePos(M[k]["part"].str(), M[k]["source"].str(), p)) continue;
                    for (size_t q = 0; q < 3; ++q) m.pos[q] += p[q];
                    ++n;
                }
                if (!n) throw std::runtime_error("vehicle_mix.json: no position for " + m.name);
                for (auto& q : m.pos) q /= n;
            }
            const std::string kind = e["kind"].str();
            m.prop.reset(tanksnd_prop_create(d, m.pos.data(), kind == "exhaust" ? TANKSND_PROP_EXHAUST
                                             : kind == "grille" ? TANKSND_PROP_GRILLE : TANKSND_PROP_OMNI, 3.0));
            if (!m.prop) throw std::runtime_error("no propagation.json in the data folder");
            m.hullSource = e["hull"].str().empty() ? -1 : tanksnd_hull_source_index(d, e["hull"].str().c_str());
        }
        starterSound.init(*dataStart(d), IntakeStartSound::Electric, seed + 5);
        start.begin(*dataStart(d));             // allocates
        handSound.init(*dataStart(d), IntakeStartSound::Inertia, seed + 10);
        hand.init(*dataStart(d));
        gun = dataGun(d);
        if (gun) {
            weapons.load(gun->weapons);
            muzzleHull = tanksnd_hull_source_index(d, "muzzle");
            gunIndex.assign(gun->inside.size(), -1);
            impacts.init(d, gun->weapons, seed + 8);
            hatch = {gun->turret[0], gun->turret[1], gun->trunnion[2] + 0.6};       // the roof of the turret
            for (Shot& s : shots) for (auto& p : s.path) {
                p.prop.reset(tanksnd_prop_create(d, gun->muzzle.data(), TANKSND_PROP_OMNI, 3.0));
                tanksnd_prop_set_minimum_phase(p.prop.get(), 1);
                p.dry.assign(size_t(Shot::DRAWN), 0.f);
            }
        }
        mgs[Frame::COAX].data = gun ? dataCoax(d) : nullptr;
        mgs[Frame::BOW].data = gun ? dataBowMg(d) : nullptr;
        for (size_t q = 0; q < mgs.size(); ++q) {
            MachineGun& g = mgs[q];
            if (!g.data) continue;
            g.weapons.load(gun->weapons);
            g.weapons.useMg34();
            g.weapons.fly({0, 0, 0}, {1, 0, 0}, 0);
            g.rng.reseed(q == Frame::COAX ? seed + 7 : seed + 9);
            g.index.assign(g.data->names.size(), -1);
            g.dry.assign(g.data->names.size(), Buf{});
            g.hull = tanksnd_hull_source_index(d, q == Frame::COAX ? "coax_mg" : "hull_mg");
            for (auto& p : g.path) {
                p.prop.reset(tanksnd_prop_create(d, g.data->muzzle.data(), TANKSND_PROP_OMNI, 3.0));
                tanksnd_prop_set_minimum_phase(p.prop.get(), 1);
                if (g.data->swings) tanksnd_prop_set_front(p.prop.get(), g.data->front);
                p.pos = g.data->muzzle;
                p.ring.assign(size_t(MachineGun::RING), 0.f);
            }
        }
        if (gun && dataSurroundings(d)) {
            echo.init(*dataSurroundings(d), seed + 6);
            std::vector<float> wave(size_t(FS), 0.f);
            for (int t = 0; t < int(FS); t += N) gun->add(gun->jet, t, 1.f, &wave[size_t(t)]);
            const Echo::Bands jet = Echo::bandsOf(wave.data(), int(FS) / N * N);
            auto blast = [&](double energy, weap::Weapons::Table table) {
                constexpr double far = 100;             // m, where the blast is sound
                const weap::BlastInfo b = weapons.muzzleEvent(energy, far, 0, 0, table);
                weap::Event e;
                e.a = b.peakPa; e.T = b.T; e.tau = b.rise; e.r = far; e.segDur = 8 * b.T + 0.04; e.tStart = 0.01;
                std::fill(wave.begin(), wave.end(), 0.f);
                weapons.render(e, wave.data(), int(FS), far * std::pow(10.0, -b.dirDb / 20));
                return Echo::bandsOf(wave.data(), int(FS));
            };
            for (int a = 0; a < weapons.ammoCount(); ++a) {
                Hit h;
                h.shell = a; h.bursts = true;
                std::fill(wave.begin(), wave.end(), 0.f);
                impacts.burst(h, 100, wave.data(), int(FS), 0.01);
                burstEnergy.push_back(Echo::bandsOf(wave.data(), int(FS)));
                for (double& e : burstEnergy.back()) e *= 4;                         // the ground's half, see impact.hpp
            }
            for (MachineGun& g : mgs) if (g.data) g.energy = blast(g.weapons.mg34("blast_energy"), weap::Weapons::MG34);
            for (int a = 0; a < weapons.ammoCount(); ++a) {
                shotEnergy.push_back(blast(weapons.energyBudget(a).E_blast, weap::Weapons::BLAST));
                for (size_t k = 0; k < jet.size(); ++k) shotEnergy.back()[k] += jet[k];
            }
        }
        outdoor();

        // ---- inside
        const Json& I = J["interior"];
        for (size_t i = 0; i < I.size(); ++i) {
            std::string rep = I[i]["rep"].str();
            const size_t at = rep.find("@x");
            if (at != std::string::npos) {
                double p[3];
                sourcePos(I[i]["part"].str(), I[i]["source"].str(), p);
                rep.replace(at, 2, wheelPart(p[0]));
            }
            point(rep).taps.push_back(tap(I[i]));
        }
        const Json& M = J["engine_mounts"];
        {   // roll mount: (2 z wn s + wn^2) / (s^2 + 2 z wn s + wn^2), bilinear, as scipy.signal.bilinear
            const double wn = 2 * PI * M["fn_hz"].num(), z = M["zeta"].num(), K = 2 * FS;
            const double a0 = K * K + 2 * z * wn * K + wn * wn;
            mountRoll.b0 = (2 * z * wn * K + wn * wn) / a0; mountRoll.b1 = 2 * wn * wn / a0; mountRoll.b2 = (wn * wn - 2 * z * wn * K) / a0;
            mountRoll.a1 = (2 * wn * wn - 2 * K * K) / a0; mountRoll.a2 = (K * K - 2 * z * wn * K + wn * wn) / a0;
            mountHp = butterHigh(2, M["hp_hz"].num());
            const double g = M["junction"].num() / M["spacing_m"].num();
            const Json& G = J["gearbox_mounts"];
            gbHp = sosOf(G["hp_sos"]);
            for (size_t i = 0; i < 4; ++i) {
                engF[i] = force(M["points"][i][0].str(), TANKSND_GROUP_ENGINE);
                engG[i] = g * M["points"][i][1].num();
                const Json& q = G["points"][i];
                gbF[i] = force(q["name"].str(), TANKSND_GROUP_DRIVETRAIN);
                gbG[i] = q["gain"].num();
                gbAp[i] = sosOf(q["allpass_sos"]);
            }
            const Json& S = J["engine_support"];
            supHp = sosOf(S["hp_sos"]);
            supA = S["lp_a"].num();
            supF[0] = force(S["ring"]["name"].str(), TANKSND_GROUP_ENGINE);
            supG[0] = S["ring"]["gain"].num();
            for (size_t i = 0; i < 2; ++i) {
                const Json& q = S["posts"][i];
                supF[1 + i] = force(q["name"].str(), TANKSND_GROUP_ENGINE);
                supG[1 + i] = q["gain"].num();
                supAp[i] = sosOf(q["allpass_sos"]);
            }
        }
        const Json& T = J["track_structure"];
        trans = T["transmissibility"].num(); armShare = T["arm_share"].num(); barShare = T["torsion_bar_share"].num();
        sprShare = T["sprocket_share"].num();
        for (double s : T["stations"].numArray()) stations.push_back(int(s));
        for (int s = 0; s < 2; ++s) {
            const std::string sd = s ? "_R" : "_L";
            for (int i : stations) {
                armF[s][i] = force("arm" + std::to_string(i + 1) + sd, TANKSND_GROUP_TRACK);
                barF[s][i] = force("tbar" + std::to_string(i + 1) + sd, TANKSND_GROUP_TRACK);
                stLp[s][i].set(T["station_lowpass_hz"].num());
                stopHp[s][i] = butterHigh(2, 20);          // the weight itself makes no sound
            }
            sprF[s] = force("sprocket_mount" + sd, TANKSND_GROUP_TRACK);
            spLp[s].set(T["sprocket_lowpass_hz"].num());
            noseHp[s] = butterHigh(2, 20);
        }
        const Json& H = J["hull_shake"];
        shakeRho = H["rho"].num();
        shakeHp = butterHigh(1, 8);
        for (size_t i = 0; i < H["modes"].size(); ++i) {
            const Json& m = H["modes"][i];
            Shake s;
            // w^2 / (s^2 + 2 z w s + w^2), bilinear
            const double w = 2 * PI * m["f"].num(), z = m["zeta"].num(), K = 2 * FS, a0 = K * K + 2 * z * w * K + w * w;
            s.f.b0 = s.f.b2 = w * w / a0; s.f.b1 = 2 * w * w / a0;
            s.f.a1 = 2 * (w * w - K * K) / a0; s.f.a2 = (K * K - 2 * z * w * K + w * w) / a0;
            for (size_t k = 0; k < 3; ++k) s.lever[k] = m["lever_m"][k].num();
            shake.push_back(s);
        }
        for (Frame& f : frames) {
            f.sig.assign(size_t(nSig), Buf{});
            auto ptrs = [&](std::vector<float*>& p, int at, int n) { for (int i = 0; i < n; ++i) p.push_back(f.sig[size_t(at + i)].data()); };
            ptrs(f.drv, atDrv, tanksnd_drivetrain_source_count());
            ptrs(f.aux, atAux, tanksnd_aux_source_count());
            for (int s = 0; s < 2; ++s) ptrs(f.trk[s], atTrk[s], tanksnd_track_source_count());
        }
    }

    void outdoor() {
        tanksnd_prop_env env;
        tanksnd_prop_env_default(&env);
        env.ground = ground;
        env.reflection = reflection;
        if (gun) impacts.setEnvironment(env);
        for (auto& m : emitters) {
            tanksnd_prop_set_env(m.prop.get(), &env);
            tanksnd_prop_set_hull(m.prop.get(), data, hullOn ? m.hullSource : -1, 0, 0);
        }
        if (gun) for (Shot& s : shots) for (auto& p : s.path) {
            tanksnd_prop_set_env(p.prop.get(), &env);
            tanksnd_prop_set_hull(p.prop.get(), data, hullOn && &p == s.path ? muzzleHull : -1, 0, 0);
        }
        for (MachineGun& g : mgs) if (g.data) for (auto& p : g.path) {
            tanksnd_prop_set_env(p.prop.get(), &env);
            tanksnd_prop_set_hull(p.prop.get(), data, hullOn && &p == g.path ? g.hull : -1, 0, 0);
        }
    }

    void begin(Frame& f, const tanksnd_vehicle_input& in) {
        tanksnd_drivetrain_process_follow(drive.get(), &in.driver, follow ? &motion.drive : nullptr, f.drv.data());
        if (follow && motion.drive.jump) jump = true;
        const double* vx = tanksnd_drivetrain_vehicle_speed(drive.get());
        const double* yr = tanksnd_drivetrain_yaw_rate(drive.get());
        for (int k = 0; k < N; ++k) {
            v[0][size_t(k)] = std::fabs(vx[k] - yr[k] * trackY);
            v[1][size_t(k)] = std::fabs(vx[k] + yr[k] * trackY);
            if (!hold && !follow) {
                pose[0] += vx[k] * std::cos(pose[2]) / FS;
                pose[1] += vx[k] * std::sin(pose[2]) / FS;
                pose[2] += yr[k] / FS;
            }
            pedal += (std::clamp(in.traverse_pedal, -1.0, 1.0) - pedal) / (0.05 * FS);
            f.pedal[size_t(k)] = pedal;
            f.smoke[size_t(k)] = in.smoke_fan ? 1.0 : 0.0;
        }
        if (follow) std::copy_n(motion.pose, 3, pose);
        for (int s = 0; s < 2; ++s) {
            if (follow) tanksnd_track_on_ground(track[s].get(), motion.slide[s], motion.end_force[s], motion.hit[s]);
            if (follow) tanksnd_track_process_follow(track[s].get(), v[s].data(), motion.wheel_rise[s], motion.wheel_rate[s],
                                                     motion.wheel_load[s], motion.stop_force[s], motion.drive.jump, N, f.trk[s].data());
            else tanksnd_track_process(track[s].get(), v[s].data(), nullptr, N, f.trk[s].data());
        }
        squeals(f, vx[N - 1], yr[N - 1]);
        std::copy_n(tanksnd_drivetrain_engine_omega(drive.get()), N, f.omega.begin());
        std::copy_n(tanksnd_drivetrain_v1_load(drive.get()), N, f.load.begin());
        f.fanStage = tanksnd_drivetrain_fan_stage(drive.get());
        f.fans.fill(tanksnd_drivetrain_fans(drive.get()));
        f.turretDeg = in.turret_azimuth * 180 / PI;
        if (!apart) auxiliaries(f);
        block.process(f.omega.data(), f.load.data(), f.sig[size_t(atEng) + 3].data());
        forces(f);
        ignition(f);
        std::copy(pose, pose + 3, f.pose);
        for (int q = 0; q < 3; ++q) f.accel[q] = follow ? motion.accel[q] : 0;
        f.jump = jump;
        jump = false;
        f.shot = pending;
        pending.on = false;
        f.mg = mgNow;
        f.hits = waiting;
        std::copy_n(next.begin(), waiting, f.hit.begin());
        waiting = 0;
    }

    void squeals(Frame& f, double vx, double yr) {
        if (follow) {                                        // the hull turns less than the difference of the tracks says
            const double turned = std::remainder(pose[2] - lastYaw, 2 * PI);
            yawRate = motion.drive.jump ? 0 : turned / (N / FS);
        } else yawRate = yr;
        lastYaw = pose[2];
        for (int s = 0; s < 2; ++s) {
            TrackSqueal::Input q;
            q.speed = v[s].data();
            q.backwards = vx + (s ? yr : -yr) * trackY < 0;
            q.pull = tanksnd_drivetrain_track_pull(drive.get(), s);
            q.yawRate = yawRate;
            q.ground = ground > 3 ? 2 : ground;
            if (follow) {
                std::copy_n(motion.wheel_load[s], 8, q.load);
                std::copy_n(motion.end_force[s], 2, q.endForce);
            }
            float* out[TrackSqueal::PLACES];
            for (size_t p = 0; p < squealAt.size(); ++p) out[p] = f.trk[s][size_t(squealAt[p])];
            squeal[s].process(q, N, out);
        }
    }

    void auxiliaries(Frame& f) {
        tanksnd_aux_input ai{};
        ai.engine_rad_per_sec = f.omega.data();
        ai.pedal = f.pedal.data();
        ai.smoke_fan = f.smoke.data();
        ai.fan_clutch[0] = ai.fan_clutch[1] = f.fans.data();
        ai.turret_azimuth = f.turretDeg * PI / 180;
        if (tanksnd_aux_fan_stage(aux.get()) != f.fanStage) tanksnd_aux_set_fan_stage(aux.get(), f.fanStage);
        tanksnd_aux_process(aux.get(), &ai, f.aux.data());
    }

    void ignition(Frame& f) {
        f.decided = engine == TANKSND_ENGINE_STOP || engine == TANKSND_ENGINE_HAND_CRANK ? -2 : -1;
        const bool byHand = engine == TANKSND_ENGINE_HAND_LEVER;
        Buf& port = f.sig[size_t(atEng) + 4];
        port.fill(0.f);
        if (engine == TANKSND_ENGINE_START) {
            start.process(startFrame);
            sounds(f, starterSound);
        } else if (byHand || engine == TANKSND_ENGINE_HAND_CRANK || (engine == TANKSND_ENGINE_STOP && hand.turning())) {
            hand.process(startFrame);                    // the flywheel is heard as long as it turns
            sounds(f, handSound);
            port = starter;
        }
        if (engine == TANKSND_ENGINE_START || byHand) {
            f.decided = std::min(startFrame.nEv, int(f.fired.size()));
            std::copy_n(startFrame.evFired.begin(), f.decided, f.fired.begin());
        }
        // the pinion has run down, all cylinders burn
        if ((engine == TANKSND_ENGINE_START && start.sinceRelease() > 1.5) || (byHand && hand.sinceRelease() > 1.5)) engine = TANKSND_ENGINE_RUN;
        if (byHand && (engine == TANKSND_ENGINE_RUN || hand.failed())) {
            hand.rest();
            if (engine != TANKSND_ENGINE_RUN) engine = TANKSND_ENGINE_STOP;
        }
    }
    void sounds(Frame& f, IntakeStartSound& s) {
        float* out[IntakeStartSound::COUNT] = {};
        out[IntakeStartSound::Starter] = starter.data();
        s.process(startFrame, out);
        float* bay = f.sig[size_t(atEng) + 3].data();
        for (int k = 0; k < N; ++k) bay[k] += starter[size_t(k)];
    }

    void forces(Frame& fr) {
        auto at = [&](int i) { return fr.sig[size_t(i)].data(); };
        const double* T = tanksnd_drivetrain_engine_torque(drive.get());
        const double* mf = tanksnd_drivetrain_mount_force(drive.get());
        const float* blk = fr.sig[size_t(atEng) + 3].data();          // the engine block (EngineBlock::process)
        for (int k = 0; k < N; ++k) {
            const double F = mountRoll.tick(mountHp.tick(T[k]));
            const double m = gbHp.tick(mf[k]);
            for (int i = 0; i < 4; ++i) {
                at(engF[i])[k] = float(engG[i] * F);
                at(gbF[i])[k] = float(gbG[i] * gbAp[i].tick(m));
            }
            supX = (1 - supA) * supHp.tick(blk[k]) + supA * supX;                   // displacement of the block (x K / wc in the gain)
            at(supF[0])[k] = float(supG[0] * supX);
            at(supF[1])[k] = float(supG[1] * supAp[0].tick(supX));
            at(supF[2])[k] = float(supG[2] * supAp[1].tick(supX));
        }
        for (int s = 0; s < 2; ++s) {
            for (int i : stations) {
                const double* f = tanksnd_track_station_force(track[s].get(), i);
                const double* stop = tanksnd_track_hull_force(track[s].get(), i);      // on the hull itself
                for (int k = 0; k < N; ++k) {
                    const double h = stLp[s][i].tick(f[k]) * trans + stopHp[s][i].tick(stop[k]);
                    at(armF[s][i])[k] = float(armShare * h);
                    at(barF[s][i])[k] = float(barShare * h);
                }
            }
            const double* f = tanksnd_track_sprocket_force(track[s].get());
            const double* nose = tanksnd_track_hull_force(track[s].get(), 8);
            for (int k = 0; k < N; ++k) at(sprF[s])[k] = float(sprShare * (trans * spLp[s].tick(f[k]) + noseHp[s].tick(nose[k])));
        }
    }

    bool sum(const Frame& f, const std::vector<Tap>& taps, Buf& out) const {          // false if silent
        out.fill(0.f);
        float peak = 0;
        for (const Tap& t : taps) {
            if (!(t.group & mask)) continue;
            const Buf& x = f.sig[size_t(t.sig)];
            for (int k = 0; k < N; ++k) out[size_t(k)] += t.gain * x[size_t(k)];
        }
        for (float x : out) peak = std::max(peak, std::fabs(x));
        return peak > 1e-9f;
    }

    // where a point of the gun (turret forward, gun level) is, and the direction of the bore
    void aim(const std::array<double, 3>& p, double azimuth, double elevation, std::array<double, 3>& at, std::array<double, 3>& bore) const {
        const double ca = std::cos(azimuth), sa = std::sin(azimuth), ce = std::cos(elevation), se = std::sin(elevation);
        const double lx = p[0] - gun->trunnion[0], lz = p[2] - gun->trunnion[2];
        const double x = gun->trunnion[0] - gun->turret[0] + lx * ce - lz * se, y = p[1] - gun->turret[1];     // from the turret's axis
        at = {gun->turret[0] + ca * x - sa * y, gun->turret[1] + sa * x + ca * y, gun->trunnion[2] + lx * se + lz * ce};
        bore = {ce * ca, ce * sa, se};
    }

    // ---- the main gun
    void startShot(const Frame& f) {
        Shot& s = shots[0].on && (!shots[1].on || shots[0].t < shots[1].t) ? shots[1] : shots[0];     // the free or the older one
        s.on = true; s.ready = false; s.echoed = false;
        s.t = -(long long)std::lround(std::max(f.shot.delay, 0.0) * FS);
        s.ammo = f.shot.ammo;
        std::copy(f.pose, f.pose + 3, s.pose);
        s.turretDeg = f.shot.azimuth * 180 / PI;
        aim(gun->muzzle, f.shot.azimuth, f.shot.elevation, s.muzzle, s.bore);
        for (size_t i = 0; i < gun->openings.size(); ++i) {
            const GunData::Opening& o = gun->openings[i];
            std::array<double, 3> at = o.pos, level, bore;
            if (o.turret) {
                const double ca = std::cos(f.shot.azimuth), sa = std::sin(f.shot.azimuth), x = at[0] - gun->turret[0], y = at[1] - gun->turret[1];
                at[0] = gun->turret[0] + ca * x - sa * y; at[1] = gun->turret[1] + sa * x + ca * y;
            }
            aim(gun->muzzle, 0, 0, level, bore);
            const auto now = blastAt(s.muzzle, s.bore, at, s.ammo), baked = blastAt(level, bore, o.pos, weapons.ammoIndex(gun->ammo));
            s.in[i] = {float(now[0] / baked[0]), int(std::lround((now[1] - baked[1]) * FS))};
        }
        for (auto& p : s.path) p.running = false;
    }
    std::array<double, 2> blastAt(const std::array<double, 3>& muzzle, const std::array<double, 3>& bore, const std::array<double, 3>& at, int ammo) const {
        double ct, el, r;
        weap::Weapons::directionTerms(muzzle, bore, at, ct, el, r);
        const weap::BlastInfo b = weapons.muzzleEvent(weapons.energyBudget(ammo).E_blast, r, ct, el, weap::Weapons::BLAST);
        return {b.peakPa, weapons.arrivalTime(r, b.Edir)};
    }
    void prepare(Shot& s, const tanksnd_vehicle_listener& L) {
        s.ready = true;
        const double c = std::cos(s.pose[2]), q = std::sin(s.pose[2]), dx = L.pos[0] - s.pose[0], dy = L.pos[1] - s.pose[1];
        const weap::Vec3 at{c * dx + q * dy, -q * dx + c * dy, L.pos[2] + rise()};
        const weap::Shot w = weapons.mainGunShot(s.ammo, s.muzzle, s.bore, at, gun->leaves);
        // a strong blast is faster than sound: near the muzzle the barrel time covers the lead, further away
        // all of the outside comes a few ms later instead (tens of ms after the light at such distances)
        double first = gun->leaves;
        for (int i = 0; i < w.count; ++i) first = std::min(first, w.ev[i].tStart - w.ev[i].r / weapons.c());
        s.late = int(std::ceil(std::max(0.0, 0.002 - first) * FS));
        for (auto& p : s.path) std::fill(p.dry.begin(), p.dry.end(), 0.f);
        for (int i = 0; i < w.count; ++i) {
            weap::Event e = w.ev[i];
            e.tStart += s.late / FS - e.r / weapons.c();
            weapons.render(e, s.path[e.kind == 2].dry.data(), Shot::DRAWN, e.r);
        }
        s.path[0].on = true; s.path[0].pos = s.muzzle;
        s.path[1].on = w.shock.valid;
        if (w.shock.valid) s.path[1].pos = w.shock.xEmit;
        double ct, el, r;
        weap::Weapons::directionTerms(s.muzzle, s.bore, at, ct, el, r);
        s.jet = float(std::pow(10.0, weapons.directivityDb(ct, el, weap::Weapons::BLAST) / 20));
        for (auto& p : s.path) { tanksnd_prop_set_position(p.prop.get(), p.pos.data()); p.running = false; }
    }
    Look& freeLook() {                      // or the one that has done least
        Look* l = &looks[0];
        for (Look& q : looks) if (q.done() || (!l->done() && q.part < l->part)) l = &q;
        l->part = 0;
        return *l;
    }
    static void place(Look& l, const double* pose3, const std::array<double, 3>& muzzle, const std::array<double, 3>& bore3, weap::Weapons::Table table,
                      const tanksnd_vehicle_listener& L) {
        const double c = std::cos(pose3[2]), q = std::sin(pose3[2]);
        l.from[0] = pose3[0] + c * muzzle[0] - q * muzzle[1]; l.from[1] = pose3[1] + q * muzzle[0] + c * muzzle[1]; l.from[2] = muzzle[2];
        l.bore[0] = c * bore3[0] - q * bore3[1]; l.bore[1] = q * bore3[0] + c * bore3[1]; l.bore[2] = bore3[2];
        std::copy_n(L.pos, 3, l.to);
        l.table = table; l.part = 0;
    }
    void sendBack(Shot& s, const tanksnd_vehicle_listener& L) {
        s.echoed = true;
        Look& l = freeLook();
        place(l, s.pose, s.muzzle, s.bore, weap::Weapons::BLAST, L);
        l.energy = shotEnergy[size_t(s.ammo)];
        l.delay = gun->leaves * FS + s.late + tanksnd_prop_latency() - double(s.t);
    }
    void askTheHills() {
        for (Look& l : looks) {
            if (l.done()) continue;
            l.go(echo, weapons);
            if (l.done()) echo.add(l.answer, l.energy, l.delay);
            l.delay -= N;
        }
        for (MachineGun& g : mgs) {
            if (!g.look.done()) g.look.go(echo, weapons);
            if (g.waits && g.look.done()) { echo.add(g.look.answer, g.energy, g.due); g.waits = false; }
            g.due -= N;
        }
    }
    void echoOutside(const tanksnd_vehicle_listener& L, float* const* ear) {
        if (!echo.sounding()) return;
        echo.process(echoes);
        for (int s = 0; s < Echo::SECTORS; ++s) {
            const auto d = Echo::direction(s);
            head.add(echoHead[size_t(s)], echoes[size_t(s)].data(), d[0] * L.left[0] + d[1] * L.left[1], ear);
        }
    }
    void gunOutside(const tanksnd_vehicle_listener& L, float* const* ear) {
        for (Shot& s : shots) {
            if (!s.on) continue;
            if (!s.ready) prepare(s, L);
            if (!s.echoed && echo.loaded()) sendBack(s, L);
            const double c = std::cos(s.pose[2]), q = std::sin(s.pose[2]);
            for (auto& p : s.path) {
                if (!p.on) continue;
                gunDry.fill(0.f);
                for (int k = 0; k < N; ++k) if (s.t + k >= 0 && s.t + k < Shot::DRAWN) gunDry[size_t(k)] = p.dry[size_t(s.t + k)];
                if (&p == s.path) gun->add(gun->jet, s.t - s.late, s.jet, gunDry.data());
                if (!p.running || restart) { tanksnd_prop_reset(p.prop.get(), s.pose, L.pos); p.head = Head::State{}; p.running = true; }
                tanksnd_prop_set_turret(p.prop.get(), s.turretDeg);
                tanksnd_prop_process(p.prop.get(), gunDry.data(), N, s.pose, L.pos, gunWet.data());
                const double w[3] = {s.pose[0] + c * p.pos[0] - q * p.pos[1] - L.pos[0], s.pose[1] + q * p.pos[0] + c * p.pos[1] - L.pos[1],
                                     p.pos[2] - L.pos[2] - rise()};
                const double r = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
                head.add(p.head, gunWet.data(), (w[0] * L.left[0] + w[1] * L.left[1] + w[2] * L.left[2]) / std::max(r, 1e-3), ear);
            }
        }
    }
    void gunInside() {
        for (const Shot& s : shots) {
            if (!s.on) continue;
            for (size_t i = 0; i < gunIndex.size(); ++i) {
                if (gunIndex[i] < 0) continue;
                Shot::Way w;
                for (size_t o = 0; o < gun->openings.size(); ++o) if (gun->openings[o].signal == i) w = s.in[o];
                gunDry.fill(0.f);
                if (gun->add(gun->inside[i], s.t - w.late, w.gain, gunDry.data())) tanksnd_interior_add_input(interior, gunIndex[i], gunDry.data(), 1.f);
            }
        }
    }

    // ---- the machine guns
    // where the muzzle of one is, and the direction of its bore: the coaxial one goes with turret and main gun, the one
    // in the hull swings about its ball, whatever the turret does
    void point(const MachineGun& g, const Frame& f, const Frame::Mg& now, std::array<double, 3>& muzzle, std::array<double, 3>& bore) const {
        const MgData& D = *g.data;
        if (!D.swings) { aim(D.muzzle, f.turretDeg * PI / 180, now.elevation, muzzle, bore); return; }
        const double a = std::clamp(now.azimuth, D.azimuth[0], D.azimuth[1]), e = std::clamp(now.elevation, D.elevation[0], D.elevation[1]);
        const double ca = std::cos(a), sa = std::sin(a), ce = std::cos(e), se = std::sin(e);
        const double p[3] = {D.muzzle[0] - D.ball[0], D.muzzle[1] - D.ball[1], D.muzzle[2] - D.ball[2]}, x = p[0] * ce - p[2] * se;
        muzzle = {D.ball[0] + ca * x - sa * p[1], D.ball[1] + sa * x + ca * p[1], D.ball[2] + p[0] * se + p[2] * ce};
        bore = {ce * ca, ce * sa, se};
    }
    void mgShot(MachineGun& g, const Frame& f, const Frame::Mg& now, const tanksnd_vehicle_listener& L, int shot) {
        const double c = std::cos(f.pose[2]), q = std::sin(f.pose[2]), dx = L.pos[0] - f.pose[0], dy = L.pos[1] - f.pose[1];
        const weap::Vec3 at{c * dx + q * dy, -q * dx + c * dy, L.pos[2] + rise()};
        std::array<double, 3> muzzle, bore;
        point(g, f, now, muzzle, bore);
        double ct, el, r;
        weap::Weapons::directionTerms(muzzle, bore, at, ct, el, r);
        const weap::BlastInfo b = g.weapons.muzzleEvent(g.weapons.mg34("blast_energy"), r, ct, el, weap::Weapons::MG34);
        weap::Event e;
        e.a = b.peakPa; e.T = b.T; e.tau = b.rise; e.r = r; e.segDur = 8 * b.T + 0.002; e.tStart = g.weapons.arrivalTime(r, b.Edir);
        g.path[0].pos = muzzle;
        g.draw(e, 0, shot);
        // the bullet flies along x in the frame of the gun; the drop on the way is the one of a level gun
        const double h = std::hypot(bore[0], bore[1]), d[3] = {at[0] - muzzle[0], at[1] - muzzle[1], at[2] - muzzle[2]};
        const double side[3] = {-bore[1] / h, bore[0] / h, 0}, up[3] = {-bore[2] * side[1], bore[2] * side[0], h};
        const weap::ShockInfo w = g.weapons.shockAt({d[0] * bore[0] + d[1] * bore[1] + d[2] * bore[2], d[0] * side[0] + d[1] * side[1],
                                                        d[0] * up[0] + d[1] * up[1] + d[2] * up[2]});
        if (w.valid) {
            for (size_t k = 0; k < 3; ++k) g.path[1].pos[k] = muzzle[k] + w.xEmit[0] * bore[k] + w.xEmit[1] * side[k] + w.xEmit[2] * up[k];
            e.kind = 2; e.t0 = 3 * w.tau; e.tStart = w.tArr - e.t0; e.segDur = w.T + 6 * w.tau + 0.002;
            e.a = w.dp; e.T = w.T; e.tau = w.tau; e.r = w.rRay;
            g.draw(e, 1, shot);
        }
        for (auto& p : g.path) tanksnd_prop_set_position(p.prop.get(), p.pos.data());
        if (!echo.loaded()) return;
        if (g.answered-- <= 0) {
            place(g.look, f.pose, muzzle, bore, weap::Weapons::MG34, L);
            g.answered = 8;
        }
        g.due = shot + MachineGun::LATE + tanksnd_prop_latency();
        g.waits = true;
    }
    void mgOutside(MachineGun& g, const Frame& f, const tanksnd_vehicle_listener& L, float* const* ear) {
        const double c = std::cos(f.pose[2]), q = std::sin(f.pose[2]);
        for (auto& p : g.path) {
            float* dry = &p.ring[g.at];
            if (++p.quiet > int(3.2 * FS / N)) { p.running = false; p.quiet = std::min(p.quiet, 1 << 20); continue; }
            if (!p.running || restart) { tanksnd_prop_reset(p.prop.get(), f.pose, L.pos); p.head = Head::State{}; p.running = true; }
            tanksnd_prop_set_turret(p.prop.get(), f.turretDeg);
            tanksnd_prop_process(p.prop.get(), dry, N, f.pose, L.pos, gunWet.data());
            const double w[3] = {f.pose[0] + c * p.pos[0] - q * p.pos[1] - L.pos[0], f.pose[1] + q * p.pos[0] + c * p.pos[1] - L.pos[1],
                                 p.pos[2] - L.pos[2] - rise()};
            const double r = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
            head.add(p.head, gunWet.data(), (w[0] * L.left[0] + w[1] * L.left[1] + w[2] * L.left[2]) / std::max(r, 1e-3), ear);
        }
    }
    void mgInside(MachineGun& g) {
        for (auto& b : g.dry) b.fill(0.f);
        for (const MachineGun::Voice& voice : g.voices) {
            if (!voice.on) continue;
            const MgData& D = *g.data;
            for (int i = D.first[voice.part][size_t(voice.variant)]; i < D.first[voice.part][size_t(voice.variant) + 1]; ++i) {
                const MgData::Part& p = D.parts[voice.part][size_t(i)];
                D.add(p.signal, voice.t, 1.f, g.dry[size_t(p.source)].data());
            }
        }
        for (size_t i = 0; i < g.index.size(); ++i)
            if (g.index[i] >= 0) tanksnd_interior_add_input(interior, g.index[i], g.dry[i].data(), 1.f);
    }
    static void mgAdvance(MachineGun& g) {
        for (auto& p : g.path) std::fill_n(&p.ring[g.at], N, 0.f);
        g.at = (g.at + N) & (MachineGun::RING - 1);
        for (MachineGun::Voice& v : g.voices) if (v.on && (v.t += N) > (long long)((v.part == MgData::CHANGE ? g.data->change + 1 : 1) * FS)) v.on = false;
    }

    // ---- where the projectiles arrive. The paths run whether they are heard outside or through the hatch: the
    // sound of a hit is on its way for seconds, and he who gets in or out meanwhile still hears it
    void hits(const Frame& f, const tanksnd_vehicle_listener& L, bool out, bool in) {
        const double c = std::cos(f.pose[2]), s = std::sin(f.pose[2]);
        double at[3] = {f.pose[0] + c * hatch[0] - s * hatch[1], f.pose[1] + s * hatch[0] + c * hatch[1], hatch[2]};
        if (out) std::copy_n(L.pos, 3, at);
        for (int i = 0; i < f.hits; ++i) {
            const Hit& h = f.hit[size_t(i)];
            impacts.add(h, at);
            const double hidden = impacts.coverDb(h.shell, h.depth);
            if (!out || !h.bursts || !echo.loaded() || h.shell >= int(burstEnergy.size()) || hidden > 30) continue;    // deeper: the hills send nothing back
            Look& l = freeLook();
            l.table = -1;
            l.from[0] = h.place[0]; l.from[1] = h.place[1]; l.from[2] = 0.3 + std::max(-h.depth, 0.0);
            std::copy_n(at, 3, l.to);
            l.energy = burstEnergy[size_t(h.shell)];
            for (double& x : l.energy) x *= std::pow(10.0, -hidden / 10);
            l.delay = (h.delay + h.inGround) * FS + tanksnd_prop_latency() - N;       // its first part comes with the next block
        }
        hatchDry.fill(0.f);
        float* ear[2] = {outE[0].data(), outE[1].data()};
        const bool heard = (mask & TANKSND_GROUP_GUN) != 0;
        impacts.process(at, [&](int i, const float* wet, const double* w, double r) {
            if (!heard) return;
            if (out) head.add(impactHead[size_t(i)], wet, (w[0] * L.left[0] + w[1] * L.left[1] + w[2] * L.left[2]) / r, ear);
            if (in) for (int k = 0; k < N; ++k) hatchDry[size_t(k)] += wet[k];
        });
        for (const auto& o : gun->openings)
            if (in && gunIndex[o.signal] >= 0) tanksnd_interior_add_input(interior, gunIndex[o.signal], hatchDry.data(), 1.f);
    }

    void renderOutside(const Frame& f, const tanksnd_vehicle_listener& L) {
        const double* at = f.pose;
        float* ear[2] = {outE[0].data(), outE[1].data()};
        outE[0].fill(0.f); outE[1].fill(0.f);
        const double c = std::cos(at[2]), s = std::sin(at[2]);
        if (landNew) {
            landNew = false;
            const float* h = hilly ? land.data() : nullptr;
            const int n = hilly ? int(land.size()) : 0;
            for (auto& m : emitters) tanksnd_prop_set_terrain(m.prop.get(), h, n);
            for (Shot& shot : shots) for (auto& p : shot.path) if (p.prop) tanksnd_prop_set_terrain(p.prop.get(), h, n);
            for (MachineGun& g : mgs) if (g.data) for (auto& p : g.path) tanksnd_prop_set_terrain(p.prop.get(), h, n);
        }
        for (auto& m : emitters) {
            bool loud = sum(f, m.taps, m.dry);
            if (m.filtered) {
                for (auto& x : m.dry) x = float(m.lp.tick(x));
                if (!loud && m.quiet > 200) m.lp.reset();
            }
            m.quiet = loud ? 0 : std::min(m.quiet + 1, 1 << 20);
            // still sounding: the longest path (3 s) after the last sound
            if (m.quiet > int(3.2 * FS / N)) { m.running = false; continue; }
            if (!m.running || restart) {
                tanksnd_prop_reset(m.prop.get(), at, L.pos);
                m.head = Head::State{};
                m.running = true;
            }
            tanksnd_prop_set_turret(m.prop.get(), f.turretDeg);
            tanksnd_prop_process(m.prop.get(), m.dry.data(), N, at, L.pos, m.wet.data());
            const double w[3] = {at[0] + c * m.pos[0] - s * m.pos[1] - L.pos[0], at[1] + s * m.pos[0] + c * m.pos[1] - L.pos[1],
                                 m.pos[2] - L.pos[2] - rise()};
            const double r = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
            head.add(m.head, m.wet.data(), (w[0] * L.left[0] + w[1] * L.left[1] + w[2] * L.left[2]) / std::max(r, 1e-3), ear);
        }
        if (gun && (mask & TANKSND_GROUP_GUN)) {
            if (restart) {                              // another place: what is on its way to the old one is lost, not the shots
                echo.clear();
                for (Shot& shot : shots) shot.echoed = false;
                for (Look& l : looks) l.part = Look::PARTS;
                for (MachineGun& g : mgs) { g.answered = 0; g.waits = false; g.look.part = Look::PARTS; }
            }
            gunOutside(L, ear);
            for (MachineGun& g : mgs) if (g.data) mgOutside(g, f, L, ear);
            askTheHills();
            echoOutside(L, ear);
        }
        restart = false;
    }
    void renderInside(const Frame& f) {
        tanksnd_interior_set_turret(interior, f.turretDeg * PI / 180);
        for (auto& p : points) {
            if (p.index < 0) continue;
            if (sum(f, p.taps, p.dry)) tanksnd_interior_add_input(interior, p.index, p.dry.data(), 1.f);
        }
        if (gun && (mask & TANKSND_GROUP_GUN)) gunInside();
        if (mask & TANKSND_GROUP_GUN) for (MachineGun& g : mgs) if (g.data) mgInside(g);
        tanksnd_interior_render(interior, inE[0].data(), inE[1].data());
        if (mask & TANKSND_GROUP_TRACK) shaken(f);
    }
    void shaken(const Frame& f) {
        double from[3], to[3];
        for (int q = 0; q < 3; ++q) { from[q] = f.jump ? f.accel[q] : accel[q]; to[q] = accel[q] = f.accel[q]; }
        for (int k = 0; k < N; ++k) {
            double p = 0, a[3];
            for (int q = 0; q < 3; ++q) a[q] = from[q] + (to[q] - from[q]) * (k + 1) / N;
            for (Shake& s : shake) p -= s.f.tick(shakeRho * (s.lever[0] * a[0] + s.lever[1] * a[1] + s.lever[2] * a[2]));
            p = shakeHp.tick(p);
            inE[0][size_t(k)] += float(p); inE[1][size_t(k)] += float(p);
        }
    }

    void render(Frame& f, const float* exL, const float* exR, const float* in, const tanksnd_vehicle_listener& L, float* left,
                float* right) {
        const float* src[3] = {exL, exR, in};
        for (int i = 0; i < 3; ++i) {
            Buf& e = f.sig[size_t(atEng + i)];
            if (src[i]) std::copy(src[i], src[i] + N, e.begin()); else e.fill(0.f);
        }
        if (f.jump) restart = true;
        if (f.shot.on) startShot(f);
        const double target = (L.inside && interior) ? 1.0 : 0.0;
        if (!started) { inside = target; started = true; }
        const double from = inside, step = 1.0 / (0.3 * FS);
        const double to = from < target ? std::min(target, from + step * N) : std::max(target, from - step * N);
        const bool needOut = from < 1 || to < 1, needIn = interior && (from > 0 || to > 0);
        for (size_t q = 0; q < mgs.size(); ++q) {
            if (!mgs[q].data) continue;
            mgs[q].belt(f.mg[q].change);
            const int round = mgs[q].cycle(f.mg[q].trigger);
            if (round >= 0 && needOut) mgShot(mgs[q], f, f.mg[q], L, round);
        }
        if (needOut) renderOutside(f, L); else restart = true;             // the paths start again when it is heard next
        if (gun) hits(f, L, needOut, needIn);
        if (needIn) renderInside(f);
        for (int k = 0; k < N; ++k) {
            const double g = from + (to - from) * (k + 1) / N;
            const double go = needOut ? std::cos(0.5 * PI * g) : 0, gi = needIn ? std::sin(0.5 * PI * g) : 0;
            left[k] = float(go * (needOut ? outE[0][size_t(k)] : 0.f) + gi * (needIn ? inE[0][size_t(k)] : 0.f));
            right[k] = float(go * (needOut ? outE[1][size_t(k)] : 0.f) + gi * (needIn ? inE[1][size_t(k)] : 0.f));
        }
        inside = to;
        for (MachineGun& g : mgs) if (g.data) mgAdvance(g);
        for (Shot& s : shots) if (s.on && (s.t += N) > (long long)(7 * FS)) s.on = false;       // the last sound (6 s) and the way
    }
};

extern "C" {

tanksnd_vehicle* tanksnd_vehicle_create(const tanksnd_data* d, int gear0, double rpm0, uint64_t seed, char* err, int errLen) {
    const char* msg = "unknown error";
    std::string keep;
    try {
        if (!d) throw std::runtime_error("no data");
        auto v = std::make_unique<tanksnd_vehicle>();
        v->init(d, gear0, rpm0, seed);
        return v.release();
    } catch (const std::exception& e) {
        keep = e.what(); msg = keep.c_str();
    } catch (...) {
    }
    if (err && errLen > 0) std::snprintf(err, size_t(errLen), "%s", msg);
    return nullptr;
}
void tanksnd_vehicle_destroy(tanksnd_vehicle* v) { delete v; }
int tanksnd_vehicle_set_interior(tanksnd_vehicle* v, tanksnd_interior* L, const tanksnd_interior_bank* b) {
    if (!v || !L != !b) return -1;
    int n = 0;
    for (auto& p : v->points) {
        p.index = b ? tanksnd_interior_rep_for_source(b, p.rep.c_str()) : -1;
        n += p.index >= 0;
    }
    for (size_t i = 0; i < v->gunIndex.size(); ++i)
        v->gunIndex[i] = b ? tanksnd_interior_rep_for_source(b, v->gun->inside[i].name.c_str()) : -1;
    for (MachineGun& g : v->mgs) for (size_t i = 0; i < g.index.size(); ++i)
        g.index[i] = b ? tanksnd_interior_rep_for_source(b, g.data->names[i].c_str()) : -1;
    v->interior = L;
    if (L) tanksnd_interior_set_turning(L, v->data);
    if (!L) v->inside = 0;
    return n;
}
void tanksnd_vehicle_request_gear(tanksnd_vehicle* v, int gear) { tanksnd_drivetrain_request_gear(v->drive.get(), gear); }
void tanksnd_vehicle_set_fan_stage(tanksnd_vehicle* v, int stage) {
    tanksnd_drivetrain_set_fan_stage(v->drive.get(), stage);     // the fans take it from the frame
}
int tanksnd_vehicle_fan_stage(const tanksnd_vehicle* v) { return tanksnd_drivetrain_fan_stage(v->drive.get()); }
void tanksnd_vehicle_set_fans(tanksnd_vehicle* v, int on) { tanksnd_drivetrain_set_fans(v->drive.get(), on); }      // the same way
int tanksnd_vehicle_fans(const tanksnd_vehicle* v) { return tanksnd_drivetrain_fans(v->drive.get()); }
double tanksnd_vehicle_fan_speed(const tanksnd_vehicle* v, int side) { return side == 0 || side == 1 ? tanksnd_drivetrain_fan_speed(v->drive.get()) : 0; }
void tanksnd_vehicle_set_ground(tanksnd_vehicle* v, int ground) {
    v->ground = std::clamp(ground, 0, 5);
    for (auto& t : v->track) tanksnd_track_set_ground(t.get(), v->ground > 3 ? 2 : v->ground);
    v->outdoor();
}
void tanksnd_vehicle_set_outdoor(tanksnd_vehicle* v, int hull, int reflection) {
    v->hullOn = hull != 0; v->reflection = reflection != 0;
    v->outdoor();
}
void tanksnd_vehicle_set_groups(tanksnd_vehicle* v, int mask) { v->mask = mask; }
void tanksnd_vehicle_set_pose(tanksnd_vehicle* v, const double pose[3]) {
    for (int i = 0; i < 3; ++i) v->pose[i] = pose[i];
    v->jump = true;
}
void tanksnd_vehicle_hold_pose(tanksnd_vehicle* v, int on) { v->hold = on != 0; }
void tanksnd_vehicle_pose(const tanksnd_vehicle* v, double pose[3]) { for (int i = 0; i < 3; ++i) pose[i] = v->pose[i]; }
void tanksnd_vehicle_follow(tanksnd_vehicle* v, const tanksnd_vehicle_motion* m) {
    v->follow = m != nullptr;
    if (m) v->motion = *m;
}
void tanksnd_vehicle_engine(tanksnd_vehicle* v, int what) {
    if (what == TANKSND_ENGINE_START && v->engine != TANKSND_ENGINE_START) v->start.begin(*dataStart(v->data));
    if (what == TANKSND_ENGINE_HAND_CRANK) v->hand.crank();
    else if (what == TANKSND_ENGINE_HAND_LEVER) {
        v->hand.lever();
        if (v->hand.phase() != HandRun::LEVER) return;              // no flywheel turns, or it is pulled already
    } else v->hand.rest();
    v->engine = what;
}
void tanksnd_vehicle_set_terrain(tanksnd_vehicle* v, const float* heights, int n) {
    if (!v) return;
    v->hilly = heights != nullptr && n >= 2;
    v->landNew = true;
    if (!v->hilly) return;
    const int last = int(v->land.size()) - 1;
    for (int i = 0; i <= last; ++i) {
        const double u = double(i) * (n - 1) / last;
        const int k = std::min(int(u), n - 2);
        v->land[size_t(i)] = float(heights[k] - heights[0] + (u - k) * (heights[k + 1] - heights[k]));
    }
}
void tanksnd_vehicle_set_squeal(tanksnd_vehicle* v, int state, double gain_db) {
    if (v) for (auto& s : v->squeal) s.set(TrackSqueal::State(std::clamp(state, 0, 3)), gain_db);
}
double tanksnd_vehicle_hand_crank_rpm(const tanksnd_vehicle* v) { return v->hand.handleRpm(); }
void tanksnd_vehicle_set_hand_crank(tanksnd_vehicle* v, double rpm) { v->hand.set(rpm); }
int tanksnd_vehicle_ignition(const tanksnd_vehicle* v, int frame, const int** fired) {
    if (fired) *fired = v->frames[frame].fired.data();
    return v->frames[frame].decided;
}
int tanksnd_vehicle_fire(tanksnd_vehicle* v, const tanksnd_vehicle_shot* s) {
    if (!v || !s || !v->gun) return -1;
    int ammo = -1;
    const char* name = s->ammo ? s->ammo : "Pzgr39";
    for (int i = 0; i < v->weapons.ammoCount(); ++i) if (v->weapons.ammo(i).name == name) ammo = i;
    if (ammo < 0) return -1;
    v->pending.on = true; v->pending.ammo = ammo;
    v->pending.azimuth = s->turret_azimuth; v->pending.elevation = s->elevation; v->pending.delay = s->delay_s;
    return 0;
}
int tanksnd_vehicle_coax(tanksnd_vehicle* v, int trigger, double elevation) {
    if (!v || !v->mgs[Frame::COAX].data) return -1;
    Frame::Mg& g = v->mgNow[Frame::COAX];
    g.trigger = trigger != 0; g.elevation = elevation;
    return 0;
}
int tanksnd_vehicle_coax_belt(tanksnd_vehicle* v, double change_s) {
    if (!v || !v->mgs[Frame::COAX].data) return -1;
    v->mgNow[Frame::COAX].change = std::max(change_s, 0.0);
    return 0;
}
int tanksnd_vehicle_bow_mg(tanksnd_vehicle* v, int trigger, double azimuth, double elevation) {
    if (!v || !v->mgs[Frame::BOW].data) return -1;
    Frame::Mg& g = v->mgNow[Frame::BOW];
    g.trigger = trigger != 0; g.azimuth = azimuth; g.elevation = elevation;
    return 0;
}
int tanksnd_vehicle_bow_mg_belt(tanksnd_vehicle* v, double change_s) {
    if (!v || !v->mgs[Frame::BOW].data) return -1;
    v->mgNow[Frame::BOW].change = std::max(change_s, 0.0);
    return 0;
}
int tanksnd_vehicle_hit(tanksnd_vehicle* v, const tanksnd_hit* h) {
    if (!v || !h || !h->ammo || !v->gun) return -1;
    Hit x;
    x.shell = v->impacts.shellIndex(h->ammo);
    if (x.shell < 0 || v->waiting >= Frame::HITS) return -1;
    x.soil = std::clamp(h->soil, 0, 2);
    std::copy_n(h->place, 2, x.place);
    std::copy_n(h->leaves, 3, x.leaves);
    x.speed = h->speed; x.bursts = h->bursts != 0; x.depth = h->depth; x.inGround = std::clamp(h->in_ground_s, 0.0, 0.05);
    x.thrown = h->thrown; x.thrownEnergy = h->thrown_energy; x.delay = std::max(h->delay_s, 0.0);
    v->next[size_t(v->waiting++)] = x;
    return 0;
}
void tanksnd_vehicle_begin(tanksnd_vehicle* v, int frame, const tanksnd_vehicle_input* in) { v->begin(v->frames[frame], *in); }
void tanksnd_vehicle_separate_auxiliaries(tanksnd_vehicle* v, int on) { v->apart = on != 0; }
void tanksnd_vehicle_auxiliaries(tanksnd_vehicle* v, int frame) { if (v->apart) v->auxiliaries(v->frames[frame]); }
const double* tanksnd_vehicle_engine_omega(const tanksnd_vehicle* v, int frame) { return v->frames[frame].omega.data(); }
const double* tanksnd_vehicle_v1_load(const tanksnd_vehicle* v, int frame) { return v->frames[frame].load.data(); }
void tanksnd_vehicle_render(tanksnd_vehicle* v, int frame, const float* exL, const float* exR, const float* intake,
                            const tanksnd_vehicle_listener* L, float* left, float* right) {
    v->render(v->frames[frame], exL, exR, intake, *L, left, right);
}
const tanksnd_drivetrain* tanksnd_vehicle_drivetrain(const tanksnd_vehicle* v) { return v->drive.get(); }
int tanksnd_vehicle_emitter_count(const tanksnd_vehicle* v) { return int(v->emitters.size()); }
const char* tanksnd_vehicle_emitter_name(const tanksnd_vehicle* v, int i) {
    return i >= 0 && i < int(v->emitters.size()) ? v->emitters[size_t(i)].name.c_str() : "";
}
void tanksnd_vehicle_emitter_position(const tanksnd_vehicle* v, int i, double xyz[3]) {
    for (size_t k = 0; k < 3; ++k) xyz[k] = v->emitters[size_t(i)].pos[k];
}
const float* tanksnd_vehicle_emitter_dry(const tanksnd_vehicle* v, int i) { return v->emitters[size_t(i)].dry.data(); }
const float* tanksnd_vehicle_interior_dry(const tanksnd_vehicle* v, const char* rep) {
    for (auto& p : v->points) if (p.rep == rep) return p.dry.data();
    return nullptr;
}

}  // extern "C"
