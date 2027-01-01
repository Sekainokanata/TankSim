// The whole vehicle (tanksnd_vehicle_*): sounds outside and inside, the fan stage goes to both parts,
// three frames give the same samples as one, the main gun, no allocation while running.
#include <algorithm>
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
#include "tanksnd/auxiliary.hpp"
#include "tanksnd/drivetrain.hpp"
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
    // three frames in flight, the auxiliaries apart: render is two blocks behind begin
    tanksnd_vehicle_separate_auxiliaries(W, 1);
    double ph = 0;
    for (int b = 0; b < NB + 2; ++b) {
        if (b == 200) tanksnd_vehicle_set_fan_stage(W, 2);
        if (b < NB) tanksnd_vehicle_begin(W, b % 3, &in);
        if (b >= 1 && b <= NB) {
            tanksnd_vehicle_auxiliaries(W, (b - 1) % 3);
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

    // the host moves the vehicle: crank, tracks, gear and pose are the host's, also in reverse and after a jump
    {
        tanksnd_vehicle* F = tanksnd_vehicle_create(D, 0, 800, 7, err, sizeof err);
        tanksnd_vehicle_motion m{};
        tanksnd_vehicle_input fi{};
        fi.driver.throttle = 0.6;
        for (int s = 0; s < 2; ++s) for (int i = 0; i < 8; ++i) m.wheel_load[s][i] = 1;
        out.inside = 0;
        std::vector<float> l(N), r(N);
        double worstRpm = 0, worstV = 0; bool ok = true;
        const tanksnd_drivetrain* T = tanksnd_vehicle_drivetrain(F);
        const double step = double(N) / TANKSND_SAMPLE_RATE;
        auto drive = [&](int gear, double ratio, double v, int blocks) {
            for (int b = 0; b < blocks; ++b) {
                const double w = v / 0.4138;
                m.drive.gear = gear; m.drive.sprocket[0] = m.drive.sprocket[1] = w;
                m.drive.crank = std::fabs(w) * ratio * 1.41663125 * 10.737;
                m.pose[0] += v * step;
                fi.driver.clutch_pedal = b < 200 ? 1 : 0;
                tanksnd_vehicle_follow(F, &m);
                tanksnd_vehicle_begin(F, 0, &fi);
                h.run(tanksnd_vehicle_engine_omega(F, 0));
                tanksnd_vehicle_render(F, 0, h.a.data(), h.b.data(), h.c.data(), &out, l.data(), r.data());
                for (float x : l) ok = ok && std::isfinite(x) && std::fabs(x) < 200;
                m.drive.jump = 0;
                if (b > 300) {
                    worstRpm = std::max(worstRpm, std::fabs(tanksnd_drivetrain_engine_omega(T)[N - 1] - m.drive.crank) * 9.549);
                    worstV = std::max(worstV, std::fabs(tanksnd_drivetrain_vehicle_speed(T)[N - 1] - v));
                }
            }
            CHECK(tanksnd_drivetrain_gear(T) == gear, "gear %d, wanted %d", tanksnd_drivetrain_gear(T), gear);
        };
        m.drive.jump = 1;
        const long f0 = g_allocs.load();
        drive(3, 5.069090909, 2.5, 400);
        drive(4, 3.4, 3.5, 500);
        m.drive.jump = 1;
        drive(-2, 5.603293245, -2.0, 400);
        const long f1 = g_allocs.load();
        drive(-3, 3.847077922, -2.5, 500);
        double at[3];
        tanksnd_vehicle_pose(F, at);
        CHECK(f1 == f0, "no allocation while following (%ld)", f1 - f0);
        CHECK(ok, "following: samples in range");
        CHECK(worstRpm < 60 && worstV < 1e-6, "following: engine off by %.1f rpm, tracks by %.2g m/s", worstRpm, worstV);
        CHECK(at[0] == m.pose[0], "following: pose");
        REPORT("following a host: engine within %.1f rpm", worstRpm);
        tanksnd_vehicle_destroy(F);
    }

    // the main gun: on time and as loud as weapons.cpp says for the place of the listener; more shots than
    // voices; nothing is allocated; three frames give the same as one; silent when its group is off
    {
        tanksnd_weapons* G = tanksnd_weapons_load((root + "/data/weapons.json").c_str(), err, sizeof err);
        const int lag = tanksnd_prop_latency() + 16;                // the outdoor path and the head
        auto shoot = [&](double x, double y, double az, int frames, int groups, std::vector<float>& l, std::vector<float>& r) {
            tanksnd_vehicle* F = tanksnd_vehicle_create(D, 0, 800, 7, err, sizeof err);
            tanksnd_vehicle_set_groups(F, groups);
            tanksnd_vehicle_set_outdoor(F, 0, 0);
            tanksnd_vehicle_hold_pose(F, 1);
            tanksnd_vehicle_listener L{};
            L.pos[0] = x; L.pos[1] = y; L.pos[2] = 2.195; L.left[2] = 1;       // both ears hear the same
            const int nb = int(l.size()) / N;
            const long f0 = g_allocs.load();
            for (int b = 0; b < nb + frames - 1; ++b) {
                if (b == 4 || b == 60 || b == 90) {
                    tanksnd_vehicle_shot s{};
                    s.turret_azimuth = az; s.delay_s = 0.002;
                    CHECK(tanksnd_vehicle_fire(F, &s) == 0, "fire");
                }
                if (b < nb) tanksnd_vehicle_begin(F, b % frames, &in);
                const int q = b - frames + 1;
                if (q >= 0) tanksnd_vehicle_render(F, q % frames, nullptr, nullptr, nullptr, &L, &l[size_t(q * N)], &r[size_t(q * N)]);
            }
            CHECK(g_allocs.load() == f0, "no allocation while firing");
            tanksnd_vehicle_shot bad{"Pzgr99", 0, 0, 0};
            CHECK(tanksnd_vehicle_fire(F, &bad) == -1 && tanksnd_vehicle_fire(F, nullptr) == -1, "unknown ammo");
            tanksnd_vehicle_destroy(F);
        };
        std::vector<float> l(size_t(150 * N)), r(l.size()), l3(l.size()), r3(l.size());
        const double bore[3] = {1, 0, 0}, left[3] = {0, 1, 0};
        for (int k = 0; k < 4; ++k) {
            const double X[4] = {-15, 3.146, 60, -1.928}, Y[4] = {0, 11, 25, 100};
            const double az = k == 3 ? 1.5707963267948966 : 0;       // the last one: the turret to the left, the listener ahead of the gun
            shoot(X[k], Y[k], az, 1, TANKSND_GROUP_GUN, l, r);
            const double m[3] = {k == 3 ? -1.928 : 3.146, k == 3 ? 3.146 + 1.928 : 0, 2.195}, at[3] = {X[k], Y[k], 2.195};
            tanksnd_shot_info info{};
            tanksnd_weapons_shot(G, tanksnd_weapons_ammo_index(G, "Pzgr39"), m, k == 3 ? left : bore, at, 0, &info);
            int kind; double t0 = 0, len = 0, ref = 0;
            tanksnd_weapons_event(G, 0, &kind, &t0, &len);
            std::vector<float> dry(size_t(24000), 0.f);
            tanksnd_weapons_render(G, 0, dry.data(), 24000, t0 - 0.01, 1.f);
            double e0 = 0, e1 = 0;
            for (float v : dry) { ref = std::max(ref, double(std::fabs(v))); }
            // the shot's place in the output: block 4, 2 ms, 9 ms of barrel, the way
            const int from = 4 * N + int((0.002 + 0.009 + t0) * 48000) + lag, to = std::min(60 * N + lag, from + 4800);
            int on = -1; double peak = 0;
            for (int i = std::max(0, from - 200); i < to; ++i) if (std::fabs(l[size_t(i)]) > 0.3 * ref && on < 0) on = i;
            for (int i = std::max(0, from - 200); i < to; ++i) peak = std::max(peak, double(std::fabs(l[size_t(i)])));
            for (int i = std::max(0, from - 200); i < to; ++i) e1 += double(l[size_t(i)]) * l[size_t(i)];
            for (float v : dry) e0 += double(v) * v;
            REPORT("shot heard at %.0f, %.0f m: %.0f Pa (weapons.cpp %.0f), %+.2f ms, energy %+.1f dB", X[k], Y[k], peak, ref,
                   (on - from) / 48.0, 10 * std::log10(e1 / e0));
            CHECK(peak > 0.4 * ref && peak < 2.0 * ref, "level");
            CHECK(on >= from - 48 && on < from + 48 * 12, "arrival");
            CHECK(k > 1 || l == r, "both ears");
        }
        shoot(-15, 0, 0, 1, TANKSND_GROUP_GUN, l, r);
        shoot(-15, 0, 0, 3, TANKSND_GROUP_GUN, l3, r3);
        CHECK(l == l3, "firing with three frames gives the same samples");
        REPORT("0.2 to 0.3 s after the third shot the hills send back %.1f Pa", rms(l, size_t(130 * N)));
        CHECK(rms(l, size_t(130 * N)) > 1 && rms(l, size_t(130 * N)) < 15, "echoes");
        shoot(-15, 0, 0, 1, 0, l, r);
        CHECK(rms(l, 0) == 0, "group off");
        tanksnd_weapons_free(G);
    }

    // the coaxial machine gun: a burst of a second beside it and in front; nothing is allocated, three frames as one
    {
        auto burst = [&](double x, double y, int frames, std::vector<float>& l) {
            tanksnd_vehicle* F = tanksnd_vehicle_create(D, 0, 800, 7, err, sizeof err);
            tanksnd_vehicle_set_groups(F, TANKSND_GROUP_GUN);
            tanksnd_vehicle_set_outdoor(F, 0, 0);
            tanksnd_vehicle_hold_pose(F, 1);
            tanksnd_vehicle_listener L{};
            L.pos[0] = x; L.pos[1] = y; L.pos[2] = 2.265; L.left[2] = 1;
            std::vector<float> r(l.size());
            const int nb = int(l.size()) / N;
            const long f0 = g_allocs.load();
            for (int b = 0; b < nb + frames - 1; ++b) {
                CHECK(tanksnd_vehicle_coax(F, b >= 4 && b < 4 + 188, 0) == 0, "trigger");
                if (b < nb) tanksnd_vehicle_begin(F, b % frames, &in);
                const int q = b - frames + 1;
                if (q >= 0) tanksnd_vehicle_render(F, q % frames, nullptr, nullptr, nullptr, &L, &l[size_t(q * N)], &r[size_t(q * N)]);
            }
            CHECK(g_allocs.load() == f0, "no allocation while the machine gun fires");
            tanksnd_vehicle_destroy(F);
        };
        std::vector<float> l(size_t(300 * N)), l3(l.size());
        const double X[2] = {2.16, 30}, Y[2] = {-10.11, 5};
        for (int k = 0; k < 2; ++k) {
            burst(X[k], Y[k], 1, l);
            float peak = 0;
            for (float v : l) peak = std::max(peak, std::fabs(v));
            std::vector<int> at;                             // the rounds: 30 ms of quiet before each
            for (int i = 0; i < int(l.size()); ++i) if (std::fabs(l[size_t(i)]) > 0.4f * peak && (at.empty() || i - at.back() > 1440)) at.push_back(i);
            const double way = k ? 10.0 / 755 : 10 / 340.3;  // at least
            REPORT("machine gun heard at %.0f, %.0f m: %.0f Pa, %d bangs, the first %.0f ms after the trigger, %.1f ms apart", X[k], Y[k], peak,
                   int(at.size()), (at[0] - 4 * N) / 48.0, (at.back() - at[0]) / 48.0 / (double(at.size()) - 1));
            CHECK(at.size() == (k ? 30 : 15), "rounds in a second; in front the bullet is heard before the blast");
            CHECK((at[0] - 4 * N) / 48000.0 > 0.039 + way && (at[0] - 4 * N) / 48000.0 < 0.039 + 0.15, "the first round");
            CHECK(k ? peak > 150 && peak < 350 : peak > 350 && peak < 750, "level (Python: 732 Pa at 10 m beside, 343 Pa of shock wave in front, before air and head)");
        }
        burst(X[1], Y[1], 3, l3);
        CHECK(l == l3, "the machine gun with three frames gives the same samples");
    }

    // the machine gun in the hull's front plate (API 15): it swings about its ball, the turret does nothing to it, it fires at
    // the same time as the coaxial one, and inside it is another gun at another place
    {
        struct Fire { double azimuth = 0, elevation = 0, turret = 0; bool bow = true, coax = false; int frames = 1; double x = 10.6, y = -10.4, z = 1.62; };
        std::vector<float> r;
        auto burst = [&](const Fire& q, std::vector<float>& y) {
            tanksnd_vehicle* F = tanksnd_vehicle_create(D, 0, 800, 7, err, sizeof err);
            tanksnd_vehicle_set_groups(F, TANKSND_GROUP_GUN);
            tanksnd_vehicle_set_outdoor(F, 0, 0);
            tanksnd_vehicle_hold_pose(F, 1);
            tanksnd_vehicle_listener L{};
            L.pos[0] = q.x; L.pos[1] = q.y; L.pos[2] = q.z; L.left[2] = 1;
            r.assign(y.size(), 0.f);
            tanksnd_vehicle_input vi{};
            vi.turret_azimuth = q.turret;
            const int nb = int(y.size()) / N;
            const long f0 = g_allocs.load();
            bool ok = true;
            for (int b = 0; b < nb + q.frames - 1; ++b) {
                const bool on = b >= 4 && b < 4 + 94;                   // half a second
                ok = ok && tanksnd_vehicle_bow_mg(F, q.bow && on, q.azimuth, q.elevation) == 0 && tanksnd_vehicle_coax(F, q.coax && on, 0) == 0;
                if (b < nb) tanksnd_vehicle_begin(F, b % q.frames, &vi);
                const int w = b - q.frames + 1;
                if (w >= 0) tanksnd_vehicle_render(F, w % q.frames, nullptr, nullptr, nullptr, &L, &y[size_t(w * N)], &r[size_t(w * N)]);
            }
            CHECK(ok, "trigger");
            CHECK(g_allocs.load() == f0, "no allocation while the bow gun fires");
            tanksnd_vehicle_destroy(F);
        };
        auto top = [](const std::vector<float>& y) { float m = 0; for (float v : y) m = std::max(m, std::fabs(v)); return m; };
        const double deg = 3.14159265358979 / 180;
        std::vector<float> l(size_t(150 * N)), other(l.size()), both(l.size()), coax(l.size());
        Fire q;                                                          // 14 m ahead to the right, 46 deg off the bore
        burst(q, l);
        const float ahead = top(l);
        q.turret = 1.3; burst(q, other);
        CHECK(l == other, "the turret does not move the gun in the hull");
        q.turret = 0; q.frames = 3; burst(q, other);
        CHECK(l == other, "the bow gun with three frames gives the same samples");
        q.frames = 1; q.coax = true; burst(q, both);
        q.bow = false; burst(q, coax);
        double off = 0, sum = 0;
        for (size_t i = 0; i < l.size(); ++i) { off += std::pow(both[i] - l[i] - coax[i], 2); sum += std::pow(both[i], 2); }
        CHECK(off < 1e-3 * sum && rms(coax, 0) > 0.1 * rms(l, 0), "both guns at once are the sum of the two (%.1f dB)", 10 * std::log10(off / sum + 1e-12));
        // swung to the limits: no further than 15 deg; the muzzle moves 6 cm, the listener comes 15 deg nearer to the bore
        q = {}; q.azimuth = -15 * deg; burst(q, other);
        const float near = top(other);
        q.azimuth = -30 * deg; burst(q, other);
        q.azimuth = -60 * deg; burst(q, both);
        CHECK(other == both && std::fabs(top(other) - near) < 1e-3f * near, "it swings no further than its mount lets it");
        q.azimuth = 15 * deg; burst(q, both);
        const float away = top(both);
        CHECK(near > 1.05f * ahead && ahead > 1.05f * away, "louder where it points: %.0f, %.0f, %.0f Pa at -15, 0, 15 deg", near, ahead, away);
        q = {}; q.x = 40; q.y = -0.46; q.z = 1.62 + 39.417 * std::tan(20 * deg); q.elevation = 20 * deg; burst(q, other);
        q.elevation = 0; burst(q, both);
        REPORT("bow gun: 14 m ahead to the right %.0f Pa straight, %.0f and %.0f swung to it and away; in the line of fire 40 m away %.0f Pa, %.0f if it is 20 deg under it",
               ahead, near, away, top(other), top(both));
        CHECK(top(other) > 1.5f * top(both), "the bullet's shock wave goes with the bore");
        CHECK(ahead > 250 && ahead < 700, "level of the bow gun");
    }

    // by hand (API 16): the flywheel, the lever too early, the start; the listener stands 3 m behind the rear plate
    {
        tanksnd_vehicle* H = tanksnd_vehicle_create(D, 0, 0, 1, err, sizeof err);
        std::vector<float> l;
        int decided = 0, fired = 0;
        tanksnd_vehicle_motion hm{};
        for (int s = 0; s < 2; ++s) for (int i = 0; i < 8; ++i) hm.wheel_load[s][i] = 1;
        auto play = [&](double seconds) {
            l.clear();
            tanksnd_vehicle_input vi{};
            tanksnd_vehicle_listener L{};
            L.pos[0] = -7.7; L.pos[2] = 1.6; L.left[1] = 1;
            float zero[TANKSND_BLOCK] = {}, a[TANKSND_BLOCK], b[TANKSND_BLOCK];
            for (int k = 0; k < int(seconds * TANKSND_SAMPLE_RATE / TANKSND_BLOCK); ++k) {
                tanksnd_vehicle_follow(H, &hm);
                tanksnd_vehicle_begin(H, 0, &vi);
                const int* burns = nullptr;
                decided = tanksnd_vehicle_ignition(H, 0, &burns);
                for (int i = 0; i < decided; ++i) fired += burns[i];
                tanksnd_vehicle_render(H, 0, zero, zero, zero, &L, a, b);
                l.insert(l.end(), a, a + TANKSND_BLOCK);
            }
            double e = 0;
            for (float x : l) e += double(x) * x;
            return 10 * std::log10(e / double(l.size()) / 4e-10 + 1e-9);
        };
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_LEVER);
        play(0.1);
        CHECK(decided == -1, "the lever does nothing while no flywheel turns");
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_STOP);
        play(3.5);
        const double off = play(0.5);
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_CRANK);
        play(9.5);
        const double slow = play(0.5), rpm10 = tanksnd_vehicle_hand_crank_rpm(H);
        CHECK(decided == -2 && fired == 0, "nothing burns while the men turn the crank");
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_LEVER);
        play(4);
        CHECK(decided == -2 && fired == 0 && tanksnd_vehicle_hand_crank_rpm(H) < 1, "20 rpm of the crank do not start the engine");
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_CRANK);
        play(45);
        const double fast = play(0.5), rpm45 = tanksnd_vehicle_hand_crank_rpm(H);
        CHECK(rpm10 > 18 && rpm10 < 23 && rpm45 > 62 && rpm45 < 70, "the men: %.1f rpm after 10 s, %.1f after 45 s", rpm10, rpm45);
        CHECK(off < slow - 10 && slow < fast - 10 && fast > 25 && fast < 60, "the flywheel is heard: %.0f, %.0f, %.0f dB", off, slow, fast);
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_STOP);
        const double coasting = play(2), left = tanksnd_vehicle_hand_crank_rpm(H);
        CHECK(coasting > fast - 6 && left < rpm45 - 1 && left > rpm45 - 4, "it runs on when they let go: %.0f dB, %.1f rpm", coasting, left);
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_LEVER);
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_LEVER);                       // a second time changes nothing
        play(5);
        CHECK(fired > 20 && decided == -1, "%.0f rpm start it: %d cylinders burnt before it ran", left, fired);
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_STOP); play(1);
        fired = 0;
        tanksnd_vehicle_set_hand_crank(H, 60);
        CHECK(std::fabs(tanksnd_vehicle_hand_crank_rpm(H) - 60) < 1e-9, "the speed of the host");
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_LEVER);
        tanksnd_vehicle_set_hand_crank(H, 10);                                      // too late
        play(5);
        CHECK(fired > 20 && decided == -1, "60 rpm of the host start it: %d cylinders burnt", fired);
        l.reserve(size_t(60) * TANKSND_SAMPLE_RATE);
        const long taken = g_allocs.load();
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_STOP); play(0.2);
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_CRANK); play(0.5);
        tanksnd_vehicle_engine(H, TANKSND_ENGINE_HAND_LEVER); play(0.5);
        CHECK(g_allocs.load() == taken, "no allocation while it is started by hand");
        REPORT("start by hand: %.0f dB 3 m behind the rear plate after 10 s, %.0f after 45 s", slow, fast);
        tanksnd_vehicle_destroy(H);
    }

    // the track on the ground (API 12), standing: sliding, blows and what presses on the hull
    {
        tanksnd_track* T = tanksnd_track_create(D, 0, 3);
        tanksnd_track_set_grouped(T, 1);
        const size_t S = size_t(tanksnd_track_source_count());
        std::vector<std::vector<float>> o(S, std::vector<float>(TANKSND_BLOCK));
        std::vector<float*> p;
        for (auto& x : o) p.push_back(x.data());
        std::vector<double> still(TANKSND_BLOCK, 0.0);
        double rise[8] = {}, rate[8] = {}, load[8], stop[8] = {}, slide[8], hit[10] = {}, end[2] = {};
        auto level = [&](double slip, double carried, double blow, double nose, int blocks) {
            double sum = 0;
            for (int b = 0; b < blocks; ++b) {
                std::fill(load, load + 8, carried); std::fill(slide, slide + 8, slip);
                hit[2] = b == 0 ? blow : 0; end[0] = nose;
                tanksnd_track_on_ground(T, slide, end, hit);
                tanksnd_track_process_follow(T, still.data(), rise, rate, load, stop, 0, N, p.data());
                for (auto& x : o) for (float v : x) sum += double(v) * v;
            }
            return std::sqrt(sum / (blocks * N));
        };
        for (int g : {TANKSND_PROP_GROUND_CONCRETE, TANKSND_PROP_GROUND_SOIL}) {
            tanksnd_track_set_ground(T, g);
            level(0, 1, 0, 0, 100);
            CHECK(level(0, 1, 0, 0, 100) < 1e-6, "ground %d: silent when it stands", g);
            const double a = level(0.5, 1, 0, 0, 200), b = level(2, 1, 0, 0, 200);
            CHECK(b / a > 1.7 && b / a < 2.4, "ground %d: the power of the sound goes with the one of the friction (%.2f)", g, b / a);
            // concrete at 1 m/s: 0.75 x 35 kN x 8 wheels x 3e-6 = 0.63 W, 6.4 Pa at 1 m over the half space
            if (g == TANKSND_PROP_GROUND_CONCRETE) CHECK(a > 4.5 * 0.75 && a < 4.5 * 1.35, "level of the sliding track %.2f Pa", a);
            level(0, 1, 0, 0, 100);
            CHECK(level(2, 0, 0, 0, 100) < 0.05 * a, "ground %d: a wheel in the air does not grind", g);
            level(0, 1, 0, 0, 200);
            const double blow = level(0, 1, 1.0, 0, 20);
            CHECK(blow > 1e-3 && level(0, 1, 0, 0, 200) < blow, "ground %d: a blow sounds once (%.3g)", g, blow);
        }
        level(0, 1, 0, 5e5, 1);
        level(0, 1, 0, 5e5, 1);
        CHECK(tanksnd_track_hull_force(T, 8)[N - 1] == 5e5 && tanksnd_track_hull_force(T, 9)[N - 1] == 0 && !tanksnd_track_hull_force(T, 10), "force on the hull");
        tanksnd_track_process_follow(T, still.data(), rise, rate, load, stop, 0, N, p.data());
        CHECK(tanksnd_track_hull_force(T, 8)[N - 1] == 0, "what is not given again is over");
        tanksnd_track_destroy(T);
    }

    // a hull that shakes, inside: the air stays behind. 10 Hz, far below the room's first mode at 46 Hz
    {
        tanksnd_interior_bank* B = tanksnd_interior_bank_load(TANKSND_ROOT "/tests/ref/interior", "driver", nullptr, 0, err, sizeof err);
        CHECK(B, "bank: %s", err);
        tanksnd_interior* I = tanksnd_interior_create(B, 0);
        tanksnd_vehicle* F = tanksnd_vehicle_create(D, 0, 800, 7, err, sizeof err);
        tanksnd_vehicle_set_interior(F, I, B);
        tanksnd_vehicle_set_groups(F, TANKSND_GROUP_TRACK);
        CHECK(tanksnd_interior_set_turning(I, D) == 1, "the turret turns");
        tanksnd_vehicle_motion m{};
        m.drive.crank = 84;
        for (int s = 0; s < 2; ++s) for (int i = 0; i < 8; ++i) m.wheel_load[s][i] = 1;
        out.inside = 1;
        double top = 0, sideways = 0;
        std::vector<float> l(N), r(N);
        for (int b = 0; b < 600; ++b) {
            const double a = 5 * std::sin(2 * 3.14159265358979 * 10 * (b + 1) * N / 48000.0);
            m.accel[0] = b < 300 ? a : 0; m.accel[2] = b < 300 ? 0 : a;
            tanksnd_vehicle_follow(F, &m);
            tanksnd_vehicle_begin(F, 0, &in);
            tanksnd_vehicle_render(F, 0, nullptr, nullptr, nullptr, &out, l.data(), r.data());
            for (float x : l) if (b % 300 > 100) (b < 300 ? top : sideways) = std::max(b < 300 ? top : sideways, double(std::fabs(x)));
        }
        // 1.204 kg/m3 x 5 m/s2 x 1.16 m to the middle of the room, less the high pass at 8 Hz
        CHECK(top > 4.5 && top < 7, "the driver sits 1.16 m in front of the middle: %.2f Pa", top);
        CHECK(sideways < 0.3 * top, "and little above it: %.2f Pa", sideways);
        tanksnd_vehicle_destroy(F);
        tanksnd_interior_destroy(I);
        tanksnd_interior_bank_free(B);
        out.inside = 0;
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
    // heights of the ground (API 17): level ones change nothing, a hill in the way takes the engine, the tracks and the gun
    {
        const int n = 700;
        std::vector<float> heights(200), none(200, 12.f);
        for (size_t i = 0; i < heights.size(); ++i) { const double x = 300.0 * double(i) / 199 - 150; heights[i] = float(12 + 25 * std::exp(-x * x / 1600)); }
        double run[3] = {}, bang[3] = {};
        for (int q = 0; q < 3; ++q) {
            tanksnd_vehicle* H = tanksnd_vehicle_create(D, 1, 1500, 7, err, sizeof err);
            tanksnd_vehicle_input go{}; go.driver.throttle = 0.5;
            tanksnd_vehicle_listener far{}; far.pos[1] = 300; far.pos[2] = 1.6; far.left[0] = 1;
            tanksnd_vehicle_shot shot{}; shot.ammo = "Pzgr39";
            std::vector<float> l(size_t(n * N)), r(l.size());
            Host e;
            const long before = g_allocs.load();
            for (int b = 0; b < n; ++b) {
                if (q) tanksnd_vehicle_set_terrain(H, q == 1 ? none.data() : heights.data(), 200);
                if (b == 450) tanksnd_vehicle_fire(H, &shot);
                tanksnd_vehicle_begin(H, 0, &go);
                e.run(tanksnd_vehicle_engine_omega(H, 0));
                tanksnd_vehicle_render(H, 0, e.a.data(), e.b.data(), e.c.data(), &far, &l[size_t(b * N)], &r[size_t(b * N)]);
            }
            CHECK(g_allocs.load() == before, "no allocation with heights");
            l.resize(size_t(n * N));
            for (float v : l) bang[q] = std::max(bang[q], double(std::fabs(v)));
            l.resize(size_t(450 * N));
            run[q] = rms(l, size_t(300 * N));
            tanksnd_vehicle_destroy(H);
        }
        auto dB = [](double a, double b) { return 20 * std::log10(a / b); };
        REPORT("300 m, level heights: %.2f dB running, %.2f dB main gun; a hill of 25 m between: %.1f and %.1f dB",
               dB(run[1], run[0]), dB(bang[1], bang[0]), dB(run[2], run[0]), dB(bang[2], bang[0]));
        CHECK(std::fabs(dB(run[1], run[0])) < 0.1 && std::fabs(dB(bang[1], bang[0])) < 0.3, "level heights change nothing");
        CHECK(dB(run[2], run[0]) < -3 && dB(bang[2], bang[0]) < -8, "the hill is in the way");
    }
    // squeal of the tracks (API 18): only when it is asked for, in the turn, without allocations, and away again
    {
        tanksnd_vehicle* A = tanksnd_vehicle_create(D, 1, 1500, 7, err, sizeof err);
        tanksnd_vehicle* B = tanksnd_vehicle_create(D, 1, 1500, 7, err, sizeof err);
        tanksnd_vehicle_input go{}; go.driver.throttle = 0.6; go.driver.steer = TANKSND_STEER_LB;
        tanksnd_vehicle_listener near{}; near.pos[1] = 10; near.pos[2] = 1.6; near.left[0] = 1;
        for (tanksnd_vehicle* x : {A, B}) { tanksnd_vehicle_hold_pose(x, 1); tanksnd_vehicle_set_groups(x, TANKSND_GROUP_TRACK); }
        std::vector<float> l(N), r(N), m(N), q(N);
        Host e;
        double off = 0, on = 0, plain = 0, after = 0;
        long taken = 0;
        for (int b = 0; b < 900; ++b) {
            const long before = g_allocs.load();
            if (b == 200) tanksnd_vehicle_set_squeal(B, TANKSND_SQUEAL_DRY, 0);
            if (b == 700) tanksnd_vehicle_set_squeal(B, TANKSND_SQUEAL_OFF, 0);
            tanksnd_vehicle_begin(A, 0, &go);
            tanksnd_vehicle_begin(B, 0, &go);
            e.run(tanksnd_vehicle_engine_omega(A, 0));
            tanksnd_vehicle_render(A, 0, e.a.data(), e.b.data(), e.c.data(), &near, l.data(), r.data());
            tanksnd_vehicle_render(B, 0, e.a.data(), e.b.data(), e.c.data(), &near, m.data(), q.data());
            taken += g_allocs.load() - before;
            for (size_t k = 0; k < size_t(N); ++k) {
                const double d = double(m[k]) - l[k];
                if (b < 200) off = std::max(off, std::fabs(d));
                else if (b >= 400 && b < 700) { on += d * d; plain += double(l[k]) * l[k]; }
                else if (b >= 850) after = std::max(after, std::fabs(d));
            }
        }
        const double over = 10 * std::log10(on / plain);
        REPORT("squeal in a turn, 10 m to the side: %.1f dB, %+.1f dB against the rest of the tracks", 10 * std::log10(on / (300 * N) / 4e-10), over);
        CHECK(off == 0, "off: not one sample different");
        CHECK(over > -20 && over < 25, "in the turn it can be heard");
        CHECK(after < 1e-3, "gone again: %.1e Pa", after);
        CHECK(taken == 0, "no allocation (%ld)", taken);
        CHECK(std::fabs(tanksnd_drivetrain_track_pull(tanksnd_vehicle_drivetrain(A), 0)) < 4e5, "pull of the sprocket");
        tanksnd_vehicle_destroy(A);
        tanksnd_vehicle_destroy(B);
    }
    // the clutch of the cooling fans (API 20)
    {
        const double w0 = 3.14159265358979323846 / 30, ratio = 124.0 / 110 * 70 / 66;
        // what the fans do is one thing for the load and for the sound: the same speed, sample for sample; out, every
        // sound of theirs is zero once they stand, the load at once; nothing clicks, however it is switched
        tanksnd::dt::DrivetrainParams Q;
        Q.load(tanksnd::Json::load(root + "/data/drivetrain.json"));
        auto T = std::make_unique<tanksnd::dt::DrivetrainSim>();
        auto block = std::make_unique<tanksnd::dt::DrivetrainBlock>();
        T->init(Q, 0, 2000);
        auto fans = std::make_unique<tanksnd::auxil::CoolingFans>();
        tanksnd::auxil::AuxParams P;
        P.load(tanksnd::Json::load(root + "/data/auxiliary.json"));
        fans->init(P, 1, 11);
        constexpr int S = tanksnd::auxil::CoolingFans::COUNT;
        std::vector<std::vector<double>> of(static_cast<size_t>(S), std::vector<double>(N));
        double* pf[S];
        for (size_t i = 0; i < size_t(S); ++i) pf[i] = of[i].data();
        std::vector<double> lever(N, 1.0);
        double apart = 0, steepest = 0, steady = 0, loud = 0, least = 1e9, most = 0, last[S] = {}, clock = 0;
        int rest = -1, back = -1;
        tanksnd::dt::Motion m;
        m.jump = true;
        auto speed = [&] { return T->chain().fans().w; };
        auto load = [&] { return T->chain().fanLoad(); };
        auto run = [&](double rpm, double seconds, bool watch) {
            loud = 0;
            for (int b = 0; b < int(seconds * 48000 / N); ++b, clock += N / 48000.0) {
                tanksnd::dt::DriverInput di;
                di.throttle = 0.15;
                m.crank = rpm * w0;
                T->processBlock(di, *block, &m);
                m.jump = false;
                std::fill(lever.begin(), lever.end(), T->fansIn() ? 1.0 : 0.0);
                if (fans->stage() != T->fanStage()) fans->setStage(T->fanStage());
                tanksnd::auxil::AuxInput ai;
                ai.engineRadPerSec = block->rec.v[tanksnd::dt::R_W0];
                ai.fanClutch[0] = ai.fanClutch[1] = lever.data();
                fans->process(ai, pf);
                apart = std::max({apart, std::fabs(speed() - fans->sideW(0)[N - 1]), std::fabs(fans->sideW(0)[N - 1] - fans->sideW(1)[N - 1])});
                for (size_t i = 0; i < size_t(S); ++i) for (double x : of[i]) {
                    if (clock > 0.1) (watch ? steepest : steady) = std::max(watch ? steepest : steady, std::fabs(x - last[i]));
                    last[i] = x;
                    loud = std::max(loud, std::fabs(x));
                }
                least = std::min(least, load()); most = std::max(most, load());
                if (rest < 0 && speed() == 0) rest = b;
                if (back < 0 && std::fabs(speed() / (rpm * w0 * ratio * (T->fanStage() == 2 ? 1.5 : 1)) - 1) < 5e-3) back = b;
            }
        };
        run(2000, 1, false);
        T->setFanStage(2); run(2000, 3, false);                // the loudest steady state: the yardstick
        const double full2 = load();
        T->setFanStage(1); run(2000, 3, true);
        const double full = load();
        CHECK(std::fabs(full2 / full - 3.375) < 0.05, "load of the two stages %.1f, %.1f N m", full, full2);
        rest = -1; T->setFans(false); least = 1e9; run(2000, 14, true);
        const double stop = rest * N / 48000.0;
        CHECK(rest > 0 && stop > 3 && stop < 13.5 && load() < 1e-9 && least >= 0, "out: they stand after %.1f s, load %.2g N m", stop, load());
        run(2000, 1, true);
        CHECK(loud < 1e-12, "out: no sound of the fans is left (%.2g)", loud);
        back = -1; most = 0; T->setFans(true); run(2000, 4, true);
        const double start = back * N / 48000.0;
        CHECK(back > 0 && start < 3 && most > 1.2 * full && most < 2 * full && std::fabs(load() / full - 1) < 0.01,
              "in: up to speed after %.1f s, load up to %.0f N m, then %.1f", start, most, load());
        for (int i = 0; i < 24; ++i) {                                              // again and again, the stage in between
            T->setFans(i % 2);
            if (i % 3 == 0) T->setFanStage(1 + i / 3 % 2);
            run(2000, 0.11 + 0.07 * (i % 5), true);
        }
        CHECK(steepest <= 1.1 * steady, "no step in their sound: %.3g from sample to sample, %.3g steadily in stage 2", steepest, steady);
        // the engine stops and starts, the stage is changed while it stands, with the clutch out and in
        T->setFanStage(1); T->setFans(true);
        run(800, 6, true); run(0, 1, true);
        CHECK(speed() < 0.5 && load() == 0, "the engine stands: so do the fans (%.2g rad/s)", speed());
        T->setFans(false); run(0, 0.5, true);
        T->setFanStage(2); run(0, 0.5, true); run(800, 2, true); run(800, 0.5, true);
        CHECK(speed() == 0 && loud < 1e-12 && load() == 0, "it starts with the clutch out: they stand (%.2g rad/s, %.2g)", speed(), loud);
        T->setFans(true); run(800, 6, true);
        CHECK(std::fabs(speed() / (800 * w0 * ratio * 1.5) - 1) < 0.01, "in again: the stage set meanwhile");
        T->setFans(false); run(0, 20, true);
        CHECK(speed() == 0, "out and the engine off: they run down");
        T->setFans(true); run(0, 1, true); run(800, 6, true);
        CHECK(std::fabs(speed() / (800 * w0 * ratio * 1.5) - 1) < 0.01, "in before the start: the engine takes them along (%.1f rad/s)", speed());
        CHECK(apart == 0, "load and sound have one speed of the fans (%.2g rad/s apart)", apart);
        REPORT("cooling fans at 2000 rpm, stage 1: at rest %.1f s after the clutch is out, up to speed %.1f s after it is in; load %.0f N m, %.0f at most while it slips",
               stop, start, full, most);

        // the whole vehicle behind a host: the switch reaches both; the engine's load is the host's (its fuel has the fans in
        // it, they do not count twice); the rest stays as it was; three frames as one; no allocation
        std::vector<float> l[3], r(N);
        double share[3] = {}, fan[3] = {}, turn[3] = {};
        int ins[3] = {};
        for (int q = 0; q < 3; ++q) {                                               // in; out, and in after 250 blocks; the same with three frames
            tanksnd_vehicle* F = tanksnd_vehicle_create(D, 0, 800, 7, err, sizeof err);
            tanksnd_vehicle_hold_pose(F, 1);
            tanksnd_vehicle_listener near{};
            near.pos[0] = -2; near.pos[1] = 20; near.pos[2] = 1.6; near.left[0] = 1;
            tanksnd_vehicle_input vi{};
            vi.driver.throttle = 0.2;
            tanksnd_vehicle_motion vm{};
            vm.drive.crank = 800 * w0;
            for (int s = 0; s < 2; ++s) for (int i = 0; i < 8; ++i) vm.wheel_load[s][i] = 3e4;
            const int frames = q == 2 ? 3 : 1, blocks = 400;
            tanksnd_vehicle_separate_auxiliaries(F, q == 2);
            l[q].assign(size_t(blocks * N), 0.f);
            float silent[N] = {};
            const long before = g_allocs.load();
            for (int b = 0; b < blocks + frames - 1; ++b) {
                if (q && (b == 0 || b == 250)) tanksnd_vehicle_set_fans(F, b > 0);
                tanksnd_vehicle_follow(F, &vm);
                if (b < blocks) tanksnd_vehicle_begin(F, b % frames, &vi);
                if (q == 2 && b >= 1 && b <= blocks) tanksnd_vehicle_auxiliaries(F, (b - 1) % 3);
                const int o = b - frames + 1;
                if (o < 0) continue;
                tanksnd_vehicle_render(F, o % frames, silent, silent, silent, &near, &l[q][size_t(o * N)], r.data());
                if (o == 245) { turn[q] = tanksnd_vehicle_fan_speed(F, 0) + tanksnd_vehicle_fan_speed(F, 1) + tanksnd_vehicle_fan_speed(F, 2); ins[q] = tanksnd_vehicle_fans(F); }
                if (o < 150 || o >= 245) continue;
                share[q] = tanksnd_vehicle_v1_load(F, o % frames)[N - 1];
                for (int i = 0; i < tanksnd_vehicle_emitter_count(F); ++i)
                    if (!std::strncmp(tanksnd_vehicle_emitter_name(F, i), "fan", 3))
                        for (int k = 0; k < N; ++k) fan[q] = std::max(fan[q], double(std::fabs(tanksnd_vehicle_emitter_dry(F, i)[k])));
            }
            CHECK(g_allocs.load() == before, "no allocation when the fans are switched");
            CHECK(ins[q] == !q && tanksnd_vehicle_fans(F) == 1, "in or out");
            CHECK(!q || (tanksnd_vehicle_fan_speed(F, 0) > 5 && tanksnd_vehicle_fan_speed(F, 0) < 90), "they come up to speed: %.0f rad/s", tanksnd_vehicle_fan_speed(F, 0));
            tanksnd_vehicle_destroy(F);
        }
        auto level = [](const std::vector<float>& x) { return 20 * std::log10(rms({x.begin() + 150 * N, x.begin() + 245 * N}, 0) / 2e-5); };
        REPORT("vehicle without its exhaust at 20 m, 800 rpm: %.1f dB with the fans, %.1f without", level(l[0]), level(l[1]));
        CHECK(fan[0] > 0.01 && fan[1] == 0, "the fans are out of the sound (%.2g, %.2g)", fan[0], fan[1]);
        CHECK(std::fabs(turn[0] / (2 * 800 * w0 * ratio) - 1) < 0.01 && turn[1] == 0, "their speed for the eye");
        CHECK(std::fabs(share[1] - share[0]) < 2e-3, "behind a host the load of the engine is the host's: %.4f, %.4f", share[0], share[1]);
        CHECK(l[1] == l[2], "the fans out, with three frames and apart: the same samples");

        // without a host the engine here has less to do
        double own[2];
        std::vector<std::vector<float>> od(static_cast<size_t>(tanksnd_drivetrain_source_count()), std::vector<float>(N));
        std::vector<float*> pd;
        for (auto& x : od) pd.push_back(x.data());
        for (int q = 0; q < 2; ++q) {
            tanksnd_drivetrain* X = tanksnd_drivetrain_create(D, 0, 800, 3);
            tanksnd_drivetrain_set_fans(X, !q);
            tanksnd_driver_input di{};
            for (int b = 0; b < 700; ++b) tanksnd_drivetrain_process(X, &di, pd.data());
            own[q] = 0;
            for (int b = 0; b < 200; ++b) { tanksnd_drivetrain_process(X, &di, pd.data()); for (int k = 0; k < N; ++k) own[q] += tanksnd_drivetrain_engine_torque(X)[k] / (200 * N); }
            if (!q) CHECK(std::fabs(tanksnd_drivetrain_fan_load(X) - 7.2) < 2, "fans at idling speed: %.1f N m", tanksnd_drivetrain_fan_load(X));
            tanksnd_drivetrain_destroy(X);
        }
        CHECK(own[0] - own[1] > 4 && own[0] - own[1] < 10, "idling: the engine gives %.1f N m less with the clutch out", own[0] - own[1]);
    }
    tanksnd_vehicle_destroy(V);
    tanksnd_vehicle_destroy(W);
    tanksnd_data_free(D);
    return finish("test_vehicle");
}
