// Where the projectiles arrive (src/impact.cpp) against tank_weapon_sound wsound/impact.py (tools/ref_impact.py), and
// in the whole vehicle: when it is heard and how loud, outside and inside, the hills, and the belt of the machine gun.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <new>
#include <string>
#include <vector>

#include "../src/impact.hpp"
#include "check.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/tanksnd_c.h"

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

static double rel(double a, double b) { return std::fabs(a - b) / std::max(std::fabs(b), 1e-30); }
static double db(double e) { return 10 * std::log10(std::max(e, 1e-30)); }

struct Heard { std::vector<float> l; long allocs = 0; };
// the vehicle stands at 0, 0 and only its guns and what they hit are heard
template <class Host> static Heard listen(const tanksnd_data* D, const tanksnd_vehicle_listener& L, double seconds, Host&& host,
                                          tanksnd_interior* I = nullptr, const tanksnd_interior_bank* bank = nullptr, int frames = 1) {
    char err[256] = "";
    tanksnd_vehicle* V = tanksnd_vehicle_create(D, 0, 800, 7, err, sizeof err);
    Heard h;
    if (!V) return h;
    tanksnd_vehicle_set_groups(V, TANKSND_GROUP_GUN);
    tanksnd_vehicle_hold_pose(V, 1);
    if (I) tanksnd_vehicle_set_interior(V, I, bank);
    tanksnd_vehicle_input in{};
    const int nb = int(seconds * FS / BLOCK);
    h.l.assign(size_t(nb * BLOCK), 0.f);
    std::vector<float> r(h.l.size());
    const long a = g_allocs.load();
    for (int b = 0; b < nb + frames - 1; ++b) {
        host(V, b);
        if (b < nb) tanksnd_vehicle_begin(V, b % frames, &in);
        const int q = b - frames + 1;
        if (q >= 0) tanksnd_vehicle_render(V, q % frames, nullptr, nullptr, nullptr, &L, &h.l[size_t(q * BLOCK)], &r[size_t(q * BLOCK)]);
    }
    h.allocs = g_allocs.load() - a;
    tanksnd_vehicle_destroy(V);
    return h;
}
static double peakOf(const std::vector<float>& x, double from, double to) {
    float p = 0;
    for (size_t i = size_t(from * FS); i < std::min(size_t(to * FS), x.size()); ++i) p = std::max(p, std::fabs(x[i]));
    return p;
}
static double first(const std::vector<float>& x, double above) {
    for (size_t i = 0; i < x.size(); ++i) if (std::fabs(x[i]) > above) return double(i) / FS;
    return -1;
}

int main() {
    char err[256] = "";
    const std::string root = TANKSND_ROOT;
    tanksnd_data* D = tanksnd_data_load((root + "/data").c_str(), err, sizeof err);
    CHECK(D != nullptr, "data load: %s", err);
    if (!D) return finish("test_impact");
    const Json W = Json::load(root + "/data/weapons.json"), R = Json::load(root + "/tests/ref/impact.json");
    {
        Impacts M;
        M.init(D, W, 1);
        double worst = 0;
        for (size_t i = 0; i < R["bursts"].size(); ++i) {
            const Json& b = R["bursts"][i];
            const int s = M.shellIndex(b["ammo"].str().c_str());
            worst = std::max({worst, rel(M.burstPeak(s, b["depth"].num(), b["r"].num()), b["peak"].num()), rel(M.burstPeakTime(s, b["r"].num()), b["T"].num())});
        }
        REPORT("bursts: peak and duration, max rel err %.1e", worst);
        CHECK(worst < 1e-9, "bursts");
        worst = 0;
        for (size_t i = 0; i < R["blows"].size(); ++i) {
            const Json& b = R["blows"][i];
            Hit h;
            h.shell = M.shellIndex(b["ammo"].str().c_str()); h.soil = int(b["soil"].num()); h.speed = b["speed"].num(); h.inGround = b["stop"].num();
            h.thrown = b["thrown"].num(); h.thrownEnergy = b["energy"].num();
            for (int k = 0; k < 2; ++k) {
                std::vector<float> x(4800, 0.f);
                if (k) M.soil(h, x.data(), 4800, 0); else M.entry(h, x.data(), 4800, 0);
                double e = 0;
                for (float v : x) e += double(v) * v;
                const Json& r = b[k ? "dome" : "entry"];
                worst = std::max({worst, rel(*std::max_element(x.begin(), x.end()), r[0].num()), rel(*std::min_element(x.begin(), x.end()), r[1].num()),
                                  rel(e, r[2].num())});
            }
        }
        REPORT("blow and thrown soil: max rel err %.1e", worst);
        CHECK(worst < 1e-3, "blow and soil");
    }

    tanksnd_vehicle_listener L{};
    L.pos[0] = -11; L.pos[2] = 3; L.left[1] = 1;
    const double c = 340.3, latency = tanksnd_prop_latency() / FS;
    // the whine alone, by its level in steps of 0.1 s: against Python before the air and the ground
    {
        for (size_t i = 0; i < R["whines"].size(); ++i) {
            const Json& w = R["whines"][i];
            tanksnd_hit h{};
            h.ammo = w["ammo"].str().c_str(); h.soil = 1; h.speed = 0;
            tanksnd_vehicle_listener A{};
            A.pos[2] = 1.3; A.left[1] = 1;
            h.place[0] = -w["to_listener"][0].num(); h.place[1] = -w["to_listener"][1].num();
            for (int q = 0; q < 3; ++q) h.leaves[q] = w["leaves"][size_t(q)].num();
            const double r = std::hypot(h.place[0], h.place[1]);
            const Heard y = listen(D, A, r / c + 1.2, [&](tanksnd_vehicle* V, int b) {
                if (b == 0) { tanksnd_vehicle_set_outdoor(V, 0, 0); CHECK(tanksnd_vehicle_hit(V, &h) == 0, "a hit is taken"); }
            });
            double e = 0, p = 0;
            const double t0 = r / c + latency + 0.02;
            for (size_t k = size_t(t0 * FS); k < size_t((t0 + 0.4) * FS); ++k) e += double(y.l[k]) * y.l[k] / (0.4 * FS);
            for (size_t k = 0; k < 4; ++k) p += w["rms"][k].num() * w["rms"][k].num() / 4 / (r * r);
            REPORT("whine of %s, %.0f m away: %.1f dB, Python without air and head %.1f", h.ammo, r, db(e) + 94, db(p) + 94);
            CHECK(db(e) - db(p) > -9 && db(e) - db(p) < 6, "level of the whine");       // drawn spin, air, head
        }
    }
    // a high-explosive shell 300 m ahead: when it should be, as loud as it should be, from the hills later; three frames the same
    tanksnd_hit he{};
    he.ammo = "Sprgr"; he.soil = 1; he.place[0] = 300; he.speed = 700; he.bursts = 1; he.depth = 0.05; he.in_ground_s = 2e-4;
    he.thrown = 0.07; he.thrown_energy = 2e5;
    {
        auto host = [&](tanksnd_vehicle* V, int b) { if (b == 10) CHECK(tanksnd_vehicle_hit(V, &he) == 0, "a hit is taken"); };
        const Heard y = listen(D, L, 4, host), z = listen(D, L, 4, host, nullptr, nullptr, 3);
        const double at = first(y.l, 5), due = 10.0 * BLOCK / FS + 311 / c + latency + 0.02, p = peakOf(y.l, 0, 4);
        REPORT("Sprgr. at 311 m: %.0f Pa, %.1f ms after the way of the sound; %.2f Pa from the hills after half a second", p, 1000 * (at - due), peakOf(y.l, at + 0.5, 4));
        CHECK(at - due > -0.012 && at - due < 0.004, "arrives when the sound does (the front of the blast a little faster)");
        CHECK(p > 30 && p < 160, "level of the burst (free of ground and air: 90 Pa)");
        CHECK(peakOf(y.l, at + 0.5, 4) > 0.02, "the hills send it back");
        CHECK(y.allocs == 0, "no allocation (%ld)", y.allocs);
        CHECK(y.l == z.l, "three frames give the same samples");
    }
    // a burst of the machine gun: all bullets are heard, and nothing is allocated while the places wander
    {
        tanksnd_hit mg{};
        mg.ammo = "sS"; mg.speed = 600; mg.in_ground_s = 0.002; mg.thrown = 1e-4; mg.thrown_energy = 60; mg.soil = 1;
        const Heard y = listen(D, L, 4, [&](tanksnd_vehicle* V, int b) {
            if (b % 13 || b >= 13 * 30) return;
            mg.place[0] = 120 + 15 * ((b / 13 * 7) % 5) / 4.0; mg.place[1] = b / 13 * 1.5;
            mg.leaves[0] = b % 2 ? 250 : 0; mg.leaves[2] = b % 2 ? 40 : 0;
            CHECK(tanksnd_vehicle_hit(V, &mg) == 0, "a hit is taken");
        });
        int n = 0, last = -4800;
        const double p = peakOf(y.l, 0, 4);
        for (int i = 0; i < int(y.l.size()); ++i) if (std::fabs(y.l[size_t(i)]) > 0.35 * p && i - last > 960) { ++n; last = i; }
        REPORT("30 bullets into a field 130 m away: %d heard, up to %.2f Pa", n, p);
        CHECK(n >= 25 && n <= 31, "the bullets are heard one by one");
        CHECK(p > 0.05 && p < 3, "level of the bullets");
        CHECK(y.allocs == 0, "no allocation");
        tanksnd_hit bad = mg;
        bad.ammo = "stone";
        listen(D, L, 0.1, [&](tanksnd_vehicle* V, int b) {
            if (b) return;
            CHECK(tanksnd_vehicle_hit(V, &bad) < 0, "unknown ammo");
            int taken = 0;
            for (int k = 0; k < 20; ++k) taken += tanksnd_vehicle_hit(V, &mg) == 0;
            CHECK(taken == 8, "eight hits for a block");
        });
    }
    // inside, hatches closed: the burst comes through the roof, and the belt of the machine gun ends and is changed
    L.inside = 1;
    auto load = [&](const std::string& dir) { return tanksnd_interior_bank_load(dir.c_str(), "driver", nullptr, 0, err, sizeof err); };
    tanksnd_interior_bank* bank = load(root + "/tests/ref/interior");
    CHECK(bank != nullptr, "interior bank: %s", err);
    if (bank) {
        tanksnd_interior* I = tanksnd_interior_create(bank, 0);
        const Heard y = listen(D, L, 2.5, [&](tanksnd_vehicle* V, int b) { if (b == 10) tanksnd_vehicle_hit(V, &he); }, I, bank);
        tanksnd_interior_destroy(I);
        const double p = peakOf(y.l, 0, 2.5);
        REPORT("the same burst inside: %.3f Pa", p);
        CHECK(p > 0.005 && p < 20, "a burst is heard inside, much weaker");
        tanksnd_interior_bank_free(bank);
    }
    // the small bank of the tests has no point for the machine gun: only where the whole one was baked
    const char* baked = std::getenv("TANKSND_INTERIOR");
    bank = load(baked ? baked : root + "/data/interior");
    if (!bank) {
        REPORT("the change of the belt is not checked: %s", err);
    } else {
        const double end = 1.0;
        auto fire = [&](double change) {
            tanksnd_interior* J = tanksnd_interior_create(bank, 0);
            const Heard x = listen(D, L, 11, [&](tanksnd_vehicle* V, int b) {
                const double t = b * double(BLOCK) / FS;
                tanksnd_vehicle_coax(V, t < end || t > 10 ? 1 : 0, 0);
                tanksnd_vehicle_coax_belt(V, change > 0 && t >= end && t < end + change ? end + change - t : 0);
            }, J, bank);
            tanksnd_interior_destroy(J);
            CHECK(x.allocs == 0, "no allocation while the belt is changed");
            return x.l;
        };
        const std::vector<float> belt = fire(8), none = fire(0), off = fire(1);
        REPORT("inside: firing %.0f Pa, empty chamber %.1f Pa (without %.2f), changing the belt %.2f, %.2f, %.2f Pa; again %.0f Pa", peakOf(belt, 0.5, 1), peakOf(belt, 1.1, 1.2),
               peakOf(none, 1.1, 1.2), peakOf(belt, 2.1, 3), peakOf(belt, 5, 5.6), peakOf(belt, 7.1, 7.5), peakOf(belt, 10.1, 11));
        CHECK(peakOf(belt, 7.1, 7.5) > 20 * peakOf(none, 7.1, 7.5) && peakOf(belt, 2.1, 3) > 20 * peakOf(none, 2.1, 3), "the change is heard");
        CHECK(peakOf(belt, 7.1, 7.5) < 0.5 * peakOf(belt, 0.5, 1), "and is weaker than the shots");
        CHECK(peakOf(off, 4, 9.5) < 0.05 * peakOf(belt, 4, 9.5), "a change that is called off is silent");
        CHECK(peakOf(belt, 10.1, 11) > 0.5 * peakOf(belt, 0.5, 1), "with the new belt it fires");
        // the main gun with the hatches shut: the blast comes through the gaps, far above the ringing of the gun after it
        // and the case on the floor (1.5 s later), and weaker when the gun points to the rear
        if (tanksnd_interior_rep_for_source(bank, "driver_hatch_aperture") < 0) {
            REPORT("the blast inside is not checked: %s", "the bank is from before, tools/bake_interior.py --add");
        } else {
            double blast[2];
            for (int k = 0; k < 2; ++k) {
                tanksnd_interior* J = tanksnd_interior_create(bank, 0);
                tanksnd_vehicle_shot shot{}; shot.ammo = "Pzgr39"; shot.turret_azimuth = k * 3.14159265358979;
                const Heard x = listen(D, L, 2.5, [&](tanksnd_vehicle* V, int b) { if (b == 94) tanksnd_vehicle_fire(V, &shot); }, J, bank);
                tanksnd_interior_destroy(J);
                CHECK(x.allocs == 0, "no allocation while the gun fires");
                const double from = 94.0 * BLOCK / FS, ringing = peakOf(x.l, from + 0.1, from + 0.9), floor = peakOf(x.l, from + 1.4, from + 1.7);
                blast[k] = peakOf(x.l, from, from + 0.08);
                REPORT("the main gun inside, turret at %d deg: blast %.0f Pa, then %.0f, the case on the floor %.0f", 180 * k, blast[k], ringing, floor);
                CHECK(peakOf(x.l, from, from + 0.014) < 40, "only the gun itself before it can be there");
                CHECK(blast[k] > 2 * ringing && blast[k] > 2 * floor, "the blast is louder than what follows");
            }
            CHECK(blast[0] > 500 && blast[0] < 2000 && blast[1] < 0.6 * blast[0], "level of the blast inside");
        }
        tanksnd_interior_bank_free(bank);
    }
    tanksnd_data_free(D);
    return finish("test_impact");
}
