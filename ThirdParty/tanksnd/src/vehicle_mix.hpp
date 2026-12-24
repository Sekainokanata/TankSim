// Internal: the baked settings of the whole-vehicle mix and the guns, held by tanksnd_data (c_api.cpp).
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "tanksnd/json.hpp"
#include "tanksnd/tanksnd_c.h"
namespace tanksnd {
// The parts of a main gun shot that are baked (tools/bake_gun_shot.py) and the constants of weapons.cpp.
struct BakedSignals {
    struct Signal { std::string name; int start = 0, count = 0; size_t at = 0; float scale = 0; };
    std::vector<int16_t> pcm;
    bool loaded() const { return !pcm.empty(); }
    // <stem>.json and <stem>.i16; returns the json and in the same order as its "signals" where they are
    std::vector<Signal> read(const std::string& stem, Json& J);
    // adds samples [t0, t0 + BLOCK) of the signal's clock; false if there is nothing of this signal in it
    bool add(const Signal& s, long long t0, float gain, float* out) const;
};
struct GunData : BakedSignals {
    Json weapons;                                        // data/weapons.json, for weap::Weapons::load
    std::vector<Signal> inside;                          // by the source names of the interior bank
    Signal jet;                                          // Pa*m at 1 m, mean over the directions
    double leaves = 0;                                   // s from the primer until the projectile leaves
    std::array<double, 3> trunnion{}, muzzle{};
    std::array<double, 2> turret{};
    void load(const std::string& dir);
};
// One round of the coaxial MG 34 inside (tools/bake_coax.py), on the clock of its cycle.
struct CoaxData : BakedSignals {
    enum { FIRE = 0, LOCK = 1, CHANGE = 2, PARTS = 3 };         // CHANGE: a new belt, from the last round on
    std::vector<std::string> names;                      // sources of the interior bank
    struct Part { int source; Signal signal; };
    std::vector<Part> parts[PARTS];                      // variant after variant
    std::vector<int> first[PARTS];                           // of each variant in parts, and the end
    int variants[PARTS] = {};
    double period = 0, jitter = 0, sear = 0;             // s; of the period: standard deviation, where the bolt is held
    double change = 0;                                   // s, a new belt
    std::array<double, 3> muzzle{};
    void load(const std::string& dir);
};
struct EngineStartParams;
const EngineStartParams* dataStart(const tanksnd_data* d);
const GunData* dataGun(const tanksnd_data* d);           // NULL without the files
const CoaxData* dataCoax(const tanksnd_data* d);         // NULL without the files
const Json* dataSurroundings(const tanksnd_data* d);     // NULL without data/surroundings.json
const Json* dataVehicleMix(const tanksnd_data* d);   // NULL without data/vehicle_mix.json
}
