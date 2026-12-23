// Internal: the baked settings of the whole-vehicle mix and the main gun, held by tanksnd_data (c_api.cpp).
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "tanksnd/json.hpp"
#include "tanksnd/tanksnd_c.h"
namespace tanksnd {
// The parts of a main gun shot that are baked (tools/bake_gun_shot.py) and the constants of weapons.cpp.
struct GunData {
    struct Signal { std::string name; int start = 0, count = 0; size_t at = 0; float scale = 0; };
    Json weapons;                                        // data/weapons.json, for weap::Weapons::load
    std::vector<Signal> inside;                          // by the source names of the interior bank
    Signal jet;                                          // Pa*m at 1 m, mean over the directions
    std::vector<int16_t> pcm;
    double leaves = 0;                                   // s from the primer until the projectile leaves
    std::array<double, 3> trunnion{}, muzzle{};
    std::array<double, 2> turret{};
    bool loaded() const { return !pcm.empty(); }
    void load(const std::string& dir);
    // adds samples [t0, t0 + BLOCK) of the shot clock; false if there is nothing of this signal in it
    bool add(const Signal& s, long long t0, float gain, float* out) const;
};
struct EngineStartParams;
const EngineStartParams* dataStart(const tanksnd_data* d);
const GunData* dataGun(const tanksnd_data* d);           // NULL without the files
const Json* dataSurroundings(const tanksnd_data* d);     // NULL without data/surroundings.json
const Json* dataVehicleMix(const tanksnd_data* d);   // NULL without data/vehicle_mix.json
}
