// The baked parts of a main gun shot (data/gun_shot.json, gun_shot.i16; tools/bake_gun_shot.py).
#include <algorithm>
#include <fstream>
#include <stdexcept>

#include "tanksnd/dsp.hpp"
#include "vehicle_mix.hpp"

namespace tanksnd {

void GunData::load(const std::string& dir) {
    weapons = Json::load(dir + "/weapons.json");
    const Json J = Json::load(dir + "/gun_shot.json");
    std::ifstream f(dir + "/gun_shot.i16", std::ios::binary);
    std::vector<unsigned char> raw((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    const size_t n = size_t(J["samples"].num());
    if (raw.size() != 2 * n) throw std::runtime_error("gun_shot.i16: wrong size (git lfs pull?)");
    leaves = J["leaves_s"].num();
    for (size_t i = 0; i < 3; ++i) { trunnion[i] = J["trunnion"][i].num(); muzzle[i] = J["muzzle"][i].num(); }
    for (size_t i = 0; i < 2; ++i) turret[i] = J["turret_axis"][i].num();
    const Json& T = J["signals"];
    for (size_t i = 0; i < T.size(); ++i) {
        Signal s;
        s.name = T[i]["name"].str();
        s.start = int(T[i]["start"].num()); s.count = int(T[i]["count"].num());
        s.at = size_t(T[i]["at"].num()); s.scale = float(T[i]["scale"].num());
        if (s.count < 0 || s.at + size_t(s.count) > n) throw std::runtime_error("gun_shot.json: " + s.name);
        if (s.name == "jet") jet = s; else inside.push_back(s);
    }
    pcm.resize(n);
    for (size_t i = 0; i < n; ++i) pcm[i] = int16_t(uint16_t(raw[2 * i] | (raw[2 * i + 1] << 8)));
}

bool GunData::add(const Signal& s, long long t0, float gain, float* out) const {
    const long long a = std::max(t0, (long long)s.start), b = std::min(t0 + BLOCK, (long long)s.start + s.count);
    const float g = gain * s.scale;
    for (long long t = a; t < b; ++t) out[t - t0] += g * float(pcm[s.at + size_t(t - s.start)]);
    return a < b;
}

}  // namespace tanksnd
