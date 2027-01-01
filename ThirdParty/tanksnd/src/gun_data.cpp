// The baked signals of the main gun (gun_shot, tools/bake_gun_shot.py) and the MG 34s (coax and bow_mg, tools/bake_coax.py).
#include <algorithm>
#include <fstream>
#include <stdexcept>

#include "tanksnd/dsp.hpp"
#include "vehicle_mix.hpp"

namespace tanksnd {

std::vector<BakedSignals::Signal> BakedSignals::read(const std::string& stem, Json& J) {
    J = Json::load(stem + ".json");
    std::ifstream f(stem + ".i16", std::ios::binary);
    std::vector<unsigned char> raw((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    const size_t n = size_t(J["samples"].num());
    if (raw.size() != 2 * n) throw std::runtime_error(stem + ".i16: wrong size (git lfs pull?)");
    const Json& T = J["signals"];
    std::vector<Signal> out;
    for (size_t i = 0; i < T.size(); ++i) {
        Signal s;
        s.name = T[i]["name"].str();
        s.start = int(T[i]["start"].num()); s.count = int(T[i]["count"].num());
        s.at = size_t(T[i]["at"].num()); s.scale = float(T[i]["scale"].num());
        if (s.count < 0 || s.at + size_t(s.count) > n) throw std::runtime_error(stem + ".json: " + s.name);
        out.push_back(s);
    }
    pcm.resize(n);
    for (size_t i = 0; i < n; ++i) pcm[i] = int16_t(uint16_t(raw[2 * i] | (raw[2 * i + 1] << 8)));
    return out;
}

bool BakedSignals::add(const Signal& s, long long t0, float gain, float* out) const {
    const long long a = std::max(t0, (long long)s.start), b = std::min(t0 + BLOCK, (long long)s.start + s.count);
    const float g = gain * s.scale;
    for (long long t = a; t < b; ++t) out[t - t0] += g * float(pcm[s.at + size_t(t - s.start)]);
    return a < b;
}

void GunData::load(const std::string& dir) {
    weapons = Json::load(dir + "/weapons.json");
    Json J;
    for (const Signal& s : read(dir + "/gun_shot", J)) if (s.name == "jet") jet = s; else inside.push_back(s);
    leaves = J["leaves_s"].num();
    ammo = J["ammo"].str();
    for (size_t i = 0; i < J["openings"].size(); ++i) {
        const Json& o = J["openings"][i];
        const size_t k = size_t(std::find_if(inside.begin(), inside.end(), [&](const Signal& s) { return s.name == o["name"].str(); }) - inside.begin());
        if (k == inside.size()) throw std::runtime_error("gun_shot.json: no signal for " + o["name"].str());
        openings.push_back({k, {o["pos"][0].num(), o["pos"][1].num(), o["pos"][2].num()}, o["turret"].boolean()});
    }
    for (size_t i = 0; i < 3; ++i) { trunnion[i] = J["trunnion"][i].num(); muzzle[i] = J["muzzle"][i].num(); }
    for (size_t i = 0; i < 2; ++i) turret[i] = J["turret_axis"][i].num();
}

void MgData::load(const std::string& stem) {
    Json J;
    const std::vector<Signal> all = read(stem, J);
    static const char* called[PARTS] = {"fire", "lock", "change"};
    variants[FIRE] = variants[LOCK] = int(J["variants"].num());
    if (J.has("changes")) { variants[CHANGE] = int(J["changes"].num()); change = J["change_s"].num(); }
    period = J["period_s"].num(); jitter = J["period_jitter"].num(); sear = J["sear"].num();
    for (size_t i = 0; i < 3; ++i) muzzle[i] = J["muzzle"][i].num();
    swings = J.has("ball");
    if (swings) {
        front = J["front_x"].num();
        for (size_t i = 0; i < 3; ++i) ball[i] = J["ball"][i].num();
        for (size_t i = 0; i < 2; ++i) { azimuth[i] = J["azimuth_deg"][i].num() * PI / 180; elevation[i] = J["elevation_deg"][i].num() * PI / 180; }
    }
    for (int p = 0; p < PARTS; ++p) {
        for (int v = 0; v < variants[p]; ++v) {
            first[p].push_back(int(parts[p].size()));
            for (size_t i = 0; i < all.size(); ++i) {
                const Json& T = J["signals"][i];
                if (int(T["variant"].num()) != v || T["part"].str() != called[p]) continue;
                size_t k = size_t(std::find(names.begin(), names.end(), all[i].name) - names.begin());
                if (k == names.size()) names.push_back(all[i].name);
                parts[p].push_back({int(k), all[i]});
            }
        }
        first[p].push_back(int(parts[p].size()));
    }
    if (variants[FIRE] < 1 || period <= 0) throw std::runtime_error(stem + ".json");
}

}  // namespace tanksnd
