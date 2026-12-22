// Hull directivity from the BEM tables of tank_hull_model (design doc 8.2):
// A = tank / bare rigid ground, per source, third-octave band (25 .. 250 Hz),
// observation azimuth / elevation about the turret axis, turret angle.
// Lookup rule (bem/README.md 3, written down in tools/hull_lookup.py):
//   bilinear in azimuth (periodic) and elevation; periodic linear in the turret
//   angle, with the missing 90 / 270 deg bands completed from the computed ones;
//   160 .. 250 Hz at turret 0 only; 0 dB at and below 20 Hz; the 250 Hz value above.
// The tables cover the low frequencies only (coarse cloud run, README 4).
#pragma once
#include <array>
#include <string>
#include <vector>

#include "tanksnd/json.hpp"

namespace tanksnd {

class HullDirectivity {
public:
    static constexpr int NAZ = 36, NEL = 9, NT = 4;
    void load(const Json& root);                       // data/hull.json (tools/bake_hull.py)
    int sourceCount() const { return int(names_.size()); }
    int sourceIndex(const std::string& name) const;    // -1 if unknown
    const std::string& sourceName(int i) const { return names_[size_t(i)]; }
    int bandCount() const { return int(bands_.size()); }
    double bandHz(int b) const { return bands_[size_t(b)]; }
    // emitter position in the vehicle frame (m); muzzle and coax_mg turn with the turret (deg, 90 = left)
    std::array<double, 3> sourcePosition(int i, double turretDeg) const;
    // band gains (dB, bandCount values) towards listener L (vehicle frame, m)
    void bandDb(int i, const std::array<double, 3>& L, double turretDeg, double* out) const;
    // gain (dB) at nf frequencies from the band values (see the rule above)
    void gainDb(const double* band, const double* f, int nf, double* out) const;

private:
    std::vector<std::string> names_;
    std::vector<double> bands_, el_;
    std::vector<std::array<double, 3>> pos0_;
    std::vector<char> turns_;
    std::array<double, 2> axis_{{0.0, 0.0}};      // turret axis, from data/hull.json
    double centreX_ = 0.0;                        // observation centre, from data/hull.json
    // A[(((t * nb + b) * ns + s) * NAZ + a) * NEL + e]
    std::vector<double> A_;
    size_t idx(int t, int b, int s, int a, int e) const {
        return ((((size_t(t) * bands_.size() + size_t(b)) * names_.size() + size_t(s)) * NAZ + size_t(a)) * NEL) + size_t(e);
    }
};

}  // namespace tanksnd
