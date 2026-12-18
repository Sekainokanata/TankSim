// See hull.hpp and tools/hull_lookup.py (the Python statement of the same rule).
#include "tanksnd/hull.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "tanksnd/dsp.hpp"

namespace tanksnd {

void HullDirectivity::load(const Json& R) {
    names_.clear();
    for (size_t i = 0; i < R["sources"].size(); ++i) names_.push_back(R["sources"][i].str());
    bands_ = R["bands_hz"].numArray();
    if (bands_.empty() || bands_.size() > 32) throw std::runtime_error("hull.json: 1 .. 32 bands");
    el_ = R["el_obs_deg"].numArray();
    if (R["az_obs_deg"].size() != NAZ || el_.size() != NEL) throw std::runtime_error("hull.json: grid size");
    const auto c = R["observation_centre_m"].numArray();
    centreX_ = c[0];
    const auto ax = R["turret_axis_m"].numArray();
    axis_ = {ax[0], ax[1]};
    pos0_.clear(); turns_.clear();
    for (size_t i = 0; i < names_.size(); ++i) {
        auto p = R["position_m_turret0"][i].numArray();
        pos0_.push_back({p[0], p[1], p[2]});
        turns_.push_back(R["turns_with_turret"][i].boolean() ? 1 : 0);
    }
    const int nb = int(bands_.size()), ns = int(names_.size());
    A_.assign(size_t(NT) * nb * ns * NAZ * NEL, 0.0);
    std::vector<char> have(static_cast<size_t>(NT * nb), 0);
    for (size_t k = 0; k < R["tables"].size(); ++k) {
        const Json& T = R["tables"][k];
        const int ta = int(T["turret_deg"].num());
        const int ti = ta / 90;
        if (ta % 90 || ti < 0 || ti >= NT) throw std::runtime_error("hull.json: turret angle");
        int bi = 0;
        for (int b = 1; b < nb; ++b) if (std::fabs(bands_[b] - T["band_hz"].num()) < std::fabs(bands_[bi] - T["band_hz"].num())) bi = b;
        for (int s = 0; s < ns; ++s)
            for (int a = 0; a < NAZ; ++a) {
                auto row = T["A_db"][size_t(s)][size_t(a)].numArray();
                for (int e = 0; e < NEL; ++e) A_[idx(ti, bi, s, a, e)] = row[size_t(e)];
            }
        have[size_t(ti * nb + bi)] = 1;
    }
    if (!std::all_of(have.begin(), have.begin() + nb, [](char h) { return h; })) throw std::runtime_error("hull.json: turret 0 incomplete");
    auto H = [&](int t, int b) { return have[size_t(t * nb + b)] != 0; };
    std::vector<double> lb(static_cast<size_t>(nb));
    for (int b = 0; b < nb; ++b) lb[size_t(b)] = std::log(bands_[b]);
    const size_t cell = size_t(ns) * NAZ * NEL;
    for (int ti : {1, 3}) {
        std::vector<int> cb;
        for (int b = 0; b < nb; ++b) if (H(ti, b) && H(0, b)) cb.push_back(b);
        for (int b = 0; b < nb; ++b) {
            if (H(ti, b) || !H(2, b)) continue;
            if (cb.empty()) throw std::runtime_error("hull.json: no band at turret 90 / 270");
            const double x = lb[size_t(b)];
            int j0, j1; double w;
            if (x <= lb[size_t(cb.front())]) { j0 = j1 = cb.front(); w = 0; }
            else if (x >= lb[size_t(cb.back())]) { j0 = j1 = cb.back(); w = 0; }
            else {
                size_t j = 0;
                while (j + 1 < cb.size() && lb[size_t(cb[j + 1])] < x) ++j;
                j0 = cb[j]; j1 = cb[j + 1];
                w = (x - lb[size_t(j0)]) / (lb[size_t(j1)] - lb[size_t(j0)]);
            }
            for (size_t q = 0; q < cell; ++q) {
                const double d0 = A_[idx(ti, j0, 0, 0, 0) + q] - A_[idx(0, j0, 0, 0, 0) + q];
                const double d1 = A_[idx(ti, j1, 0, 0, 0) + q] - A_[idx(0, j1, 0, 0, 0) + q];
                A_[idx(ti, b, 0, 0, 0) + q] = A_[idx(0, b, 0, 0, 0) + q] + d0 * (1 - w) + d1 * w;
            }
        }
    }
    for (int b = 0; b < nb; ++b) {
        if (H(2, b)) continue;
        for (int ti = 1; ti < NT; ++ti)
            for (size_t q = 0; q < cell; ++q) A_[idx(ti, b, 0, 0, 0) + q] = A_[idx(0, b, 0, 0, 0) + q];
    }
}

int HullDirectivity::sourceIndex(const std::string& n) const {
    for (size_t i = 0; i < names_.size(); ++i) if (names_[i] == n) return int(i);
    return -1;
}

std::array<double, 3> HullDirectivity::sourcePosition(int i, double turretDeg) const {
    auto p = pos0_[size_t(i)];
    if (!turns_[size_t(i)]) return p;
    const double a = turretDeg * PI / 180, c = std::cos(a), s = std::sin(a);
    const double dx = p[0] - axis_[0], dy = p[1] - axis_[1];
    return {axis_[0] + c * dx - s * dy, axis_[1] + s * dx + c * dy, p[2]};
}

void HullDirectivity::bandDb(int s, const std::array<double, 3>& L, double turretDeg, double* out) const {
    const double x = L[0] - centreX_, y = L[1], z = L[2];
    double az = std::atan2(y, x) * 180 / PI;
    az = std::fmod(az, 360.0); if (az < 0) az += 360.0;
    double el = std::atan2(z, std::hypot(x, y)) * 180 / PI;
    el = std::min(90.0, std::max(0.0, el));
    const double a0 = az / 10.0, fa = std::floor(a0);
    const int i0 = ((int(fa) % NAZ) + NAZ) % NAZ, i1 = (i0 + 1) % NAZ;
    const double wa = a0 - fa;
    int j = int(std::upper_bound(el_.begin(), el_.end(), el) - el_.begin()) - 1;
    j = std::min(std::max(j, 0), NEL - 2);
    const double we = (el - el_[size_t(j)]) / (el_[size_t(j) + 1] - el_[size_t(j)]);
    double t = std::fmod(turretDeg, 360.0); if (t < 0) t += 360.0;
    t /= 90.0;
    const double ft = std::floor(t);
    const int t0 = int(ft) % NT, t1 = (t0 + 1) % NT;
    const double wt = t - ft;
    for (int b = 0; b < int(bands_.size()); ++b) {
        double v = 0;
        for (int k = 0; k < 2; ++k) {
            const int ti = k ? t1 : t0;
            const double w = k ? wt : 1 - wt;
            const double g = (A_[idx(ti, b, s, i0, j)] * (1 - wa) + A_[idx(ti, b, s, i1, j)] * wa) * (1 - we)
                             + (A_[idx(ti, b, s, i0, j + 1)] * (1 - wa) + A_[idx(ti, b, s, i1, j + 1)] * wa) * we;
            v += w * g;
        }
        out[b] = v;
    }
}

void HullDirectivity::gainDb(const double* b, const double* f, int nf, double* out) const {
    const int nb = int(bands_.size());
    const double l20 = std::log(20.0), lb0 = std::log(bands_[0]);
    for (int i = 0; i < nf; ++i) {
        if (f[i] <= 20.0) { out[i] = 0.0; continue; }
        const double lf = std::log(f[i]);
        if (f[i] < bands_[0]) { out[i] = b[0] * (lf - l20) / (lb0 - l20); continue; }
        if (f[i] >= bands_[size_t(nb - 1)]) { out[i] = b[nb - 1]; continue; }
        int k = int(std::upper_bound(bands_.begin(), bands_.end(), f[i]) - bands_.begin()) - 1;
        k = std::min(std::max(k, 0), nb - 2);
        const double l0 = std::log(bands_[size_t(k)]), l1 = std::log(bands_[size_t(k) + 1]);
        const double w = (lf - l0) / (l1 - l0);
        out[i] = b[k] * (1 - w) + b[k + 1] * w;
    }
}

}  // namespace tanksnd
