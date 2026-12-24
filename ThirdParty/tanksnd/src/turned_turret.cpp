#include "tanksnd/turned_turret.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <fstream>
#include <stdexcept>

#include "tanksnd/json.hpp"

namespace tanksnd {

void TurnedTurretData::load(const std::string& dir) {
    const Json J = Json::load(dir + "/turned_turret.json");
    crew = J["crew"].str();
    angles = int(J["angles"].num());
    rate = J["rate"].num(); latency = J["latency_s"].num(); c = J["c"].num();
    f = J["f"].numArray();
    for (size_t e = 0; e < 2; ++e) ear[e] = J["ear"][e].numArray();
    highPass = J["high_pass"].numArray();
    states.clear(); tracks.clear();
    for (auto& kv : J["states"].items()) states.push_back({kv.first, kv.second["f0"].num(), kv.second["zeta"].numArray()});
    for (size_t i = 0; i < J["tracks"].size(); ++i) {
        const Json& T = J["tracks"][i];
        Track t;
        t.scale = float(T["scale"].num());
        for (size_t k = 0; k < T["sources"].size(); ++k) t.sources.push_back(T["sources"][k].str());
        for (size_t k = 0; k < T["r"].size(); ++k) t.r.push_back({T["r"][k][0].num(), T["r"][k][1].num()});
        if (int(t.r.size()) != angles) throw std::runtime_error("turned_turret.json: angles");
        tracks.push_back(t);
    }
    const size_t n = f.size();
    bool ok = angles > 0 && n > 0 && ear[0].size() == n && ear[1].size() == n && !states.empty() && highPass.size() % 2 == 1 &&
              rate * TurnedTurret::DOWN == FS;
    for (const State& s : states) ok = ok && s.zeta.size() == n;
    if (!ok) throw std::runtime_error("turned_turret.json");
    shape.resize(tracks.size() * size_t(angles) * n);
    std::ifstream in(dir + "/turned_turret.i16", std::ios::binary);
    in.read(reinterpret_cast<char*>(shape.data()), std::streamsize(shape.size() * 2));
    if (size_t(in.gcount()) != shape.size() * 2) throw std::runtime_error("turned_turret.i16 is missing or short (Git LFS?)");
    modes = int(n);
}

void TurnedTurret::init(const TurnedTurretData& d, std::vector<int> trackOf) {
    d_ = &d;
    trackOf_ = std::move(trackOf);
    const size_t n = size_t(d.modes);
    src_.assign(d.tracks.size(), Source());
    for (Source& s : src_) { s.ring.assign(RING, 0.f); s.shape.assign(n, 0.f); }
    for (auto* v : {&re_, &im_, &turnRe_, &turnIm_, &outRe_[0], &outRe_[1], &outIm_[0], &outIm_[1]}) v->assign(n, 0.f);
    drive_.assign(n * LOW, 0.f);
    for (auto& v : up_) v.assign(BLOCK + TAPS - 1, 0.f);
    for (auto& v : dry_) v.assign(BLOCK + d.highPass.size() - 1, 0.f);
    high_.assign(d.highPass.begin(), d.highPass.end());
    // windowed sinc between the 650 Hz of the modes and what 3 kHz folds onto them, sum 1
    double sum = 0;
    std::array<double, TAPS> w{};
    for (int k = 0; k < TAPS; ++k) {
        const double t = k - (TAPS - 1) / 2, x = 2 * 1500.0 / FS * t;
        w[size_t(k)] = (t == 0 ? 1 : std::sin(PI * x) / (PI * x)) * (0.54 + 0.46 * std::cos(2 * PI * t / (TAPS - 1)));
        sum += w[size_t(k)];
    }
    for (int k = 0; k < TAPS; ++k) filter_[size_t(k)] = float(w[size_t(k)] / sum);
    state_ = -1;
    setState(d.states[0].name);
    reset();
}

void TurnedTurret::reset() {
    for (Source& s : src_) { std::fill(s.ring.begin(), s.ring.end(), 0.f); s.quiet = 1 << 20; s.got = false; }
    std::fill(re_.begin(), re_.end(), 0.f);
    std::fill(im_.begin(), im_.end(), 0.f);
    for (auto& v : up_) std::fill(v.begin(), v.end(), 0.f);
    for (auto& v : dry_) std::fill(v.begin(), v.end(), 0.f);
    at_ = 0; rest_ = 1 << 20;
    turnTo(want_);
}

void TurnedTurret::setState(const std::string& name) {
    int s = state_;
    for (size_t i = 0; i < d_->states.size(); ++i) if (d_->states[i].name == name) s = int(i);
    if (s == state_ || s < 0) return;
    state_ = s;
    // each mode is e^(-zeta w t) sin(wd t) / wd: turned on by one step per sample, and from the start by the latency
    const TurnedTurretData::State& S = d_->states[size_t(s)];
    for (size_t k = 0; k < re_.size(); ++k) {
        const double w = 2 * PI * (k ? d_->f[k] : S.f0), z = S.zeta[k];
        const std::complex<double> p(-z * w, w * std::sqrt(std::max(1 - z * z, 1e-6)));
        const std::complex<double> step = std::exp(p / d_->rate), start = std::exp(p * d_->latency) / p.imag();
        turnRe_[k] = float(step.real()); turnIm_[k] = float(step.imag());
        for (size_t e = 0; e < 2; ++e) { outRe_[e][k] = float(start.imag() * d_->ear[e][k]); outIm_[e][k] = float(start.real() * d_->ear[e][k]); }
    }
}

void TurnedTurret::setAngle(double azimuth) {
    const double n = d_->angles, s = std::fmod(azimuth / (2 * PI) * n, n);
    want_ = s < 0 ? s + n : s;
    if (want_ < 1e-3 || want_ > n - 1e-3) want_ = 0;
}

void TurnedTurret::turnTo(double steps) {
    steps_ = steps;
    const int a = std::min(int(steps), d_->angles - 1), b = (a + 1) % d_->angles;
    const float u = float(steps - a);
    const size_t n = size_t(d_->modes);
    for (size_t i = 0; i < src_.size(); ++i) {
        const TurnedTurretData::Track& T = d_->tracks[i];
        const int16_t *s0 = &d_->shape[i * size_t(d_->angles) * n], *sa = s0 + size_t(a) * n, *sb = s0 + size_t(b) * n;
        for (size_t k = 0; k < n; ++k) src_[i].shape[k] = T.scale * (float(sa[k]) + u * float(sb[k] - sa[k]) - float(s0[k]));
        for (size_t e = 0; e < 2; ++e) src_[i].r[e] = T.r[size_t(a)][e] + double(u) * (T.r[size_t(b)][e] - T.r[size_t(a)][e]);
    }
}

void TurnedTurret::add(int rep, const float* x, float gain) {
    const int t = rep >= 0 && rep < int(trackOf_.size()) ? trackOf_[size_t(rep)] : -1;
    if (t < 0) return;
    Source& s = src_[size_t(t)];
    float* to = &s.ring[at_];
    if (!s.got) std::fill(to, to + BLOCK, 0.f);
    s.got = true;
    for (int k = 0; k < BLOCK; ++k) to[k] += gain * x[k];
}

// sample k of this block, delay samples ago (>= 2), between four of them
float TurnedTurret::tap(const std::vector<float>& ring, int k, double delay) const {
    const double t = double(at_) + k + RING - delay;
    const size_t i = size_t(t);
    const float u = float(t - double(i));
    const float a = ring[(i - 1) % RING], b = ring[i % RING], c = ring[(i + 1) % RING], d = ring[(i + 2) % RING];
    return b + 0.5f * u * (c - a + u * (2 * a - 5 * b + 4 * c - d + u * (3 * (b - c) + d - a)));
}

void TurnedTurret::render(float* left, float* right) {
    float* out[2] = {left, right};
    for (Source& s : src_) {
        if (!s.got) std::fill(&s.ring[at_], &s.ring[at_] + BLOCK, 0.f);
        s.quiet = s.got ? 0 : std::min(s.quiet + 1, 1 << 20);
        s.got = false;
    }
    const bool turned = want_ != 0 || steps_ != 0;
    bool any = false;
    for (const Source& s : src_) any = any || (turned && s.quiet < 4);
    rest_ = any ? 0 : std::min(rest_ + 1, 1 << 20);
    if (rest_ > 300) {                                   // the modes have died away
        if (want_ != steps_) turnTo(want_);
        at_ = (at_ + BLOCK) % RING;
        return;
    }
    const size_t n = size_t(d_->modes), tail = high_.size() - 1;
    // ---- direct
    std::array<float, BLOCK> direct[2];
    direct[0].fill(0.f); direct[1].fill(0.f);
    const double steps = want_, half = double(tail) / 2;
    if (any) {
        const int a = std::min(int(steps), d_->angles - 1), b = (a + 1) % d_->angles;
        const double u = steps - a;
        for (size_t i = 0; i < src_.size(); ++i) {
            const Source& s = src_[i];
            if (s.quiet >= 4) continue;
            for (size_t e = 0; e < 2; ++e) {
                const auto& r = d_->tracks[i].r;
                const double r0 = r[0][e], ra = s.r[e], rb = r[size_t(a)][e] + u * (r[size_t(b)][e] - r[size_t(a)][e]);
                for (int k = 0; k < BLOCK; ++k) {
                    const double now = ra + (rb - ra) * (k + 1) / BLOCK;
                    auto late = [&](double m) { return std::max(m / d_->c * FS - half, 2.0); };
                    direct[e][size_t(k)] += tap(s.ring, k, late(now)) / float(now) - tap(s.ring, k, late(r0)) / float(r0);
                }
            }
        }
    }
    for (size_t e = 0; e < 2; ++e) {
        float* h = dry_[e].data();
        std::copy(h + BLOCK, h + BLOCK + tail, h);
        std::copy(direct[e].begin(), direct[e].end(), h + tail);
        for (int k = 0; k < BLOCK; ++k) {                // the high pass is symmetric
            float y = 0;
            for (size_t q = 0; q <= tail; ++q) y += high_[q] * h[size_t(k) + q];
            out[e][k] += y;
        }
    }
    // ---- modes
    if (steps != steps_) turnTo(steps);
    std::fill(drive_.begin(), drive_.end(), 0.f);
    if (any) for (const Source& s : src_) {
        if (s.quiet >= 4) continue;
        for (int m = 0; m < LOW; ++m) {
            float x = 0;
            for (int q = 0; q < TAPS; ++q) x += filter_[size_t(q)] * s.ring[(at_ + size_t(m * DOWN) + RING - size_t(q)) % RING];
            float* g = &drive_[size_t(m) * n];
            for (size_t k = 0; k < n; ++k) g[k] += x * s.shape[k];
        }
    }
    for (auto& v : up_) { std::copy(v.begin() + BLOCK, v.end(), v.begin()); std::fill(v.begin() + TAPS - 1, v.end(), 0.f); }
    for (int m = 0; m < LOW; ++m) {
        const float* g = &drive_[size_t(m) * n];
        float y[2] = {};
        for (size_t k = 0; k < n; ++k) {
            const float re = re_[k] * turnRe_[k] - im_[k] * turnIm_[k] + g[k], im = re_[k] * turnIm_[k] + im_[k] * turnRe_[k];
            re_[k] = re; im_[k] = im;
            y[0] += re * outRe_[0][k] + im * outIm_[0][k];
            y[1] += re * outRe_[1][k] + im * outIm_[1][k];
        }
        for (size_t e = 0; e < 2; ++e) for (int q = 0; q < TAPS; ++q) up_[e][size_t(m * DOWN + q)] += y[e] * DOWN * filter_[size_t(q)];
    }
    for (size_t e = 0; e < 2; ++e) for (int k = 0; k < BLOCK; ++k) out[e][k] += up_[e][size_t(k)];
    at_ = (at_ + BLOCK) % RING;
}

}  // namespace tanksnd
