#include "echo.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <stdexcept>

#include "tanksnd/fft.hpp"
#include "tanksnd/propagation.hpp"

namespace tanksnd {
namespace {
constexpr double NEAREST = 15;           // m: closer than this is the reflection on the ground that the direct path has
double centre(int band) { return 31.5 * std::pow(2.0, band); }
}

Echo::Bands Echo::bandsOf(const float* x, int n) {
    int size = 256;
    while (size < n) size *= 2;
    std::vector<double> in(size_t(size), 0.0);
    std::copy(x, x + n, in.begin());
    std::vector<std::complex<double>> X(size_t(size / 2 + 1));
    RealFft(size).forward(in.data(), X.data());
    Bands e{};
    for (int k = 1; k < size / 2; ++k) {
        const int b = int(std::floor(std::log2(k * FS / size / 31.5) + 0.5));
        if (b >= 0 && b < BANDS) e[size_t(b)] += 2 * std::norm(X[size_t(k)]) / size / FS;
    }
    return e;
}

void Echo::init(const Json& J, uint64_t seed) {
    const std::vector<double> f = J["bands_hz"].numArray(), r = J["returned"].numArray(), h = J["heights_dm"].numArray();
    nx_ = int(J["columns"].num());
    if (f.size() != size_t(BANDS) || f[0] != 31.5 || r.size() != size_t(BANDS)) throw std::runtime_error("surroundings.json: bands");
    if (nx_ < 2 || h.size() % size_t(nx_) || h.size() < size_t(2 * nx_)) throw std::runtime_error("surroundings.json: heights");
    ny_ = int(h.size()) / nx_;
    x0_ = J["x0"].num(); y0_ = J["y0"].num(); step_ = J["step_m"].num();
    for (double v : h) h_.push_back(float(v / 10));
    c_ = prop::soundSpeed(15);
    edge_[0] = NEAREST;
    for (size_t q = 1; q < edge_.size(); ++q) edge_[q] = edge_[q - 1] + std::max(8.0, 0.08 * edge_[q - 1]);
    for (int b = 0; b < BANDS; ++b) {
        returned_[size_t(b)] = r[size_t(b)];
        air_[size_t(b)] = prop::airAlphaDb(centre(b), 15, 70, 101.325) * std::log(10.0) / 10;
        const Sos band = butterBand(2, centre(b) / std::sqrt(2.0), centre(b) * std::sqrt(2.0));
        for (auto& s : filter_) s[size_t(b)] = band;
        Sos probe = band;
        double e = 0;
        for (int k = 0; k < int(FS); ++k) { const double y = probe.tick(k == 0); e += y * y; }
        norm_[size_t(b)] = 1 / std::sqrt(e);
    }
    ring_.assign(size_t(SECTORS * BANDS) * SLOTS, 0.f);
    rng_.reseed(seed);
}

void Echo::clear() {
    if (left_ > 0) std::fill(ring_.begin(), ring_.end(), 0.f);
    for (auto& s : filter_) for (auto& f : s) f.reset();
    for (auto& g : gain_) g.fill(0.0);
    left_ = 0;
}

double Echo::height(double x, double y) const {
    const double u = std::clamp((x - x0_) / step_, 0.0, nx_ - 1.001), v = std::clamp((y - y0_) / step_, 0.0, ny_ - 1.001);
    const int i = int(u), j = int(v);
    const float* p = &h_[size_t(j) * size_t(nx_) + size_t(i)];
    const double a = u - i, b = v - j;
    return (1 - b) * ((1 - a) * p[0] + a * p[1]) + b * ((1 - a) * p[nx_] + a * p[nx_ + 1]);
}

bool Echo::piece(const double src[3], double foot, int way, int ring, Piece& p) const {
    const double turn = 2 * PI * (way + 0.5) / WAYS, r = 0.5 * (edge_[size_t(ring)] + edge_[size_t(ring) + 1]);
    p.at[0] = src[0] + r * std::cos(turn); p.at[1] = src[1] + r * std::sin(turn);
    if (p.at[0] < x0_ || p.at[1] < y0_ || p.at[0] > x0_ + (nx_ - 1) * step_ || p.at[1] > y0_ + (ny_ - 1) * step_) return false;
    p.at[2] = height(p.at[0], p.at[1]) - foot;               // over the ground at the source, as src[2]
    const double e = step_ / 2, gx = (height(p.at[0] + e, p.at[1]) - height(p.at[0] - e, p.at[1])) / step_,
                 gy = (height(p.at[0], p.at[1] + e) - height(p.at[0], p.at[1] - e)) / step_, n = std::sqrt(1 + gx * gx + gy * gy);
    p.normal[0] = -gx / n; p.normal[1] = -gy / n; p.normal[2] = 1 / n;
    p.slope = (p.at[2] - src[2]) / r;
    p.r = std::hypot(r, p.at[2] - src[2]);
    for (int k = 0; k < 3; ++k) p.way[k] = (p.at[k] - src[k]) / p.r;
    p.facing = -(p.way[0] * p.normal[0] + p.way[1] * p.normal[1] + p.way[2] * p.normal[2]);
    p.area = 2 * PI / WAYS * r * (edge_[size_t(ring) + 1] - edge_[size_t(ring)]) * n;
    return true;
}

void Echo::answer(const Piece& p, int ring, double gain, const double src[3], double foot, const double listener[3], Answer& a) const {
    const double up = height(listener[0], listener[1]) - foot + listener[2];
    const double v[3] = {p.at[0] - listener[0], p.at[1] - listener[1], p.at[2] - up};
    const double r2 = std::max(std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]), 0.5 * NEAREST);
    const double facing = -(v[0] * p.normal[0] + v[1] * p.normal[1] + v[2] * p.normal[2]) / r2;
    if (facing <= 0) return;
    const double share = gain * p.area * p.facing * facing / (PI * p.r * p.r * r2 * r2);
    const double turn = std::atan2(v[1], v[0]) / (2 * PI) * SECTORS + SECTORS;
    const int s0 = int(turn) % SECTORS, s1 = (s0 + 1) % SECTORS;
    const double w = turn - std::floor(turn);
    for (size_t b = 0; b < size_t(BANDS); ++b) {
        const double e = share * returned_[b] * std::exp(-air_[b] * (p.r + r2));
        a.share[size_t(ring)][size_t(s0)][b] += float(e * (1 - w));
        a.share[size_t(ring)][size_t(s1)][b] += float(e * w);
    }
}

void Echo::add(const Answer& a, const Bands& energy, double delay) {
    int last = 0;
    for (int q = 0; q < Answer::RINGS; ++q) {
        const int from = int(std::floor((delay + 2 * edge_[size_t(q)] / c_ * FS) / BLOCK));
        const int to = std::min(std::max(from + 1, int(std::floor((delay + 2 * edge_[size_t(q) + 1] / c_ * FS) / BLOCK))), SLOTS - 1);
        if (to <= 0) continue;
        const double power = FS / BLOCK / (to - from);       // the ring's energy over its time
        for (int s = 0; s < SECTORS; ++s) for (int b = 0; b < BANDS; ++b) {
            const float e = float(a.share[size_t(q)][size_t(s)][size_t(b)] * energy[size_t(b)] * power);
            if (e > 0) for (int t = std::max(from, 0); t < to; ++t) slot(s, b, now_ + t) += e;
        }
        last = to;
    }
    left_ = std::max(left_, last + int(0.2 * FS / BLOCK));
}

void Echo::process(std::array<std::array<float, BLOCK>, SECTORS>& out) {
    for (size_t s = 0; s < size_t(SECTORS); ++s) {
        Bands to;
        for (size_t b = 0; b < size_t(BANDS); ++b) {
            float& e = slot(int(s), int(b), now_);
            to[b] = std::sqrt(double(e)) * norm_[b];
            e = 0;
        }
        for (int k = 0; k < BLOCK; ++k) {
            const double x = rng_.normal(), u = (k + 1.0) / BLOCK;
            double y = 0;
            for (size_t b = 0; b < size_t(BANDS); ++b) y += filter_[s][b].tick(x) * (gain_[s][b] + u * (to[b] - gain_[s][b]));
            out[s][size_t(k)] = float(y);
        }
        gain_[s] = to;
    }
    ++now_;
    if (--left_ == 0) clear();
}

}  // namespace tanksnd
