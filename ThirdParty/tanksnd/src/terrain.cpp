// Sound over uneven ground (propagation.hpp Section, PropagationPath::setTerrain; tank_propagation_sound/tprop/terrain.py).
//
// Two pictures of the same path, blended per frequency:
//  * open: the direct sound and one reflection on the plane that fits the ground where the reflection happens (image source).
//    Ground that leaves the plane blurs the reflection (its energy stays, its phase is lost).
//  * over a ridge: the way round the ridge (the taut string over the ground) takes 10 lg (3 + 40 delta / lambda) dB more than the
//    straight one, a round ridge more than an edge; before and behind the ridge the ground reflects once more each.
// The ridge counts as far as it stands out of the line from foot to foot by a Fresnel radius, and as far as it hides the
// listener. So over a level or evenly sloping ground only the open picture is left.
#include <algorithm>
#include <cmath>

#include "tanksnd/dsp.hpp"
#include "tanksnd/propagation.hpp"

namespace tanksnd {
namespace prop {
cplx reflectionQ(double f, double sinPsi, double R2, cplx beta, double c);

namespace {
constexpr double SOUND = 340.3;

template <class W> Section::Plane fit(const Section& s, W&& weight, double* rough = nullptr) {
    const double step = s.d / (Section::M - 1);
    double w = 0, x = 0, z = 0;
    for (int i = 0; i < Section::M; ++i) { const double q = weight(i * step); w += q; x += q * i * step; z += q * s.h[size_t(i)]; }
    x /= w; z /= w;
    double xx = 1e-9, xz = 0;
    for (int i = 0; i < Section::M; ++i) {
        const double q = weight(i * step) / w, u = i * step - x;
        xx += q * u * u; xz += q * u * (s.h[size_t(i)] - z);
    }
    const Section::Plane p{z - xz / xx * x, xz / xx};
    if (rough) {
        double e = 0;
        for (int i = 0; i < Section::M; ++i) { const double v = s.h[size_t(i)] - p.a - p.b * i * step; e += weight(i * step) / w * v * v; }
        *rough = std::sqrt(e);
    }
    return p;
}
}  // namespace

double Section::Plane::above(double x, double z) const { return (z - a - b * x) / std::sqrt(1 + b * b); }

void Section::analyse(double distance, double zs, double zl) {
    const double step = distance / (M - 1), foot = h[0];
    for (double& v : h) v -= foot;
    d = distance; S = zs; E = h[M - 1] + zl;
    R = std::hypot(d, E - S);
    const double straight = (E - S) / d;
    int from = 1, to = 1;
    double up = -1e9, back = -1e9;               // steepest look to the ground from either end
    prom = 0;
    for (int i = 1; i < M - 1; ++i) {
        const double x = i * step, a = (h[size_t(i)] - S) / x, b = (h[size_t(i)] - E) / (d - x);
        if (a > up) { up = a; from = i; }
        if (b >= back) { back = b; to = i; }
        prom = std::max(prom, h[size_t(i)] - h[M - 1] * i / (M - 1));
    }
    const double near = std::min(6.0, d / 2) / step;
    const int k = std::min(int(near), M - 2);
    local = (h[size_t(k)] + (near - k) * (h[size_t(k) + 1] - h[size_t(k)])) / (near * step);
    if (up > straight) {                         // hidden
        leave = up;
        ridgeX = std::clamp((E + back * d - S) / (up + back), step, d - step);
        ridgeZ = S + up * ridgeX;
        // the taut string from "from" to "to": upper hull
        std::array<int, M> hull;
        int n = 0;
        for (int i = from; i <= to; ++i) {
            while (n >= 2) {
                const int p = hull[size_t(n - 1)], q = hull[size_t(n - 2)];
                if ((p - q) * (h[size_t(i)] - h[size_t(q)]) - (h[size_t(p)] - h[size_t(q)]) * (i - q) < 0) break;
                --n;
            }
            hull[size_t(n++)] = i;
        }
        double way = std::hypot(from * step, h[size_t(from)] - S) + std::hypot(d - to * step, h[size_t(to)] - E);
        for (int i = 1; i < n; ++i) way += std::hypot((hull[size_t(i)] - hull[size_t(i - 1)]) * step, h[size_t(hull[size_t(i)])] - h[size_t(hull[size_t(i - 1)])]);
        delta = std::max(way - R, 0.0);
        arc = (to - from) * step;
        turn = std::max(std::atan(up) + std::atan(back), 1e-6);
    } else {
        leave = straight;
        delta = -1e9; arc = 0; turn = 1;
        for (int i = 1; i < M - 1; ++i) {
            const double x = i * step, v = R - std::hypot(x, h[size_t(i)] - S) - std::hypot(d - x, h[size_t(i)] - E);
            if (v > delta) { delta = v; ridgeX = x; ridgeZ = h[size_t(i)]; }
        }
    }
}

Section::Plane Section::open(double fitHz, double& rough) const {
    Plane p{0, h[M - 1] / d};
    const double l = SOUND / fitHz;
    for (int it = 0; it < 3; ++it) {
        const double a = std::max(p.above(0, S), 0.1), b = std::max(p.above(d, E), 0.1), x0 = d * a / (a + b);
        const double sine = (a + b) / std::hypot(d, a + b);
        const double half = std::min(std::sqrt(l * d / 4 + l * l / 16) / sine, 4 * d);
        const double last = d * (1 - 0.5 / (M - 1));
        p = fit(*this, [&](double x) {
            const double u = (x - x0) / half;
            return (std::exp(-u * u) + 1e-6) * (x <= 0 || x > last ? 0.5 : 1.0);
        }, &rough);
    }
    return p;
}

Section::Plane Section::side(bool listener) const {
    // the point next to the ridge counts by its share, so that nothing jumps when the ridge moves on
    const double step = d / (M - 1);
    return fit(*this, [&](double x) { return std::clamp((listener ? x - ridgeX : ridgeX - x) / step + 1, 0.0, 1.0) + 1e-9; });
}

double ridgeDb(double delta, double lambda) { return std::max(10 * std::log10(std::max(3 + 40 * delta / lambda, 1.0)), 0.0); }

double roundDb(const Section& s, double lambda) {
    if (s.arc <= 0) return 0;
    const double r = s.arc / s.turn, between = std::max(s.ridgeX * (s.d - s.ridgeX) / s.d, 1.0 / s.d), q = std::cbrt(PI * r / lambda);
    const double m = r / between / q, n = s.turn * between * q * q / r, mn = m * n, w = std::sqrt(m);
    const double t = mn <= 4 ? 7.2 * w - (2 - 12.5 * n) * m + 3.6 * m * w - 0.8 * m * m
                             : -6 - 20 * std::log10(mn) + 7.2 * w - (2 - 17 * n) * m + 3.6 * m * w - 0.8 * m * m;
    return std::max(t, 0.0);
}
}  // namespace prop

void PropagationPath::Land::towards(const Land& to, double share) {
    auto go = [share](auto& x, const auto& y) { for (size_t i = 0; i < x.size(); ++i) x[i] += share * (y[i] - x[i]); };
    go(own, to.own); go(over, to.over); go(ridge, to.ridge); go(open, to.open); go(near, to.near); go(far, to.far);
    tOpen += share * (to.tOpen - tOpen); tNear += share * (to.tNear - tNear); tFar += share * (to.tFar - tFar);
    most = *std::max_element(over.begin(), over.end());
    least = *std::min_element(over.begin(), over.end());
}

PropagationPath::Land PropagationPath::land(const double* D1, const double* D2) const {
    using namespace prop;
    const Section& s = section_;
    const double steady = P_->terrain.steady, loose = 1 - steady * steady;       // their energies add up
    Land o;
    // the plane under the open way: exact image of the source, whatever its slope
    double rough = 0;
    const Section::Plane g = s.open(P_->terrain.fitHz, rough);
    const double a = std::max(g.above(0, s.S), 0.02), b = std::max(g.above(s.d, s.E), 0.02), R2 = std::sqrt(s.R * s.R + 4 * a * b), sine = (a + b) / R2;
    o.tOpen = (R2 - s.R) / c_;
    // before and behind the ridge
    struct Side { double sine, way, more, last; } side[2];
    const double between = std::max(s.ridgeX * (s.d - s.ridgeX), 1e-3) / s.d;
    for (int q = 0; q < 2; ++q) {
        const Section::Plane p = s.side(q == 1);
        const double x0 = q ? s.d : 0, z0 = q ? s.E : s.S;
        const double low = std::max(p.above(x0, z0), 0.02), high = std::max(p.above(s.ridgeX, s.ridgeZ), 0.02);
        const double r = std::hypot(s.ridgeX - x0, s.ridgeZ - z0), r2 = std::sqrt(r * r + 4 * low * high);
        const double other = std::max(q ? p.above(0, s.S) : p.above(s.d, s.E), 0.0);
        side[q] = {(low + high) / r2, r2, r2 - r, r2 - r - (std::sqrt(s.R * s.R + 4 * low * other) - s.R)};
    }
    o.tNear = side[0].more / c_; o.tFar = side[1].more / c_;
    for (size_t i = 0; i < size_t(NFC); ++i) {
        const double f = fc_[i], lambda = c_ / f, k = 2 * PI / lambda;
        const double edge = ridgeDb(s.delta, lambda), rounded = P_->terrain.round * roundDb(s, lambda);
        const double hid = P_->terrain.clear * s.prom * s.prom / (lambda * between);
        o.over[i] = (1 - std::exp(-hid)) * std::min(edge / (10 * std::log10(3.0)), 1.0);
        o.ridge[i] = std::sqrt(std::pow(10.0, -std::min(edge + rounded, 40.0) / 10) + std::pow(10.0, -P_->maxDb / 10));
        o.own[i] = 1;
        if (!env_.reflection) continue;
        auto Q = [&](double sn, double way) { return rigid_ ? cplx(1.0) : std::conj(reflectionQ(f, sn, way, beta_[i], c_)); };
        const cplx q = Q(sine, R2) * (std::pow(10.0, -alpha_[i] * (R2 - s.R) / 20) * D2[i] / std::max(D1[i], 1e-6) * s.R / R2);
        const double clear = std::exp(-2 * std::pow(k * rough * sine, 2));
        o.open[i] = clear * q;
        o.own[i] = std::sqrt(1 + (1 - clear * clear) * std::norm(q));
        if (o.over[i] < 1e-4) continue;
        const double low = std::pow(10.0, -(ridgeDb(s.delta + side[0].last, lambda) - edge) / 20), far = std::pow(10.0, -(ridgeDb(s.delta + side[1].last, lambda) - edge) / 20);
        const cplx qn = Q(side[0].sine, side[0].way) * low, qf = Q(side[1].sine, side[1].way) * far;
        o.near[i] = steady * qn;
        o.far[i] = steady * qf;
        o.ridge[i] *= std::sqrt((1 + loose * std::norm(qn)) * (1 + loose * std::norm(qf)));
    }
    return o;
}

void PropagationPath::runLandFrame(long long k, const std::array<double, prop::NFC>& gs) {
    using namespace prop;
    const Frame& F = frames_[size_t(k & 15)];
    const Land& A = lands_[size_t((k >> 2) & 3)];
    const Land& B = lands_[size_t(((k >> 2) + 1) & 3)];
    const double w = double(k & 3) / 4;
    const bool open = std::min(A.least, B.least) < 0.999, over = std::max(A.most, B.most) > 1e-3;
    std::array<cplx, NFC> own, bounce, ridge, near, far;          // times the direct part
    for (size_t i = 0; i < size_t(NFC); ++i) {
        const cplx d = F.hd[i] * gs[i];
        const double s = A.over[i] + w * (B.over[i] - A.over[i]);
        own[i] = d * ((1 - s) * (A.own[i] + w * (B.own[i] - A.own[i])));
        bounce[i] = d * (1 - s) * (A.open[i] + w * (B.open[i] - A.open[i]));
        ridge[i] = d * (s * (A.ridge[i] + w * (B.ridge[i] - A.ridge[i])));
        near[i] = A.near[i] + w * (B.near[i] - A.near[i]);
        far[i] = A.far[i] + w * (B.far[i] - A.far[i]);
    }
    const double t[3] = {A.tOpen + w * (B.tOpen - A.tOpen), A.tNear + w * (B.tNear - A.tNear), A.tFar + w * (B.tFar - A.tFar)};
    cplx rot[3], ph[3] = {1.0, 1.0, 1.0};
    for (int q = 0; q < 3; ++q) rot[q] = std::polar(1.0, -2 * PI * (FS / NFFT) * t[q]);
    for (int b = 0; b < NBIN; ++b) {
        const size_t i = size_t(binI_[size_t(b)]);
        const double v = binW_[size_t(b)];
        auto at = [&](const std::array<cplx, NFC>& x) { return x[i] * (1 - v) + x[i + 1] * v; };
        cplx H = 0;
        if (open) H += at(own) + at(bounce) * ph[0];
        if (over) H += at(ridge) * (1.0 + at(near) * ph[1]) * (1.0 + at(far) * ph[2]);
        for (int q = 0; q < 3; ++q) ph[q] = (b & 63) == 63 ? std::polar(1.0, -2 * PI * ((b + 1) * FS / NFFT) * t[q]) : ph[q] * rot[q];
        spec_[size_t(b)] *= phase_.empty() ? H * lin_[size_t(b)] : H * lin_[size_t(b)] * phase_[size_t(b)];
    }
}

}  // namespace tanksnd
