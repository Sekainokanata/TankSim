#include "tanksnd/dsp.hpp"
#include <algorithm>
#include <stdexcept>


namespace {
// Minimal two-lane double vector (SSE2 / NEON / scalar). Plain mul and add,
// no fused multiply-add, so results equal the scalar code bit for bit.
#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
}  // namespace
#include <emmintrin.h>
namespace {
struct V2 {
    __m128d v;
    static V2 set1(double x) { return {_mm_set1_pd(x)}; }
    static V2 zero() { return {_mm_setzero_pd()}; }
    static V2 load(const double* p) { return {_mm_loadu_pd(p)}; }
    void store(double* p) const { _mm_storeu_pd(p, v); }
    double lo() const { return _mm_cvtsd_f64(v); }
    double hi() const { return _mm_cvtsd_f64(_mm_unpackhi_pd(v, v)); }
};
inline V2 operator+(V2 a, V2 b) { return {_mm_add_pd(a.v, b.v)}; }
inline V2 operator-(V2 a, V2 b) { return {_mm_sub_pd(a.v, b.v)}; }
inline V2 operator*(V2 a, V2 b) { return {_mm_mul_pd(a.v, b.v)}; }
#elif defined(__aarch64__) || defined(_M_ARM64)
}  // namespace
#include <arm_neon.h>
namespace {
struct V2 {
    float64x2_t v;
    static V2 set1(double x) { return {vdupq_n_f64(x)}; }
    static V2 zero() { return {vdupq_n_f64(0.0)}; }
    static V2 load(const double* p) { return {vld1q_f64(p)}; }
    void store(double* p) const { vst1q_f64(p, v); }
    double lo() const { return vgetq_lane_f64(v, 0); }
    double hi() const { return vgetq_lane_f64(v, 1); }
};
inline V2 operator+(V2 a, V2 b) { return {vaddq_f64(a.v, b.v)}; }
inline V2 operator-(V2 a, V2 b) { return {vsubq_f64(a.v, b.v)}; }
inline V2 operator*(V2 a, V2 b) { return {vmulq_f64(a.v, b.v)}; }
#else
struct V2 {
    double a, b;
    static V2 set1(double x) { return {x, x}; }
    static V2 zero() { return {0.0, 0.0}; }
    static V2 load(const double* p) { return {p[0], p[1]}; }
    void store(double* p) const { p[0] = a; p[1] = b; }
    double lo() const { return a; }
    double hi() const { return b; }
};
inline V2 operator+(V2 x, V2 y) { return {x.a + y.a, x.b + y.b}; }
inline V2 operator-(V2 x, V2 y) { return {x.a - y.a, x.b - y.b}; }
inline V2 operator*(V2 x, V2 y) { return {x.a * y.a, x.b * y.b}; }
#endif
}  // namespace

namespace tanksnd {

using cd = std::complex<double>;

Sos sosFromZpk(std::vector<cd> z, std::vector<cd> p, double k) {
    // pair poles into conjugate pairs (or real pairs), zeros likewise, in order.
    auto pairUp = [](std::vector<cd> v) {
        std::vector<cd> cplx, real;
        for (auto& x : v) (std::abs(x.imag()) > 1e-12 * std::max(1.0, std::abs(x)) ? cplx : real).push_back(x);
        std::vector<cd> out;
        std::vector<bool> used(cplx.size(), false);
        for (size_t i = 0; i < cplx.size(); ++i) {
            if (used[i] || cplx[i].imag() < 0) continue;
            used[i] = true;
            out.push_back(cplx[i]);
            out.push_back(std::conj(cplx[i]));
            for (size_t j = 0; j < cplx.size(); ++j)
                if (!used[j] && cplx[j].imag() < 0 && std::abs(cplx[j] - std::conj(cplx[i])) < 1e-9 * (1 + std::abs(cplx[i]))) { used[j] = true; break; }
        }
        std::sort(real.begin(), real.end(), [](const cd& a, const cd& b) { return a.real() < b.real(); });
        for (auto& r : real) out.push_back(r);
        return out;
    };
    p = pairUp(p);
    z = pairUp(z);
    size_t ns = (std::max(p.size(), z.size()) + 1) / 2;
    if (ns > 8) throw std::runtime_error("sosFromZpk: too many sections");
    while (p.size() < 2 * ns) p.push_back(0.0);
    while (z.size() < 2 * ns) z.push_back(0.0);
    Sos s;
    s.n = int(ns);
    for (size_t i = 0; i < ns; ++i) {
        cd z0 = z[2 * i], z1 = z[2 * i + 1], p0 = p[2 * i], p1 = p[2 * i + 1];
        Biquad& q = s.s[i];
        double g = (i == 0) ? k : 1.0;
        q.b0 = g;
        q.b1 = g * (-(z0 + z1)).real();
        q.b2 = g * (z0 * z1).real();
        q.a1 = (-(p0 + p1)).real();
        q.a2 = (p0 * p1).real();
    }
    // sections with both "poles" 0 and zeros 0 are fine (pass-through)
    return s;
}

Sos butterSos(int N, double f1, double f2, BType type, double fs) {
    std::vector<cd> p;
    for (int m = -N + 1; m < N; m += 2) p.push_back(-std::exp(cd(0, PI * m / (2.0 * N))));
    std::vector<cd> z;
    double k = 1.0;
    const double fs2 = 2 * fs;
    auto warp = [&](double f) { return fs2 * std::tan(PI * f / fs); };
    if (type == BType::Low) {
        double wo = warp(f1);
        for (auto& x : p) x *= wo;
        k *= std::pow(wo, N);
    } else if (type == BType::High) {
        double wo = warp(f1);
        cd prod = 1;
        for (auto& x : p) prod *= -x;
        for (auto& x : p) x = wo / x;
        z.assign(N, 0.0);
        k *= (1.0 / prod).real();
    } else {
        double w1 = warp(f1), w2 = warp(f2);
        double bw = w2 - w1, wo = std::sqrt(w1 * w2);
        std::vector<cd> pb;
        for (auto& x : p) {
            cd pl = x * bw / 2.0;
            if (type == BType::Band) {
                pb.push_back(pl + std::sqrt(pl * pl - wo * wo));
                pb.push_back(pl - std::sqrt(pl * pl - wo * wo));
            } else {
                cd ph = (bw / 2.0) / x;
                pb.push_back(ph + std::sqrt(ph * ph - wo * wo));
                pb.push_back(ph - std::sqrt(ph * ph - wo * wo));
            }
        }
        if (type == BType::Band) {
            z.assign(N, 0.0);
            k *= std::pow(bw, N);
        } else {
            cd prod = 1;
            for (auto& x : p) prod *= -x;
            k *= (1.0 / prod).real();
            for (int i = 0; i < N; ++i) { z.push_back(cd(0, wo)); z.push_back(cd(0, -wo)); }
        }
        p = pb;
    }
    // bilinear
    cd num = 1, den = 1;
    for (auto& x : z) num *= (fs2 - x);
    for (auto& x : p) den *= (fs2 - x);
    std::vector<cd> zd, pd;
    for (auto& x : z) zd.push_back((fs2 + x) / (fs2 - x));
    for (auto& x : p) pd.push_back((fs2 + x) / (fs2 - x));
    while (zd.size() < pd.size()) zd.push_back(-1.0);
    k *= (num / den).real();
    return sosFromZpk(zd, pd, k);
}

void ModalBank::init(const std::vector<double>& f, const std::vector<double>& eta,
                     const std::vector<double>& weight, double scale, double maxF, double fs) {
    f_.clear(); b1_.clear(); a1_.clear(); a2_.clear(); w_.clear();
    const double T = 1.0 / fs;
    b0_ = T;
    for (size_t i = 0; i < f.size(); ++i) {
        if (!(f[i] > 0 && f[i] < maxF)) continue;
        double wgt = weight[i] * scale;
        if (wgt == 0.0) continue;
        double et = eta.size() == 1 ? eta[0] : eta[i];
        double w = 2 * PI * f[i];
        double s = et * w / 2;
        double wd = std::sqrt(std::max(w * w - s * s, 1.0));
        double e = std::exp(-s * T);
        f_.push_back(f[i]);
        b1_.push_back(-T * e * (std::cos(wd * T) + s / wd * std::sin(wd * T)));
        a1_.push_back(-2 * e * std::cos(wd * T));
        a2_.push_back(e * e);
        w_.push_back(wgt);
    }
    nModes_ = int(f_.size());
    while (b1_.size() % 8) { b1_.push_back(0); a1_.push_back(0); a2_.push_back(0); w_.push_back(0); }   // padding
    x1_.assign(b1_.size(), 0.0);
    y1_.assign(b1_.size(), 0.0);
    y2_.assign(b1_.size(), 0.0);
}

void ModalBank::reset() {
    std::fill(x1_.begin(), x1_.end(), 0.0);
    std::fill(y1_.begin(), y1_.end(), 0.0);
    std::fill(y2_.begin(), y2_.end(), 0.0);
}

void ModalBank::process(const double* x, double* out, int n) {
    const size_t m = b1_.size();
    const double b0 = b0_;
    // Skip the whole bank while it is silent (no input and the ringing has
    // decayed below 1e-12 Pa at 1 m, i.e. about -270 dB re 20 uPa).
    bool inputZero = true;
    for (int j = 0; j < n; ++j) if (x[j] != 0.0) { inputZero = false; break; }
    if (inputZero) {
        double e = 0;
        for (size_t i = 0; i < m; ++i) e = std::max(e, std::fabs(w_[i]) * (std::fabs(y1_[i]) + std::fabs(y2_[i])) + (x1_[i] != 0.0 ? 1.0 : 0.0));
        if (e < 1e-12) { if (e > 0) reset(); return; }
    }
    // Groups of G modes run side by side: independent recursions keep the
    // pipeline full and vectorise across modes (SSE2/AVX/NEON).
    constexpr size_t G = 8;
    const size_t mp = b1_.size();          // padded to a multiple of G in init()
    for (size_t g0 = 0; g0 < mp; g0 += G) {
        double X1[G], Y1[G], Y2[G], B1[G], A1[G], A2[G], W[G];
        for (size_t k = 0; k < G; ++k) {
            X1[k] = x1_[g0 + k]; Y1[k] = y1_[g0 + k]; Y2[k] = y2_[g0 + k];
            B1[k] = b1_[g0 + k]; A1[k] = a1_[g0 + k]; A2[k] = a2_[g0 + k]; W[k] = w_[g0 + k];
        }
        for (int j = 0; j < n; ++j) {
            const double xj = x[j];
            double P[G];
            for (size_t k = 0; k < G; ++k) {
                double y = b0 * xj + B1[k] * X1[k] - A1[k] * Y1[k] - A2[k] * Y2[k];
                X1[k] = xj; Y2[k] = Y1[k]; Y1[k] = y;
                P[k] = W[k] * y;
            }
            out[j] += ((P[0] + P[4]) + (P[1] + P[5])) + ((P[2] + P[6]) + (P[3] + P[7]));
        }
        for (size_t k = 0; k < G; ++k) { x1_[g0 + k] = X1[k]; y1_[g0 + k] = Y1[k]; y2_[g0 + k] = Y2[k]; }
    }
}

void ModalBankMulti::init(const std::vector<double>& f, const std::vector<double>& eta, const std::vector<double>& weight,
                          const std::vector<std::vector<double>>& G, double scale, double fs) {
    const double T = 1.0 / fs;
    b0_ = T;
    nIn_ = int(G.size());
    std::vector<size_t> keep;
    b1_.clear(); a1_.clear(); a2_.clear(); w_.clear();
    for (size_t i = 0; i < f.size(); ++i) {
        double wgt = weight[i] * scale;
        if (wgt == 0.0) continue;                 // modal._bank skips rad == 0
        double et = eta.size() == 1 ? eta[0] : eta[i];
        double w = 2 * PI * f[i], s = et * w / 2;
        double wd = std::sqrt(std::max(w * w - s * s, 1.0));
        double e = std::exp(-s * T);
        b1_.push_back(-T * e * (std::cos(wd * T) + s / wd * std::sin(wd * T)));
        a1_.push_back(-2 * e * std::cos(wd * T));
        a2_.push_back(e * e);
        w_.push_back(wgt);
        keep.push_back(i);
    }
    nModes_ = int(keep.size());
    while (b1_.size() % 8) { b1_.push_back(0); a1_.push_back(0); a2_.push_back(0); w_.push_back(0); }
    const size_t mp = b1_.size();
    g_.assign(size_t(nIn_) * mp, 0.0);
    for (int j = 0; j < nIn_; ++j)
        for (size_t q = 0; q < keep.size(); ++q) g_[size_t(j) * mp + q] = G[size_t(j)][keep[q]];
    x1_.assign(mp, 0.0); y1_.assign(mp, 0.0); y2_.assign(mp, 0.0);
}

void ModalBankMulti::reset() {
    std::fill(x1_.begin(), x1_.end(), 0.0);
    std::fill(y1_.begin(), y1_.end(), 0.0);
    std::fill(y2_.begin(), y2_.end(), 0.0);
}

void ModalBankMulti::process(const double* const* F, int nIn, double* out, int n) {
    const size_t mp = b1_.size();
    int act[MAX_IN]; int na = 0;
    for (int j = 0; j < nIn && j < nIn_ && j < MAX_IN; ++j) {
        if (!F[j]) continue;
        // Inputs below 1e-12 (force units) for the whole block are skipped:
        // decaying event tails otherwise keep every input "active" forever.
        bool nz = false;
        for (int t = 0; t < n; ++t) if (std::fabs(F[j][t]) > 1e-12) { nz = true; break; }
        if (nz) act[na++] = j;
    }
    if (na == 0) {
        double e = 0;
        for (size_t i = 0; i < mp; ++i) e = std::max(e, std::fabs(w_[i]) * (std::fabs(y1_[i]) + std::fabs(y2_[i])) + (x1_[i] != 0.0 ? 1.0 : 0.0));
        if (e < 1e-12) { if (e > 0) reset(); return; }
    }
    constexpr size_t G = 8;                       // 4 two-lane vectors
    const V2 b0 = V2::set1(b0_);
    for (size_t g0 = 0; g0 < mp; g0 += G) {
        V2 X1[4], Y1[4], Y2[4], B1[4], A1[4], A2[4], W[4];
        for (int q = 0; q < 4; ++q) {
            const size_t o = g0 + 2 * size_t(q);
            X1[q] = V2::load(&x1_[o]); Y1[q] = V2::load(&y1_[o]); Y2[q] = V2::load(&y2_[o]);
            B1[q] = V2::load(&b1_[o]); A1[q] = V2::load(&a1_[o]); A2[q] = V2::load(&a2_[o]);
            W[q] = V2::load(&w_[o]);
        }
        const double* gp[MAX_IN];
        for (int a = 0; a < na; ++a) gp[a] = &g_[size_t(act[a]) * mp + g0];
        for (int t = 0; t < n; ++t) {
            V2 X[4] = {V2::zero(), V2::zero(), V2::zero(), V2::zero()};
            for (int a = 0; a < na; ++a) {
                const V2 f = V2::set1(F[act[a]][t]);
                const double* gj = gp[a];
                for (int q = 0; q < 4; ++q) X[q] = X[q] + V2::load(gj + 2 * q) * f;
            }
            V2 P[4];
            for (int q = 0; q < 4; ++q) {
                const V2 y = ((b0 * X[q] + B1[q] * X1[q]) - A1[q] * Y1[q]) - A2[q] * Y2[q];
                X1[q] = X[q]; Y2[q] = Y1[q]; Y1[q] = y;
                P[q] = W[q] * y;
            }
            // same summation order as the scalar version: ((P0+P4)+(P1+P5))+((P2+P6)+(P3+P7))
            // with P0..7 = lanes (q0.lo q0.hi q1.lo q1.hi q2.lo q2.hi q3.lo q3.hi)
            const V2 s02 = P[0] + P[2];               // (P0+P4, P1+P5)
            const V2 s13 = P[1] + P[3];               // (P2+P6, P3+P7)
            out[t] += (s02.lo() + s02.hi()) + (s13.lo() + s13.hi());
        }
        for (int q = 0; q < 4; ++q) {
            const size_t o = g0 + 2 * size_t(q);
            X1[q].store(&x1_[o]); Y1[q].store(&y1_[o]); Y2[q].store(&y2_[o]);
        }
    }
}

}  // namespace tanksnd
