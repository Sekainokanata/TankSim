#include "tanksnd/fft.hpp"
#include <cmath>
#include <stdexcept>

namespace tanksnd {

void RealFft::init(int n) {
    if (n < 4 || (n & (n - 1))) throw std::runtime_error("RealFft: n must be a power of two >= 4");
    n_ = n; h_ = n / 2;
    rev_.resize(h_);
    int bits = 0; while ((1 << bits) < h_) ++bits;
    for (int i = 0; i < h_; ++i) {
        int r = 0;
        for (int b = 0; b < bits; ++b) if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        rev_[i] = r;
    }
    const double PI2 = 6.283185307179586476925286766559;
    tw_.resize(h_ / 2 > 0 ? h_ / 2 : 1);
    for (int i = 0; i < h_ / 2; ++i) tw_[i] = std::polar(1.0, -PI2 * i / h_);
    split_.resize(h_ + 1);
    for (int k = 0; k <= h_; ++k) split_[k] = std::polar(1.0, -PI2 * k / n_);
    buf_.assign(h_, {});
}

void RealFft::cfft(std::complex<double>* a, bool inv) const {
    for (int i = 0; i < h_; ++i) if (i < rev_[i]) std::swap(a[i], a[rev_[i]]);
    for (int len = 2; len <= h_; len <<= 1) {
        const int half = len / 2, step = h_ / len;
        for (int s = 0; s < h_; s += len)
            for (int j = 0; j < half; ++j) {
                std::complex<double> w = tw_[j * step];
                if (inv) w = std::conj(w);
                std::complex<double> u = a[s + j], v = a[s + j + half] * w;
                a[s + j] = u + v; a[s + j + half] = u - v;
            }
    }
}

void RealFft::forward(const double* x, std::complex<double>* X) const {
    auto* z = buf_.data();
    for (int i = 0; i < h_; ++i) z[i] = {x[2 * i], x[2 * i + 1]};
    cfft(z, false);
    for (int k = 0; k <= h_; ++k) {
        std::complex<double> a = z[k % h_], b = std::conj(z[(h_ - k) % h_]);
        std::complex<double> e = 0.5 * (a + b), o = std::complex<double>(0, -0.5) * (a - b);
        X[k] = e + split_[k] * o;
    }
}

void RealFft::inverse(const std::complex<double>* Xin, double* x) const {
    auto* z = buf_.data();
    for (int k = 0; k < h_; ++k) {
        std::complex<double> a = Xin[k], b = Xin[h_ - k];
        if (k == 0) { a = {a.real(), 0.0}; b = {b.real(), 0.0}; }     // numpy ignores imag of DC / Nyquist
        b = std::conj(b);
        std::complex<double> e = 0.5 * (a + b), o = 0.5 * (a - b) * std::conj(split_[k]);
        z[k] = e + std::complex<double>(0, 1) * o;
    }
    cfft(z, true);
    const double s = 1.0 / h_;
    for (int i = 0; i < h_; ++i) { x[2 * i] = z[i].real() * s; x[2 * i + 1] = z[i].imag() * s; }
}

}  // namespace tanksnd
