// Real FFT of a power-of-two length n (radix-2 complex FFT of n/2 points plus
// the split step). Same sign and scaling as numpy.fft.rfft / irfft:
//   forward  X[k] = sum x[t] exp(-2 pi i k t / n),  k = 0 .. n/2
//   inverse  x[t] = (1/n) sum over the hermitian spectrum (imaginary parts of
//            X[0] and X[n/2] are ignored, as numpy does)
// Tables are built by the constructor; forward/inverse do not allocate.
#pragma once
#include <complex>
#include <vector>

namespace tanksnd {

class RealFft {
public:
    RealFft() = default;
    explicit RealFft(int n) { init(n); }
    void init(int n);
    int size() const { return n_; }
    void forward(const double* x, std::complex<double>* X) const;    // X: n/2 + 1
    void inverse(const std::complex<double>* X, double* x) const;    // x: n
private:
    void cfft(std::complex<double>* a, bool inv) const;              // n/2 points, in place
    int n_ = 0, h_ = 0;
    std::vector<int> rev_;
    std::vector<std::complex<double>> tw_, split_;
    mutable std::vector<std::complex<double>> buf_;
};

}  // namespace tanksnd
