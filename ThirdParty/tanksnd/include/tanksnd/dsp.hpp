// Filters used by every module. Design functions allocate and are meant for
// initialisation; process functions never allocate.
// Precision: coefficients and states are double (the resonators of lightly
// damped modes, eta down to 0.003 at 50 Hz, lose accuracy in float).
#pragma once
#include <array>
#include <cmath>
#include <complex>
#include <vector>

#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86_FP)
#include <xmmintrin.h>
#endif

namespace tanksnd {

// Sets flush-to-zero / denormals-are-zero for the current thread while in
// scope and restores the caller's mode on exit. Decaying resonator states
// otherwise reach the denormal range and cost 20-50x per operation (measured:
// drivetrain sound layer 30 % -> 21 % of real time). Every public process()
// call of the library opens one of these, so the host need not.
class ScopedNoDenormals {
public:
    ScopedNoDenormals() {
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86_FP)
        old_ = _mm_getcsr();
        _mm_setcsr(old_ | 0x8040u);               // FTZ (bit 15) | DAZ (bit 6)
#elif defined(__aarch64__)
        unsigned long long v; __asm__ __volatile__("mrs %0, fpcr" : "=r"(v));
        old_ = v; v |= (1ull << 24);              // FZ
        __asm__ __volatile__("msr fpcr, %0" : : "r"(v));
#endif
    }
    ~ScopedNoDenormals() {
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86_FP)
        _mm_setcsr(static_cast<unsigned>(old_));
#elif defined(__aarch64__)
        __asm__ __volatile__("msr fpcr, %0" : : "r"(old_));
#endif
    }
    ScopedNoDenormals(const ScopedNoDenormals&) = delete;
    ScopedNoDenormals& operator=(const ScopedNoDenormals&) = delete;
private:
    unsigned long long old_ = 0;
};


constexpr double FS = 48000.0;
constexpr int BLOCK = 256;
constexpr double PI = 3.14159265358979323846;
constexpr double RHO_C = 413.0;     // air, 20 C (track model)
constexpr double C_AIR = 343.0;

struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
    double z1 = 0, z2 = 0;          // transposed direct form II (as scipy sosfilt)
    inline double tick(double x) {
        double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
    void reset() { z1 = z2 = 0; }
};

// Cascade of up to 8 second-order sections.
struct Sos {
    std::array<Biquad, 8> s;
    int n = 0;
    inline double tick(double x) {
        for (int i = 0; i < n; ++i) x = s[i].tick(x);
        return x;
    }
    void reset() { for (int i = 0; i < n; ++i) s[i].reset(); }
};

enum class BType { Low, High, Band, Stop };
// Butterworth like scipy.signal.butter(order, f, btype, fs=FS, output="sos").
Sos butterSos(int order, double f1, double f2, BType type, double fs = FS);
inline Sos butterLow(int order, double fc, double fs = FS) { return butterSos(order, fc, 0, BType::Low, fs); }
inline Sos butterHigh(int order, double fc, double fs = FS) { return butterSos(order, fc, 0, BType::High, fs); }
inline Sos butterBand(int order, double lo, double hi, double fs = FS) { return butterSos(order, lo, hi, BType::Band, fs); }
// General direct-form IIR as a cascade (from zpk). Used for small custom filters.
Sos sosFromZpk(std::vector<std::complex<double>> z, std::vector<std::complex<double>> p, double k);

// y = (1-a) x + a y,  a = exp(-2 pi fc / fs)   (track core.lowpass1)
struct OnePoleLP {
    double a = 0, y = 0;
    void set(double fc, double fs = FS) { a = std::exp(-2 * PI * fc / fs); }
    inline double tick(double x) { y = (1 - a) * x + a * y; return y; }
};

// Mode bank: one 2-pole velocity resonator per mode (impulse invariance),
// out = scale * sum_i w_i * y_i , y_i driven by the same input force.
class ModalBank {
public:
    ModalBank() = default;
    // f, eta (one per mode or a single value), weight per mode (rad*gain), max_f.
    void init(const std::vector<double>& f, const std::vector<double>& eta,
              const std::vector<double>& weight, double scale, double maxF = 16000.0, double fs = FS);
    // Adds the response to out (n samples). Allocation free.
    void process(const double* x, double* out, int n);
    void reset();
    int modes() const { return nModes_; }
    double coefB1(int i) const { return b1_[i]; }
    double coefA1(int i) const { return a1_[i]; }
    double coefA2(int i) const { return a2_[i]; }
    double weight(int i) const { return w_[i]; }
    double freq(int i) const { return f_[i]; }

private:
    double b0_ = 1.0 / FS;
    int nModes_ = 0;
    std::vector<double> f_, b1_, a1_, a2_, w_, x1_, y1_, y2_;
};

// Mode bank driven at several points: the input of mode i is
// sum_j G[j][i] * F_j (G = mode shape at point j / modal mass).
// out += scale * sum_i w_i * y_i.  Inputs that are all zero in a block are skipped.
class ModalBankMulti {
public:
    static constexpr int MAX_IN = 16;
    void init(const std::vector<double>& f, const std::vector<double>& eta, const std::vector<double>& weight,
              const std::vector<std::vector<double>>& G, double scale, double fs = FS);
    // F[j]: n samples of input j (nullptr = zero). Allocation free.
    void process(const double* const* F, int nIn, double* out, int n);
    void reset();
    int modes() const { return nModes_; }
    int inputs() const { return nIn_; }
private:
    double b0_ = 1.0 / FS;
    int nModes_ = 0, nIn_ = 0;
    std::vector<double> b1_, a1_, a2_, w_, x1_, y1_, y2_;
    std::vector<double> g_;          // [input][padded mode]
};

}  // namespace tanksnd
