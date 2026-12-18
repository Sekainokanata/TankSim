// Contact force pulses (precomputed at init), pulse banks on a speed grid,
// and the overlap-add ring buffer used to place events at fractional times.
#pragma once
#include <vector>
#include "tanksnd/dsp.hpp"

namespace tanksnd {

// scipy.signal.resample_poly(x, 1, down) (Kaiser 5.0, half length 10*down).
std::vector<double> resampleDown(const std::vector<double>& x, int down);

// Hunt-Crossley pulse (track core.hc_pulse).
std::vector<double> hcPulse(double m, double k, double n, double e, double vIn,
                            double fs = FS, int over = 16, double tMax = 0.08);
// Wheel over a joint dip (track core.dip_pulse).
std::vector<double> dipPulse(double v, double m, double ks, double kt, double zetaT,
                             double depth, double length, double fs = FS, int over = 8);

extern const std::vector<double> SPEED_GRID;   // 12 speeds, m/s

struct PulseBank {
    std::vector<double> grid;
    std::vector<std::vector<double>> pulses;
    std::vector<double> peak;                  // max of each pulse
    template <class F> void build(const std::vector<double>& g, F fn) {
        grid = g; pulses.clear(); peak.clear();
        for (double v : g) {
            pulses.push_back(fn(v));
            double pk = -1e300;
            for (double x : pulses.back()) pk = x > pk ? x : pk;
            peak.push_back(pulses.back().empty() ? 0.0 : pk);
        }
    }
    int pickIndex(double v) const {
        int best = 0; double bd = 1e300;
        for (int i = 0; i < int(grid.size()); ++i) {
            double d = std::fabs(grid[i] - v);
            if (d < bd) { bd = d; best = i; }   // first minimum, as numpy argmin
        }
        return best;
    }
    const std::vector<double>& pick(double v) const { return pulses[pickIndex(v)]; }
    size_t maxLen() const { size_t m = 0; for (auto& p : pulses) m = p.size() > m ? p.size() : m; return m; }
};

// Ring buffer that accumulates future samples. t is relative to the next
// sample to be read (t = 0: first sample of the next read()).
class OverlapAdd {
public:
    void init(size_t minLen) {
        size_t n = 1; while (n < minLen) n <<= 1;
        buf_.assign(n, 0.0); mask_ = n - 1; pos_ = 0;
    }
    size_t capacity() const { return buf_.size(); }
    // Linear interpolation of the start time (track core.place).
    inline void add(const double* p, size_t len, double t, double gain) {
        if (t < 0) t = 0;
        size_t i = size_t(t);
        double fr = t - double(i);
        if (i + len + 1 >= buf_.size()) len = (buf_.size() > i + 2) ? buf_.size() - i - 2 : 0;
        const double g0 = gain * (1 - fr), g1 = gain * fr;
        size_t base = pos_ + i;
        for (size_t k = 0; k < len; ++k) {
            buf_[(base + k) & mask_] += g0 * p[k];
            buf_[(base + k + 1) & mask_] += g1 * p[k];
        }
    }
    inline void addSample(double t, double v) { buf_[(pos_ + size_t(t)) & mask_] += v; }
    // Moves n samples out (out = buffer, or out += buffer when accumulate).
    void read(double* out, int n, bool accumulate = false) {
        for (int k = 0; k < n; ++k) {
            double& b = buf_[(pos_ + size_t(k)) & mask_];
            out[k] = accumulate ? out[k] + b : b;
            b = 0.0;
        }
        pos_ = (pos_ + size_t(n)) & mask_;
    }
    void reset() { std::fill(buf_.begin(), buf_.end(), 0.0); pos_ = 0; }

private:
    std::vector<double> buf_;
    size_t mask_ = 0, pos_ = 0;
};

}  // namespace tanksnd
