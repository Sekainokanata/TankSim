// Small deterministic random generator (xoshiro256**), allocation free.
// The C++ library does NOT reproduce numpy's random streams; noise and
// jitter are statistically equivalent to the Python prototypes, not
// sample-identical (see the test notes in 作業メモ).
#pragma once
#include <cmath>
#include <cstdint>

namespace tanksnd {

class Rng {
public:
    explicit Rng(uint64_t seed = 1) { reseed(seed); }
    void reseed(uint64_t seed) {
        uint64_t z = seed + 0x9E3779B97F4A7C15ull;
        for (auto& v : s_) {
            z += 0x9E3779B97F4A7C15ull;
            uint64_t x = z;
            x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
            x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
            v = x ^ (x >> 31);
        }
        haveSpare_ = false;
    }
    uint64_t next() {
        const uint64_t r = rotl(s_[1] * 5, 7) * 9;
        const uint64_t t = s_[1] << 17;
        s_[2] ^= s_[0]; s_[3] ^= s_[1]; s_[1] ^= s_[2]; s_[0] ^= s_[3];
        s_[2] ^= t; s_[3] = rotl(s_[3], 45);
        return r;
    }
    double uniform() { return double(next() >> 11) * (1.0 / 9007199254740992.0); }   // [0,1)
    double uniform(double a, double b) { return a + (b - a) * uniform(); }
    int integers(int n) { return int(uniform() * n); }                               // [0,n)
    double normal() {
        if (haveSpare_) { haveSpare_ = false; return spare_; }
        double u1 = uniform(), u2 = uniform();
        if (u1 < 1e-300) u1 = 1e-300;
        double r = std::sqrt(-2.0 * std::log(u1));
        spare_ = r * std::sin(6.283185307179586 * u2);
        haveSpare_ = true;
        return r * std::cos(6.283185307179586 * u2);
    }
    double rayleigh(double sigma = 1.0) { return sigma * std::sqrt(-2.0 * std::log(1.0 - uniform())); }

private:
    static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
    uint64_t s_[4];
    bool haveSpare_ = false;
    double spare_ = 0;
};

}  // namespace tanksnd
