// What the hills send back of a shot (data/surroundings.json, tools/make_surroundings.py).
//
// The ground is rough for sound: each piece of it returns a share of what hits it in all directions (Lambert),
// from far away and by the hundred. So only the energy is followed, per octave band: from the muzzle (with its
// directivity) to the piece, back to the listener, with the air on both ways, as
//     E = E_1m / R1^2 * returned * A cos1 cos2 / (pi R2^2)
// and it is heard as noise with that energy at that time from that direction. Hidden ground sends nothing. Not
// here: echoes of the projectile's shock wave, echoes of echoes, trees and houses, the ground effect on the way.
#pragma once
#include <array>
#include <vector>

#include "tanksnd/dsp.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/rng.hpp"

namespace tanksnd {

class Echo {
public:
    static constexpr int BANDS = 9, SECTORS = 8;             // octaves from 31.5 Hz; directions around the listener, world frame
    using Bands = std::array<double, BANDS>;                 // Pa^2 s m^2: energy of a signal in Pa*m
    static Bands bandsOf(const float* x, int n);             // allocates

    // How the place answers a shot: energy at the listener per energy at 1 m, from rings around him
    struct Answer {
        static constexpr int RINGS = 56;
        std::array<std::array<std::array<float, BANDS>, SECTORS>, RINGS> share;
    };

    void init(const Json& surroundings, uint64_t seed);
    bool loaded() const { return !h_.empty(); }
    void clear();
    // src and listener: world, m, z over the ground at the source; gain(unit vector) = energy the source sends that way
    // The work can be divided: part 0 to parts - 1, in this order (parts divides WAYS)
    template <class Gain> void look(const double src[3], const double listener[3], Gain&& gain, Answer& a, int part = 0, int parts = 1) const {
        if (part == 0) for (auto& r : a.share) for (auto& s : r) s.fill(0.f);
        const double foot = height(src[0], src[1]);
        for (int w = part * WAYS / parts; w < (part + 1) * WAYS / parts; ++w) {
            double horizon = -1e9;
            for (int q = 0; q < Answer::RINGS; ++q) {
                Piece p;
                if (!piece(src, foot, w, q, p)) break;
                const bool seen = p.slope >= horizon;
                horizon = std::max(horizon, p.slope);
                if (seen && p.facing > 0) answer(p, q, gain(p.way), src, foot, listener, a);
            }
        }
    }
    // a shot of this energy that starts "delay" samples after the start of the next block; delay may be negative
    void add(const Answer& a, const Bands& energy, double delay);
    bool sounding() const { return left_ > 0; }
    // the next block of every direction: out[s] is overwritten
    void process(std::array<std::array<float, BLOCK>, SECTORS>& out);
    static std::array<double, 2> direction(int sector) {     // from the listener, world x, y
        const double a = 2 * PI * sector / SECTORS;
        return {std::cos(a), std::sin(a)};
    }

private:
    static constexpr int WAYS = 72, SLOTS = 4096;            // directions from the source; blocks of the ring: 21 s
    struct Piece { double at[3], way[3], normal[3], r, slope, facing, area; };
    double height(double x, double y) const;                 // over the edge: as at the edge
    bool piece(const double src[3], double foot, int way, int ring, Piece& p) const;     // false: off the map
    void answer(const Piece& p, int ring, double gain, const double src[3], double foot, const double listener[3], Answer& a) const;
    float& slot(int s, int b, long long t) { return ring_[(size_t(s * BANDS + b)) * SLOTS + size_t(t & (SLOTS - 1))]; }

    std::vector<float> h_;                                   // m
    int nx_ = 0, ny_ = 0;
    double x0_ = 0, y0_ = 0, step_ = 1, c_ = 340;
    std::array<double, Answer::RINGS + 1> edge_{};           // radii of the rings
    Bands returned_{}, air_{}, norm_{};                      // air_: 1/m, energy
    std::array<std::array<Sos, BANDS>, SECTORS> filter_;
    std::array<Bands, SECTORS> gain_{};
    std::vector<float> ring_;                                // power (Pa^2) per sector, band and block
    Rng rng_;
    long long now_ = 0;
    int left_ = 0;                                           // blocks until all is silent
};

}  // namespace tanksnd
