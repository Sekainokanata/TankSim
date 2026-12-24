// What is heard where a projectile arrives (tank_weapon_sound wsound/impact.py, where the model is described):
// burst, entry, thrown soil, and the whine of what flies on.
//
// A place on the ground that is hit has an outdoor path of its own, and hits close to each other share one (the
// bullets of a machine gun): the difference of their ways is put into the signal.
#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include "tanksnd/dsp.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/rng.hpp"
#include "tanksnd/tanksnd_c.h"
#include "tanksnd/weapons.hpp"

namespace tanksnd {

struct Hit {
    int shell = 0;                                           // Impacts::shellIndex
    int soil = 1;                                            // 0 hard, 1 field, 2 soft
    double place[3] = {0, 0, 0}, leaves[3] = {0, 0, 0};      // m, m/s; world
    double speed = 0;                                        // m/s, 0: nothing meets the ground
    bool bursts = false;
    double depth = 0, inGround = 0;                          // m under the surface; s until it bursts or lies still
    double thrown = 0, thrownEnergy = 0;                     // m3, J of the soil
    double delay = 0;                                        // s after the start of the next block
};

class Impacts {
public:
    static constexpr int SLOTS = 5, WHINES = 4;
    void init(const tanksnd_data* d, const Json& weapons, uint64_t seed);
    void setEnvironment(tanksnd_prop_env env);               // the vehicle's boxes do not stand at the place that is hit
    int shellIndex(const char* name) const;                  // the main gun's ammunition or "sS"; -1 if unknown

    // before process, for its next block
    void add(const Hit& h, const double listener[3]);
    // each place that sounds: heard(path, pressure at the listener, from him to the place, distance)
    template <class Heard> void process(const double listener[3], Heard&& heard) {
        for (int i = 0; i < SLOTS; ++i) {
            Slot& s = slots_[size_t(i)];
            if (s.left <= 0) continue;
            double to[3];
            const double r = run(s, listener, to);
            heard(i, wet_.data(), to, r);
        }
        at_ = (at_ + BLOCK) & (RING - 1);
    }
    double burstPeak(int shell, double depth, double r) const;   // Pa on the ground
    double burstPeakTime(int shell, double r) const;             // s, positive phase
    double coverDb(int shell, double depth) const;               // what the soil above takes away
    // one part of a hit in Pa*m, from sample 0 (allocation free)
    void entry(const Hit& h, float* out, int n, double t0) const;
    void soil(const Hit& h, float* out, int n, double t0) const;
    void burst(const Hit& h, double r, float* out, int n, double t0);

private:
    static constexpr int RING = 1 << 16, DRAWN = 8192, LATE = 960;      // LATE: the front of a blast is faster than sound
    static constexpr double FARTHEST = 3600, MAX_DELAY = 10.7;               // m, s
    struct Shell {
        std::string name;
        double calibre = 0, length = 0, mass = 0, v0 = 0, twist = 1, fill = 0, energy = 0;
        bool large() const { return calibre > 0.02; }
    };
    struct Free { void operator()(tanksnd_prop* p) const { tanksnd_prop_destroy(p); } };
    struct Slot {
        std::unique_ptr<tanksnd_prop, Free> prop;
        std::vector<float> ring;
        double pose[3] = {0, 0, 0}, height = 0;
        long long left = 0;                                  // samples until all is through
        bool large = false, fresh = false;
        double away(const double p[3]) const;
    };
    struct Whine {
        int slot = -1, shell = 0;
        double x[3] = {}, v[3] = {}, r0 = 1;
        double wait = 0, age = 0, a = 0, b = 0, spin = 0, tumble = 0;
        double w1 = 0, w2 = 0;
    };
    int choose(const Hit& h, bool large, double height, const double listener[3]);
    double run(Slot& s, const double listener[3], double to[3]);
    void whine(Whine& w, Slot& s, const double listener[3]);

    std::vector<Shell> shells_;
    weap::Weapons gun_;                                      // for the blast
    double caseA_ = 0, yield_ = 0, cover_ = 0, coverMax_ = 0, height_ = 0, nose_ = 0, rebound_ = 0, force_ = 0, drag_ = 0,
           lopsided_ = 0, wake_ = 0, rho_ = 1.2, c_ = 340;
    std::vector<double> density_;
    std::array<Slot, SLOTS> slots_;
    std::array<Whine, WHINES> whines_;
    std::vector<float> drawn_;
    std::array<float, BLOCK> dry_{}, wet_{};
    size_t at_ = 0;
    Rng rng_;
};

}  // namespace tanksnd
