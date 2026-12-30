// Squeal and creak of one track (2026-12-30, API 18; tank_track_sound 作業メモ_2026-12-30_きしみ.md): dry pins in their holes
// where the track bends, guide teeth against the rims of the wheels.
//
// No tones are played. Friction falls with the sliding speed, so it feeds the natural vibrations of the link (and of the
// wheel) until their speed is about the sliding speed; which one wins, and whether any does, follows from the force, the speed
// and the state of the surfaces. Each contact is solved sample by sample: modes + dry friction (stick or slip).
#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include "tanksnd/dsp.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/rng.hpp"

namespace tanksnd {

struct ModeTable;

// coefficient of friction over the sliding speed, tabulated
struct FallingFriction {
    static constexpr int N = 1024;
    static constexpr double TOP = 4.0;           // m/s, constant above
    std::array<double, N + 2> drop{};            // 0.5 exp(-0.138 / v) + 0.5 exp(-6.9 / v)
    double still = 0.5, viscous = 0;
    FallingFriction();
    double at(double v, double fall) const {
        const double x = v < TOP ? v * (N / TOP) : N;
        const int i = int(x);
        return still * (1 - fall * (drop[size_t(i)] + (x - i) * (drop[size_t(i) + 1] - drop[size_t(i)]))) + viscous * v;
    }
    double slope(double v, double fall) const {
        const int i = v < TOP ? int(v * (N / TOP)) : N;
        return -still * fall * (drop[size_t(i) + 1] - drop[size_t(i)]) * (N / TOP) + viscous;
    }
};

// Modes of the bodies in contact and the friction between them
class SquealContact {
public:
    struct Mode { double f, eta, gain, rad; };
    void init(const std::vector<Mode>& modes);
    void tune(double factor, double extraLoss);                      // frequencies times factor
    // N: force on the contact, v: sliding speed without vibration (>= 0), per sample; adds the sound at 1 m (Pa m) to out
    void process(const FallingFriction& mu, double fall, const double* N, const double* v, int n, double gain, double* out);
    void reset();
    double slip() const { return x_; }           // sliding speed of the last sample
    bool quiet() const { return quiet_; }
private:
    std::vector<Mode> modes_;
    std::vector<double> q_, v_, a11_, a12_, a21_, a22_, b1_, b2_, g_, r_;
    double Z_ = 0, x_ = 0;
    bool slip_ = false, quiet_ = true;
};

class TrackSqueal {
public:
    enum State { Off, Dry, Wet, Mud };
    enum Place { Sprocket, Idler, WheelsFront, WheelsMid, WheelsRear, PLACES };
    struct Input {
        const double* speed = nullptr;           // m/s of the track, per sample, >= 0
        bool backwards = false;
        double pull = 0;                         // N, sprocket on the track, + = in the direction of travel
        double yawRate = 0;                      // rad/s
        int ground = 2;                          // enum Ground
        double load[8] = {1, 1, 1, 1, 1, 1, 1, 1};       // of the wheels over that at rest
        double endForce[2] = {0, 0};             // N, ground on the track in front of the first / behind the last wheel
    };
    void init(const Json& trackJson, int side, uint64_t seed);
    void set(State state, double gainDb);        // gainDb on top of squeal.gain_db
    // Dust, rust and wear debris in a contact come and go while it slides, so a dry contact squeals only in patches
    // (API 19). false: every contact squeals all the time, sample for sample as API 18
    void setPatches(bool on) { patches_ = on; }
    State state() const { return state_; }
    // adds to out[place], n <= BLOCK; no allocation
    void process(const Input& in, int n, float* const* out);
private:
    enum { SPR_IN, SPR_OUT, IDL_IN, IDL_OUT, FIRST, LAST, GUIDE1, GUIDE_IDL = GUIDE1 + 8, GUIDE_SPR, COUNT };
    struct Spot { SquealContact c; double offset = 0, force = 0, last = 0, wobble = 0, fall = 0, patch = 0; long long link = -1; Place at = Sprocket; };
    std::array<Spot, COUNT> spots_;
    std::array<FallingFriction, 4> friction_;
    double extraLoss_[4] = {}, fallShare_[4] = {}, sideMu_[4] = {}, sideShear_[4] = {};
    std::vector<double> squeaky_, tune_, x_;
    double pitch_ = 0.13, pin_ = 0.014, bend_[3] = {0.4155, 0.41, 0.43}, rest_ = 6150, wobble_ = 0, wobbleWay_ = 0.015, slide_ = 0.175, touch_ = 0, wheelLoad_ = 34950;
    double base_ = 1, gain_ = 1, pull_ = 0, yaw_ = 0, s_ = 0, wander_[8] = {}, level_ = 0;
    double patchFrom_ = 0, patchSoft_ = 1, patchWay_ = 0.3, patchCommon_ = 0, common_ = 0;
    bool patches_ = true;
    State state_ = Off, now_ = Dry;
    Rng rng_, patchRng_;
    std::array<double, BLOCK> N_{}, V_{};
    std::array<std::array<double, BLOCK>, PLACES> sum_{};
};

}  // namespace tanksnd
