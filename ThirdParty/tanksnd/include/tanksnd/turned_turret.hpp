// Sources on the turret, heard by the driver when the turret is turned (API 12).
//
// The baked responses (interior.hpp) stand for a turret that looks forward. Where a source is matters for
// two of their parts (isound.paths.Interior.H_int): the modes of the room up to about 650 Hz, through the
// value of each mode's shape at the source, and the direct sound above 420 Hz. This adds what those two parts
// give at the place now, less what they give at the place at 0 degrees; the reverberation stays.
//   modes    one bank for all sources, at 3 kHz. The way down there and back takes 2 ms; each mode is ahead
//            by as much, and what is lost is the time before the sound arrives anyway.
//   direct   two taps in a delay line per source and ear, behind the high pass of the crossover.
// Nothing is computed while the turret looks forward. Data: data/turned_turret.* (tools/bake_turned_turret.py).
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "tanksnd/dsp.hpp"

namespace tanksnd {

struct TurnedTurretData {
    struct Track { std::vector<std::string> sources; float scale = 0; std::vector<std::array<double, 2>> r; };   // r: [angle][ear], m
    struct State { std::string name; double f0 = 0; std::vector<double> zeta; };
    std::string crew;
    int angles = 0, modes = 0;
    double rate = 0, latency = 0, c = 0;
    std::vector<double> f, ear[2], highPass;
    std::vector<State> states;
    std::vector<Track> tracks;
    std::vector<int16_t> shape;                          // [track][angle][mode]
    void load(const std::string& dir);
    bool loaded() const { return modes > 0; }
};

class TurnedTurret {
public:
    static constexpr int DOWN = 16, LOW = BLOCK / DOWN;  // 48 kHz to 3 kHz
    // trackOf: for each point of the interior bank its track in the data, or -1. Allocates.
    void init(const TurnedTurretData& d, std::vector<int> trackOf);
    void reset();
    void setState(const std::string& name);              // the hatches; as they were if the name is unknown
    void setAngle(double azimuth);                       // rad, + = left; for the next render
    void add(int rep, const float* x, float gain);
    void render(float* left, float* right);              // adds BLOCK samples
private:
    static constexpr int TAPS = 97, RING = 4096;         // of the way down and up; of the delay lines
    void turnTo(double steps);
    float tap(const std::vector<float>& ring, int k, double delay) const;
    const TurnedTurretData* d_ = nullptr;
    std::vector<int> trackOf_;
    struct Source {
        std::vector<float> ring, shape;                  // shape at the angle now less the one at 0 degrees
        std::array<double, 2> r{};                       // now
        int quiet = 1 << 20;                             // blocks without input
        bool got = false;
    };
    std::vector<Source> src_;
    size_t at_ = 0;                                      // of this block in the rings
    double want_ = 0, steps_ = 0;                        // angle in steps of the data
    int state_ = -1, rest_ = 1 << 20;                    // blocks since the bank had input
    std::vector<float> re_, im_, turnRe_, turnIm_, drive_, outRe_[2], outIm_[2];     // per mode
    std::array<float, TAPS> filter_{};
    std::array<std::vector<float>, 2> up_, dry_;         // tail of the way up; history of the high pass
    std::vector<float> high_;
};

}  // namespace tanksnd
