// Track and running gear sound, one side of the vehicle (design doc ch. 4).
// Port of tank_track_sound/track_sound/tsound/render.py render_side() and
// _bump(), streaming in blocks of up to BLOCK samples.
//
// Outputs: one mono signal per source, "pressure at 1 m" in Pa*m, to be fed
// to one positioned emitter each (UE + Steam Audio do distance, occlusion
// and reflections). sourcePosition() gives the emitter position.
//
// Latency: event pulses are scheduled LATENCY samples ahead so that the
// time jitter of an event can be negative; all outputs are delayed by
// LATENCY samples (2.7 ms) against the speed input.
#pragma once
#include <array>
#include <map>
#include <string>
#include <vector>
#include "tanksnd/dsp.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/pulse.hpp"
#include "tanksnd/rng.hpp"

namespace tanksnd {

enum class Ground { Concrete = 0, Gravel = 1, Soil = 2, Mud = 3 };
const char* groundName(Ground g);
bool groundFromName(const std::string& s, Ground& g);

// Mode bank built from a FEM table (fem/out/modes_*.json) or the analytic
// plate/beam of the Python version.
struct ModeTable {
    std::vector<double> f, eta, rad;
    std::map<std::string, std::vector<double>> gain;
    // radNorm = sqrt(Q / 4 pi) (track params radiation.directivity_q, 2026-12-17); compactRadius > 0
    // applies the pulsating-sphere factor (ka)^2/(1+(ka)^2) to sigma (radiation.compact_radius).
    // A table with rad_surface/sigma uses rad = rad_surface * sqrt(sigma) * radNorm (tsound core.py).
    static ModeTable fromJson(const Json& j, double extraEta = 0.0, double radNorm = 1.0, double compactRadius = 0.0);
    static ModeTable plate(double Lx, double Ly, double h, double eta, double E = 210e9, double nu = 0.29,
                           double rho = 7850.0, double fMax = 4000.0, double d0 = 0.37, double d1 = 0.43,
                           double radNorm = 1.0);
    static ModeTable beam(double L, double hgt, double wid, double eta, double E = 210e9, double rho = 7850.0,
                          double radNorm = 1.0);
    void makeBank(ModalBank& b, const std::string& point, double scale = RHO_C) const;
};

struct TrackInput {
    const double* speed = nullptr;               // m/s per sample (track speed relative to hull), required
    const double* road[8] = {nullptr};           // ground height under station i (m) per sample, optional (bumps)
    const struct Suspension* suspension = nullptr;   // the host's own suspension, instead of road (API 7)
};

// API 7: what the wheels of a vehicle that the host moves do, values at the END of the block.
struct Suspension {
    double rise[8] = {};          // of the wheel over its place at rest, against the hull (m)
    double rate[8] = {};          // m/s
    double load[8] = {};          // ground force over that at rest: 0 = in the air
    double stopForce[8] = {};     // N, on the bump stop
    // API 12
    double slide[8] = {};         // m/s, the track over the ground under each wheel
    double endForce[2] = {};      // N, of the ground on the track in front of the first / behind the last wheel
    double hit[10] = {};          // m/s: the track meets the ground in this block, under wheel 1..8, in front, behind; 0 = no
    bool jump = false;            // no way from the last values to these
};

class TrackSide {
public:
    enum Source {
        Sprocket, Idler, Touchdown,
        Wheel1, Wheel2, Wheel3, Wheel4, Wheel5, Wheel6, Wheel7, Wheel8,
        Top2, Top3, Top4, Top5, Top6, Top7,
        Slap, Rub, Scrape, Grains, Suction, Hull,
        BumpStop1, BumpStop2, BumpStop3, BumpStop4, BumpStop5, BumpStop6, BumpStop7, BumpStop8,
        Ht90Front, Ht90Rear,
        WheelsFront, WheelsMid, WheelsRear,     // only in grouped mode (see setGrouped)
        COUNT
    };
    static constexpr int LATENCY = 128;
    static const char* sourceName(int s);

    // trackJson = data/track.json (tools/bake_track.py). side 0 = left, 1 = right.
    void init(const Json& trackJson, int side, uint64_t seed);
    void setGround(Ground g) { ground_ = int(g); }
    // Grouped mode: the wheel stations and top-run contacts are summed into
    // three emitters (front: stations 1-3, mid: 4-6, rear: 7-8) before the
    // mode banks (linear, so the sum is exact apart from the emitter
    // position). About 2.5x less CPU. Wheel1..8 and Top2..7 are then silent.
    void setGrouped(bool on) { grouped_ = on; }
    // Processes n <= BLOCK samples. out[s] receives n floats for each source
    // (out[s] may be nullptr to drop a source; it is still computed).
    void process(const TrackInput& in, int n, float* const* out);
    // Emitter position of a source in hull coordinates (x forward, y left, z up, m).
    std::array<double, 3> sourcePosition(int s) const;
    void reset();
    double maxTravel() const { return maxTravel_; }
    // API 6: the contact forces of the last block [N], for the structure-borne interior
    // sources (tank_interior_sound sources._track_forces). station 0..7 = the wheel plus the
    // top run on it (stations 2..7); no exterior trim, no hull transmissibility. Same latency
    // as the sound (LATENCY).
    const double* stationForce(int station) const { return stationF_[size_t(station)].data(); }
    const double* sprocketForce() const { return sprocketF_.data(); }
    // API 12: what presses on the hull itself [N]: 0..7 the stops of the arms, 8 the track in front of the first
    // wheel (through sprocket and final drive), 9 behind the last one (idler)
    const double* hullForce(int place) const { return hullF_[size_t(place)].data(); }

private:
    struct Stream {
        double offset = 0;          // m
        long long k = 0;            // index of the next event ahead (forward travel)
        const PulseBank* bank = nullptr;
        double amp = 1, jt = 0.4e-3;
        bool wear = true;
        double hfLevel = 0;         // hf grain layer, 0 = none
        OverlapAdd force, hf;
    };
    struct Station {                // bump 1-DOF model
        double y = 0, yd = 0, rPrev = 0;
        bool inStop = false, hasDamper = false;
        double c = 0;
        std::array<double, 128> ydHist{};
        int histPos = 0;
        double prevYd = 0;
        OverlapAdd strike, strikeHf, knock;
        Sos flowFilt;
        double contact = 1, stop0 = 0;          // with Suspension: load factor of the wheel, stop force before
    };

    void initStream(Stream& st, double offset, const PulseBank* bank, double amp, bool wear, double jt, double hf);
    void eventsAt(Stream& st, double sOld, double sNew, int i, const double* v, int n);
    void place(Stream& st, double t, long long k, double vi);
    void damper(Station& S, int q, int i, std::array<double, BLOCK>* flow);

    int side_ = 0, ground_ = 0;
    bool grouped_ = false;
    Rng rng_;
    double pitch_ = 0.13;
    int nLinks_ = 96;
    double s_ = 0;              // integrated track travel (m)
    std::vector<double> wear_;
    std::vector<std::vector<double>> hfGrains_;
    // params
    double cushion_[4], scrape_[4], grains_[4], suction_[4];
    double slapRate_, slapGain_, rubForce_, scrapePa_, grainPa_, suctionPa_, hullTr_;
    double radNorm_ = 1.0, trim_ = 1.0, idlerGain_ = 1.0;   // 2026-12-17 track corrections
    double dampFlowGain_, stop_, ks_, mSt_, kT3_, cT_;
    std::vector<double> stationsX_;
    double sprX_, sprZ_, idlX_, idlZ_, gap_;
    // track_sound.yaml positions (2026-12-17; defaults = the values of that day)
    double tdDx_ = 0.25, tdZ_ = 0.05, botZ_ = 0.48, topZ_ = 0.95, rubZ_ = 0.5, hullX_ = -1.8, hullZ_ = 0.8,
           bumpZ_ = 0.7, ht90Z_ = 0.6;
    int slapStation_ = 1, grainsStation_ = 0;
    // pulse banks
    PulseBank bSprocket_, bIdler_, bWheel_, bTop_, bGround_[4], bStrike_, bKnock_;
    std::vector<std::vector<std::vector<double>>> strikeHfTables_;   // [grain][speed]
    // streams
    Stream sSprocket_, sIdler_, sTouch_, sWheel_[8], sTop_[6];
    double liftOffset_ = 0; long long liftK_ = 0;
    // non-periodic sources
    OverlapAdd slapForce_, scrapeEnv_, grainsBuf_, suctionBuf_;
    Sos rubFilt_, scrapeFilt_, suctionFilt_;
    OnePoleLP hullLP_;
    Station st_[8];
    // mode banks per source
    ModalBank mSprLink_, mSprTooth_, mIdlLink_, mIdlRim_, mTouch_, mWheelW_[8], mWheelL_[8], mTopW_[6], mTopL_[6],
              mSlapL_, mSlapW_, mRub_, mHull_, mBumpArm_[8], mBumpHull_[8], mHt90Hull_[2],
              mGrpW_[3], mGrpLc_[3], mGrpLo_[3];
    static constexpr double WHEEL_AMP = 3.0;
    double maxTravel_ = 0;
    bool followed_ = false;                     // the last block had a Suspension
    // scratch (no allocation in process)
    std::array<double, BLOCK> f_{}, g_{}, acc_{};
    std::array<std::array<double, BLOCK>, 8> stationF_{};   // N, last block
    std::array<double, BLOCK> sprocketF_{};
    std::array<std::array<double, BLOCK>, 10> hullF_{};
    // the track slides over the ground, or meets it: with Suspension
    void slides(const Suspension& u, int n);
    Rng slideRng_;
    double slidePa_[4] = {}, sinFront_ = 1, slideAmp_[8] = {}, end0_[2] = {};
    Sos slideFilt_[4][8];
    OnePoleLP slideSlow_[8];
    OverlapAdd hit_[8];
    ModalBank mHit_[8];
    std::array<std::array<double, BLOCK>, COUNT> outD_{};
    std::vector<double> scratch_, scrapeGrain_;
};

}  // namespace tanksnd
