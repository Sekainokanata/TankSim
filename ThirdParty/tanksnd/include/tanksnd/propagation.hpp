// Outdoor propagation of one source to one listener (port of
// tank_propagation_sound/tprop, design doc 8.1): retarded-time delay with
// Doppler, spherical spreading, ISO 9613-1 air absorption, ground reflection
// (image source with the spherical-wave reflection coefficient Q, Miki
// impedance), screening by the hull boxes (ISO 9613-2 / Kurze-Anderson) and
// by thin terrain walls, and the source directivity (pipe / piston / omni).
//
// Streaming version of tprop.render.render(..., ears=False): the same frames
// (Hann 1024, hop 256, FFT 2048, 128-sample linear-phase pre-delay), the same
// per-frame filter on a 160-point log grid and the same Catmull-Rom read of
// the dry signal at the retarded time. Frames sit at absolute sample k*256 of
// the stream (frame centre k*256 + 512), so the output equals the Python
// offline render delayed by latency() samples (tests: tools/compare_prop.py).
//
// The host gives, per block, the dry source signal (Pa*m at 1 m, the output
// of the sound modules), the vehicle pose and the listener position valid at
// the END of the block. The pose history is interpolated linearly in time
// (exact for straight driving), and extrapolated from the first two poses for
// emission times before the first block.
//
// The output is the pressure (Pa) at the listener's head centre, mono. In UE
// it goes to a Steam Audio source with distance attenuation and air
// absorption switched off (both are in here), INTEGRATION.md 8.
#pragma once
#include <array>
#include <complex>
#include <string>
#include <vector>

#include "tanksnd/fft.hpp"
#include "tanksnd/hull.hpp"
#include "tanksnd/json.hpp"

namespace tanksnd {

using cplx = std::complex<double>;

// ---------------------------------------------------------------- building blocks
// Faddeeva function w(z) = exp(-z^2) erfc(-iz) (Weideman 1994, N = 36; lower half
// plane by w(z) = 2 exp(-z^2) - w(-z)). Checked against scipy.special.wofz.
cplx faddeeva(cplx z);
double besselJ1(double x);                       // J1, |rel err| < 1e-7 (tests)

namespace prop {
constexpr int NFFT = 2048, NWIN = 1024, HOP = 256, PRE = 128, NFC = 160, NBIN = NFFT / 2 + 1;
constexpr int LATENCY = 1408;                    // samples, any block size (see propagation.cpp)
double soundSpeed(double tempC);                 // 331.3 sqrt(1 + T/273.15)
double airAlphaDb(double f, double tempC, double rh, double pKpa);   // ISO 9613-1, dB/m
cplx surfaceImpedance(double f, double sigma, double layerM, double c);   // layerM <= 0: semi-infinite
// spherical-wave reflection coefficient in numpy's FFT sign convention (tprop ground.q_numpy)
cplx groundQ(double f, double sinPsi, double R2, double sigma, double layerM, double c);

struct Box { std::array<double, 3> lo, hi; };
struct Wall { double x1, y1, x2, y2, top; };     // world XY of the two ground points, top height (m)
// screen.body_attenuation_db / wall_attenuation_db at the 160 frequencies fc (dB >= 0)
void bodyAttenuationDb(const std::array<double, 3>& S, const std::array<double, 3>& L, const std::vector<Box>& boxes,
                       const double* fc, int nf, double c, double maxDb, double* out);
void wallAttenuationDb(const std::array<double, 3>& S, const std::array<double, 3>& L, const std::vector<Wall>& walls,
                       const double* fc, int nf, double c, double maxDb, double* out);
std::array<double, 3> pushOut(std::array<double, 3> P, const std::vector<Box>& boxes, double margin = 0.02);

struct Directivity {
    enum Kind { Omni, Pipe, Piston } kind = Omni;
    double radius = 0, floorDb = -20;
    std::array<double, 3> axis{{0, 0, 1}};       // vehicle frame
};
// directivity.gain for one direction (unit vector, same frame as axis) at nf frequencies
void directivityGain(const Directivity& d, const std::array<double, 3>& axis, const std::array<double, 3>& dir,
                     const double* f, int nf, double c, double* out);
}  // namespace prop

// ---------------------------------------------------------------- data
struct PropagationParams {
    struct GroundType { std::string name; double sigma = 200, layerM = 0; };   // sigma >= 1e7: rigid
    std::vector<GroundType> grounds;              // concrete, gravel, soil, mud, grass, snow
    std::vector<std::pair<std::string, prop::Directivity>> directivity;   // exhaust, grille, omni
    std::vector<prop::Box> boxes;                 // hull_box, turret_box (vehicle frame)
    double maxDb = 25;
    double tempC = 15, rh = 70, pKpa = 101.325;   // defaults (atmosphere)
    void load(const Json& root);                  // data/propagation.json (tools/bake_prop.py)
    int groundIndex(const std::string& name) const;   // -1 if unknown
    const prop::Directivity* directivityOf(const std::string& kind) const;
};

struct PropagationEnv {
    double tempC = 15, rh = 70, pKpa = 101.325;
    int ground = 4;                               // index into PropagationParams::grounds (4 = grass)
    bool bodyScreen = true, reflection = true;
    std::vector<prop::Wall> walls;
};

struct VehiclePose { double x = 0, y = 0, yaw = 0; };   // world XY of the vehicle-frame origin, yaw (rad)

// ---------------------------------------------------------------- one source -> listener
class PropagationPath {
public:
    // posVehicle: source position in the vehicle frame (tank_common/vehicle_frame.yaml);
    // kind: "omni", "exhaust", "grille" (params directivity); maxDelayS: longest path / c to keep.
    void init(const PropagationParams& P, const std::array<double, 3>& posVehicle, const std::string& kind,
              double maxDelayS = 3.0);
    void setEnvironment(const PropagationEnv& env);   // between blocks; takes effect from the next frame
    void setPosition(const std::array<double, 3>& posVehicle);   // then reset()
    // the box of the hull ends here (vehicle x) instead of at its nose: for what stands on the front plate, over the nose.
    // Then setPosition.
    void setHullFront(double x) { boxes_.at(0).hi[0] = x; }
    // Starts the stream: pose and listener at stream time 0 (clears the history and the signal).
    void reset(const VehiclePose& pose, const std::array<double, 3>& listener);
    // dry: n samples of the source (Pa*m at 1 m); pose / listener at the end of this block.
    // out: n samples of pressure at the listener (Pa), delayed by latency(). n <= 4096.
    void process(const float* dry, int n, const VehiclePose& poseEnd, const std::array<double, 3>& listenerEnd, float* out);
    void process(const double* dry, int n, const VehiclePose& poseEnd, const std::array<double, 3>& listenerEnd, double* out);
    // Optional hull BEM directivity (not in the Python tprop renderer): the band gains of
    // H.sourceName(source) towards the listener, on the direct and the reflected part. The BEM
    // tables reach 250 Hz and the box screening is a high-frequency stand-in for them, so the two
    // are crossed over: BEM gain below crossLoHz, box screening above crossHiHz, linear in log f
    // between (ESTIMATE of the hand-over, 作業メモ_2026-12-17_cpp.md 13). nullptr switches it off.
    void setHull(const HullDirectivity* H, int source, double crossLoHz = 250.0, double crossHiHz = 500.0);
    void setTurretDeg(double deg) { turret_ = deg; }   // turret angle relative to the hull, 90 = left
    // The gains of the direct path as a minimum-phase filter instead of a zero-phase one (as tprop has it):
    // nothing is heard before the front of a bang. Costs two more transforms per frame. Allocates.
    void setMinimumPhase(bool on);
    static int latency() { return prop::LATENCY; }
    // last frame's values (for meters / debugging)
    double lastDistance() const { return lastR1_; }
    double lastDelayS() const { return lastDelay_; }

private:
    struct Hist { double t; VehiclePose p; std::array<double, 3> e; };
    struct Frame {
        double tau = 0, R1 = 0, dtau = 0;
        std::array<cplx, prop::NFC> hd, hr;      // direct and reflected parts on the coarse grid
        std::array<double, prop::NFC> att{};     // screening (dB), frames k % 4 == 0 only
    };
    void poseAt(double tSamples, VehiclePose& p, std::array<double, 3>& e) const;
    std::array<double, 3> sourceWorld(const VehiclePose& p) const;
    double retarded(double tSamples, const std::array<double, 3>& E) const;   // in samples
    void computeGeometryFrame(long long g);
    void runStftFrame(long long k);
    double dryAt(long long idx) const;
    template <class T> void processT(const T* dry, int n, const VehiclePose& poseEnd, const std::array<double, 3>& lisEnd, T* out);

    const PropagationParams* P_ = nullptr;
    std::array<double, 3> pos_{}, posScreen_{};
    std::vector<prop::Box> boxes_;                // hull, turret
    prop::Directivity dir_;
    PropagationEnv env_;
    double c_ = 340.0;
    std::array<double, prop::NFC> fc_{}, alpha_{};
    std::array<cplx, prop::NFC> beta_{};         // 1 / Zs per fc (ground)
    bool rigid_ = false;
    // frequency interpolation coarse -> bins
    std::array<int, prop::NBIN> binI_{};
    std::array<double, prop::NBIN> binW_{};
    std::array<cplx, prop::NBIN> lin_{};          // exp(-2 pi i f PRE / FS)
    std::array<double, prop::NWIN> win_{};
    double wsum_ = 1;
    // history and buffers
    std::vector<Hist> hist_;                      // ring of poses (time ascending)
    size_t histHead_ = 0, histCount_ = 0;
    std::vector<double> dry_;                     // ring of the dry signal by absolute sample
    long long dryMask_ = 0;
    long long written_ = 0;                       // samples consumed (stream time of the next sample)
    std::vector<double> ola_;                     // ring of the overlap-add output by absolute index
    long long olaMask_ = 0;
    std::array<Frame, 16> frames_;
    long long nextGeom_ = 0, nextStft_ = 0;
    RealFft fft_;                                 // 2048 points (tables built in init)
    std::vector<double> frBuf_;
    std::vector<cplx> spec_;
    std::vector<cplx> phase_;                     // empty: zero phase
    std::vector<double> cep_;
    void minimumPhase(const Frame& F, const std::array<double, prop::NFC>& gs);
    double lastR1_ = 0, lastDelay_ = 0;
    const HullDirectivity* hull_ = nullptr;
    int hullSrc_ = -1;
    double turret_ = 0;
    std::array<double, prop::NFC> hullW_{};       // weight of the box screening (0 .. 1) when the hull table is on
};

}  // namespace tanksnd
