// Drivetrain mechanical sound (port of tank_drivetrain_sound/dtsound).
//
//   DrivetrainSim    = sequence.Olvar + sequence.Steer + chain.step_block
//                      (9-DOF torsional chain, one call per 256-sample block)
//   DrivetrainSound  = render.sources (gears.py, friction.py, events.py, modal.py)
//                      streaming, sample by sample, 12 mono sources [Pa*m at 1 m]
//
// The chain and the sequencer are a literal port (same order of operations,
// double precision) and match the Python traces. The sound layer is causal:
// whole-signal operations of the Python version were replaced as follows
// (documented in 作業メモ):
//   - x / x.std()       -> divided by the filter's noise gain sqrt(sum h^2)
//   - np.gradient(hyd)  -> backward difference, 1 sample later (hyd only changes at block starts)
//   - kv_limit()        -> causal: running max over the last 10 ms, running min over
//                          the last 20 ms, two one-pole 30 Hz passes (Python: centred
//                          windows + filtfilt), see 作業メモ_2026-12-17_cpp.md
//   - planet_mesh_force -> one LoadedMesh per planet (own TE table, phase, load share)
//                          times its moving window (2026-12-17; the old planet_pass()
//                          was exactly 1)
// Random parts (friction roughness, churning, pump ripple, event amplitudes,
// sleeve scrape, oil hiss) use this library's RNG, so they match statistically.
//
// No allocation in DrivetrainSim::processBlock or DrivetrainSound::process.
#pragma once
#include <atomic>
#include <array>
#include <string>
#include <vector>

#include "tanksnd/dsp.hpp"
#include "tanksnd/fan_clutch.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/pulse.hpp"
#include "tanksnd/rng.hpp"

namespace tanksnd {
namespace dt {

// ---- chain parameter vector (chain.py K_*) ---------------------------------
enum K {
    K_JE, K_J1, K_J2, K_J3, K_J4, K_JS,
    K_KPS, K_CPS, K_KH, K_CH, K_IBS, K_IFD, K_IB, K_IC,
    K_RS, K_KT, K_CT, K_M, K_IZ, K_BH, K_LC, K_MURR, K_MUT,
    K_MC_R, K_MC_N, K_MC_MUK, K_MC_MUS, K_MC_VS, K_MC_SL, K_MC_NMAX, K_SIG0,
    K_ST_MUK, K_ST_MUS, K_ST_VS, K_ST_SL, K_ST_CAP, K_ST_DRUM, K_ST_R, K_DDRAG,
    K_BR_MUK, K_BR_MUS, K_BR_VS, K_BR_SL, K_BR_R, K_BR_N, K_BR_NMAX, K_BR_SE,
    K_DOGK, K_DOGC, K_DOGB, K_DOGSLIP, K_DOGN, K_SYNC_CAP, K_SYNC_ACC,
    K_EFRIC, K_EFRIC_RPM, K_P6, K_P6F, K_P12, K_CYLV, K_IDLE, K_GOV,
    K_CHURN, K_CARDAN, K_HBL, K_HGAP_C,
    K_AUX_FAN, K_AUX_GEN_P, K_AUX_GEN_CUT, K_AUX_GEN_NL, NPAR
};
// commands (values at the start and the end of a block, linear in between)
enum C { C_THR, C_MC, C_ST0, C_ST1, C_ST2, C_ST3, C_BRL, C_BRR, C_SYNC, C_DOGREQ, C_DOGREL, NCMD };
// recorded per sample (chain.REC)
enum R {
    R_W0, R_W1, R_W2, R_W3, R_W4, R_W5, R_W6, R_VX, R_WPSI,
    R_TH0, R_TH2, R_TH3, R_TH4, R_TH5, R_TH6,
    R_T_ENG, R_T_MC, R_SLIP_MC, R_N_MC, R_T_DOG, R_DOG_PHI,
    R_T_HL, R_T_HR, R_T_BL, R_T_BR, R_N_BL, R_N_BR,
    R_T_ST0, R_T_ST1, R_T_ST2, R_T_ST3, R_N_ST0, R_N_ST1, R_N_ST2, R_N_ST3,
    R_SLIP_ST0, R_SLIP_ST1, R_SLIP_ST2, R_SLIP_ST3,
    R_T_SYNC, R_RATCHET, R_ENGAGE, R_X, R_PSI, R_F_L, R_F_R, R_A2, R_DOG_ON, R_RATIO,
    R_T_PS, R_HGAPL, R_HGAPR,
    NREC
};
const char* recName(int r);
// state vector
enum S { S_TH = 0, S_OM = 9, S_ZMC = 18, S_ZST = 19, S_ZBL = 23, S_ZBR = 24,
         S_DOGON = 25, S_DOGRATIO = 26, S_DOGPHI0 = 27, S_RATCH = 28, S_IDLEI = 29, S_RATIO_SET = 30, S_GENON = 31, NSTATE = 32 };

struct DrivetrainParams {
    std::array<double, NPAR> pBase{};          // chain.build_params(1)
    // per gear or arrangement -4..8 (-2..-4 since API 7), index g + 4
    static constexpr int NGEAR = 13;
    static int at(int g) { return (g < -4 ? -4 : g > 8 ? 8 : g) + 4; }
    double J2[NGEAR] = {};                     // input group inertia
    // cooling fan crank torque coefficient K_AUX_FAN for fan stage 1 / 2 (chain.aux_load_coeffs);
    // pBase holds the default stage's (review v4: the stage can be switched while running)
    double auxFanK[2] = {0, 0};
    int auxFanStageDefault = 1;
    // their clutch (chain.fan_clutch): one side of the fans at rest, speed of their drive over the crank's by stage,
    // and what the gears on the way let through
    FanClutch auxFans;
    double auxFanRatio[2] = {0, 0}, auxFanEfficiency = 1;
    std::vector<double> tqRpm, tqNm;
    std::array<double, 12> rngCyl{};
    double ratio[NGEAR] = {};
    // shift timing (drivetrain.yaml shift.*)
    double leverTime = 0, valveDelay = 0, releaseTime = 0, dogOutTime = 0, syncTimeout = 0, dogInTime = 0,
           biteTime = 0, engageTime = 0, biteFraction = 0, feederOpening = 0, feederTime = 0.08, reverseLeverTime = 0, steerFill = 0;
    // engine sound v1 brake torque on its rpm x load grid (v1entry._torque_table)
    std::vector<double> v1Rpm, v1LoadGrid;      // v1Rpm evenly spaced
    std::vector<std::vector<double>> v1Nm;      // [rpm][load]
    bool hasV1() const { return !v1Rpm.empty(); }
    double v1TorqueAt(double rpm, double load) const;      // v1 torque_at
    double v1LoadFromTorque(double rpm, double T) const;   // v1 load_from_torque (0..1)
    Json root;                                  // the whole baked file (sound layer reads it too)
    void load(const Json& j);
    double gearRatio(int g) const { return ratio[at(g)]; }
};

struct ChainRecord {                           // structure of arrays, one block
    int n = 0;
    double v[NREC][BLOCK];
};

class DrivetrainChain {
public:
    // arr = arrangement: the gear whose claw rings are set, -4..-1 or 1..8 (gearset.ARR)
    void init(const DrivetrainParams& P, double rpm0, int arr);
    void setArrangement(int arr);              // chain.Chain.set_arrangement
    void setFanStage(int stage);               // chain.Chain.set_fan_stage (K_AUX_FAN only)
    int fanStage() const { return fanStage_; }
    // The clutch of the cooling fans. While it takes them along or lets them go, the crank carries the torque that
    // it passes on; else the steady load of the fans (after a change of the stage too), or none.
    void setFans(bool in) { fansIn_ = in; }
    bool fansIn() const { return fansIn_; }
    const FanClutch& fans() const { return fans_; }        // one side; both do the same
    double fanLoad() const;                    // N m at the crank
    void run(const double* c0, const double* c1, int n, ChainRecord& rec);
    // API 7: motion given from outside, from the next run on. Crank (rad/s) and the two sprockets
    // (rad/s, + = the way the gear drives) reach these speeds at the end of the run. The hull end
    // of the tracks then moves with the sprockets instead of the hull's mass, the crank is drawn to
    // its speed by a soft torque, and C_THR is the part of the full torque curve that the engine
    // gives (governor and idling included). Everything between, clutch, gears, shafts, backlash,
    // brakes, stays this chain's own. at once: put the speeds there now, without a jolt.
    void follow(double crank, double left, double right, bool atOnce, bool clutchIn);
    void followEnd() { follow_ = false; }
    void mirror();                             // the other direction of travel (reverse gears drive "forward" here)
    double w(int i) const { return st[S_OM + i]; }
    bool dogOn() const { return st[S_DOGON] > 0.5; }
    int arrangement() const { return arr_; }
    double st[NSTATE] = {};
    std::array<double, NPAR> p{};
private:
    const DrivetrainParams* P_ = nullptr;
    int arr_ = 1;
    int fanStage_ = 1;
    bool fansIn_ = true;
    FanClutch fans_;
    bool follow_ = false;
    double fNow_[3] = {}, fTo_[3] = {};        // crank, hull end of the tracks as speed (m/s) and yaw rate (rad/s)
};

// ---- events -----------------------------------------------------------------
enum class Ev {
    LeverStart, ReverseLeverStart, LeverDetent, LeverEnd, ValveOpen, ValveClose, ClutchReleased,
    ClutchBite, DogOut, SynchroStart, SynchroEnd, Ratchet, SteerValve, SleeveSlide, DogEngage, COUNT
};
const char* evName(Ev e);
struct Event { int sample; Ev type; double value; };

enum class Steer { None, RB, LB, RC, LC };   // B = small radius, C = large radius

// Driver inputs for one block: values at the END of the block (the chain
// ramps from the previous block's values).
struct DriverInput {
    double throttle = 0;     // 0..1
    double pedal = 0;        // clutch pedal, 1 = fully down
    double brakeL = 0, brakeR = 0;
    Steer steer = Steer::None;
    // Listening-script driver model only (sequence.Script.lift_in_shift):
    // the driver lets off while the shift oil pressure is on, back on at
    // ENGAGE. Leave false in the game (the player's pedal is the input).
    bool liftInShift = false;
};

// API 7: the motion of a vehicle that the host moves (its own physics), values at the END of the
// block. DriverInput::throttle is then the part of the full torque curve the host's engine gives.
struct Motion {
    double crank = 0;             // rad/s
    double sprocket[2] = {0, 0};  // rad/s, left and right, + = vehicle forward
    int gear = 0;                 // wanted gear -4..8; the shift runs here as after requestGear
    bool jump = false;            // the vehicle was put somewhere else
};

struct DrivetrainBlock {
    ChainRecord rec;
    double hyd = 1;          // hydraulic clutch factor after this block's update
    bool jump = false;       // the host put the vehicle somewhere else: the speeds have stepped
    int gear = 0;            // engaged gear (0 while the dogs are out)
    int arr = 1;             // gear whose claw rings are set (-4..-1, 1..8); stays in neutral
    double steerFrac[4] = {0, 0, 0, 0};
    // Load 0..1 for engine sound v1 (HL230 component's Load), per sample:
    // v1's load_from_torque(rpm, T_eng low-passed at 10 Hz), as the interior
    // and drivetrain renders feed v1. All 0 if drivetrain.json has no v1 table.
    double v1Load[BLOCK] = {};
    static constexpr int MAX_EV = 64;
    int nEv = 0;
    Event ev[MAX_EV];
};

class DrivetrainSim {
public:
    void init(const DrivetrainParams& P, int gear0 = 0, double rpm0 = 800.0);
    void requestGear(int gear);              // -4..-1 reverse, 0 neutral, 1..8 (queued like Olvar.request)
    // motion: null = the chain moves its own vehicle
    void processBlock(const DriverInput& in, DrivetrainBlock& out, const Motion* motion = nullptr);
    // Cooling fan stage 1 / 2 for the auxiliaries' crank torque. Any thread; taken at the start of
    // the next processBlock (review v4). Give AuxSound::setFanStage the same stage.
    void setFanStage(int stage) { pendingFan_.store(stage == 2 ? 2 : 1); }
    int fanStage() const { return ch_.fanStage(); }
    // The clutch of the cooling fans in / out, as the stage. Give AuxInput::fanClutch the same.
    void setFans(bool in) { pendingFansIn_.store(in ? 1 : 0); }
    bool fansIn() const { return ch_.fansIn(); }
    const DrivetrainChain& chain() const { return ch_; }
    DrivetrainChain& chain() { return ch_; }
    int blockIndex() const { return b_; }
    const char* stateName() const;
    int gear() const { return gear_; }
    double gasFeeder() const { return feeder_; }
private:
    enum class St { Idle, Lever, Valve, Release, DogOut, Sync, DogIn, Bite, Engage };
    void olvarUpdate(double t, DrivetrainBlock& o);
    void emit(DrivetrainBlock& o, int sample, Ev e, double v);
    void engageNow(int gear);
    double syncOff() const, syncWindow() const;
    const DrivetrainParams* P_ = nullptr;
    DrivetrainChain ch_;
    bool following_ = false, mirrored_ = false;
    std::atomic<int> pendingFan_{0}, pendingFansIn_{-1};
    St state_ = St::Idle;
    double tState_ = 0, hyd_ = 1, sync_ = 0, dogReq_ = 0, dogRel_ = 0;
    int gear_ = 0, target_ = 0;
    bool reverseLever_ = false, detent_ = false, slide_ = false;
    int queue_[16] = {}; int qn_ = 0;
    double frac_[4] = {0, 0, 0, 0};
    double feeder_ = 0;            // gas feeder opening (D 656/21 p.45)
    // 10 Hz low pass of T_eng for the v1 load: 4 one-poles in a row (2026-12-18), the poles of
    // v1entry.engine._smooth (zero phase there, causal here; was a 2-pole Butterworth)
    OnePoleLP v1Lp_[4];
    bool v1LpFirst_ = true;
    Steer steerCmd_ = Steer::None;
    double cPrev_[NCMD] = {};
    bool first_ = true;
    int b_ = 0;
};

// ---- sound layer -------------------------------------------------------------
struct MeshTE {                     // gears.MeshTE (tables baked from numpy)
    int z1 = 1, z2 = 1;
    std::vector<double> profC, profS;   // a*cos(ph), a*sin(ph) per harmonic
    std::vector<double> p1, p2;
    double e[2] = {0, 0}, eph[2] = {0, 0};
    double var = 0;
    void load(const Json& j);
    // TE at mesh position u (teeth); withLoad adds |Ft|/k*var*contact_shape(u)
    double te(double u, double c1, double s1, double loadTerm) const;
};

// Causal running max / min over the last n samples (monotonic deque in a ring).
struct RunningExtreme {
    std::vector<double> v; std::vector<long long> i;
    int cap = 1, head = 0, len = 0; long long t = 0; bool isMax = true;
    void init(int n, bool max_) { cap = n + 1; v.assign(size_t(cap), 0.0); i.assign(size_t(cap), 0); isMax = max_; reset(); }
    void reset() { head = len = 0; t = 0; }
    double push(double x);
};

struct LoadedMesh {                 // gears.loaded_mesh_force, streaming
    MeshTE te;
    double z = 1, rRef = 1, k = 1;
    Biquad pair;                    // s^2/(s^2+2 zeta wn s+wn^2), bilinear
    double aS40 = 0, aS30 = 0, sT = 0, sF = 0;
    // Kv limit (gears.kv_limit, 2026-12-17): dynamic force <= (kvMax - 1) F_t + floor
    double kvMax = 1e9, floor = 50.0, aG = 0, g1 = 1, g2 = 1;
    RunningExtreme envMax, gMin;
    double lastGain = 1;            // diagnostics
    double tick(double u, double torqueRef, double mask);
    void init(const Json& mesh, const Json& teTab, double zeta, double kvMax_, double floor_);
    void reset() { pair.reset(); sT = sF = 0; g1 = g2 = 1; envMax.reset(); gMin.reset(); lastGain = 1; }
};

struct PlanetSet {                  // gears.planet_mesh_force, streaming
    int n = 0;
    LoadedMesh m[4];
    double share[4] = {1, 1, 1, 1}, ph[4] = {0, 0, 0, 0}, kappa = 3, norm = 1;
    void init(const Json& def, const Json& mesh, const Json& TE, double zeta, double kvMax, double floor);
    // u: mesh position of the reference planet (teeth), Tpp: torque per planet,
    // thC: carrier angle (rad)
    double tick(double u, double Tpp, double thC);
    void reset() { for (int i = 0; i < n; ++i) m[i].reset(); }
};

struct LooseGear {                  // gears.rattle_dof, streaming (4 sub-steps), along the pitch line
    MeshTE te;                      // prof_scale 0.4 table, no load term
    double drag = 3, k = 1e9, bl = 1.5e-4;
    int sub = 4;
    double x = 0, v = 0, sPrev = 0;
    int started = 0;
    bool follows = false;          // the pair carried the torque in the last sample
    // sDrv: path of the driving wheel's pitch circle (m), u: mesh position (teeth),
    // m, c, rg: inertia at the pitch circle (kg), contact damping and pitch radius of the loose side
    double tick(double sDrv, double u, double m, double c, double rg, double loaded);
    void reset() { started = 0; follows = false; x = v = sPrev = 0; }
};

struct FrictionNoise {              // friction.friction_force, streaming
    double aMacro = 0, macro = 0;
    Sos hp30;
    double s1 = 0, s2 = 0;
    double r = 1, mu = 1, rough = 0.12, stickV = 0.005;
    Rng rng;
    void init(double radius, double mu_, double rough_, uint64_t seed);
    double tick(double T, double slipV, double N);
    void reset();
};

class DrivetrainSound {
public:
    // CouplingL / CouplingR (2026-12-17): knocks of the barrel gear couplings of the
    // intermediate shafts, inner end, through the steering case (added at the end so
    // the old indices stay).
    enum Source { GearboxCase, SteeringCase, BrakeL, BrakeR, Linkage, Hydraulics, MainClutch,
                  FinalDriveL, FinalDriveR, HullFront, CouplingL, CouplingR, COUNT };
    static const char* sourceName(int s);
    void init(const DrivetrainParams& P, uint64_t seed = 7);
    void reset();
    // Adds nothing: writes samples [from, n) of out[s] (n = block.rec.n) for
    // every source s. Samples before `from` are left untouched (used to start
    // in the middle of a block). Events before `from` are ignored.
    void process(const DrivetrainBlock& blk, float* const* out, int from = 0);
    // Same as process() but double output (tests).
    void processD(const DrivetrainBlock& blk, double* const* out, int from = 0);
    // vehicle-frame position, m: common frame of tank_common/vehicle_frame.yaml
    // (X forward from road wheel 1, Y left from the hull centreline, Z up from the
    // ground; 2026-12-17, was Y = 0 at the left track)
    static void sourcePosition(int s, double xyz[3]);
    // API 6: force of the gearbox, steering gear and final drives on their hull mounts in the
    // last block [N] (after hull.mount_transfer; the input of the hull front plate). The interior
    // puts 0.25 of it into each point of paths.gearbox_mount_points.
    const double* mountForce() const { return mount_; }
    // Diagnostics: sum of squares of every force input point since the last
    // call with resetCount (names as render.DEBUG: "gearbox/mesh_1_2", ...).
    // Counting starts after `skip` samples (used to drop the lead-in).
    void forceStats(std::vector<std::pair<std::string, double>>& rms) const;
    // Optional per-sample dump of all force points (diagnostics only, allocates).
    void dumpForces(std::vector<std::vector<float>>* d) { fdump_ = d; }
    void countForcesAfter(long long skip) { fcSkip_ = skip; fcN_ = 0; std::fill(fcSum_, fcSum_ + 80, 0.0); }
private:
    std::vector<std::vector<float>>* fdump_ = nullptr;
    long long fcSkip_ = -1, fcSeen_ = 0, fcN_ = 0;
    double fcSum_[80] = {};
    enum GbIn { G_MESH1, G_MESH2, G_MESH3, G_MESH4, G_MESH5, G_MESH6, G_CHURN, G_DOG, G_SYNC, G_VALVE, G_FORK, G_MCL, G_N };
    enum StIn { S_BEVEL, S_PLANET_L, S_PLANET_R, S_CL0, S_CL1, S_CL2, S_CL3, S_PUMP, S_BMOUNT_L, S_BMOUNT_R, S_VALVE, S_N };
    enum EvBank { EB_GB_VALVE, EB_GB_FORK, EB_GB_SYNC, EB_GB_DOG, EB_ST_VALVE, EB_MC_RELEASE, EB_LK_LEVER, EB_LK_DETENT, EB_LK_STOP, EB_N };
    void placeEvent(const Event& e, int rel);
    const DrivetrainParams* P_ = nullptr;
    // geometry
    // OLVAR gear pairs 1-2, 3-4, 5-6, 7-8, 5-9, 8-10 (gearset.PAIRS), in constant mesh; what each
    // does per arrangement (gearset.PairState, index DrivetrainParams::at(arr))
    static constexpr int NPAIR = 6;
    struct PairState { double loaded = 0, cIn = 0, cOut = 0, torque = 0, looseM = 1, looseR = 1, looseC = 0; };
    PairState pair_[DrivetrainParams::NGEAR][NPAIR];
    double ifd_ = 1, ibev_ = 1, dogR_ = 0.054;
    double steerRing_ = 0.25, fdRing_ = 1;                       // ring gear torque per planet / shaft torque
    static constexpr int GLIDE = 3;
    double aGlide_ = 0, aSoft01_ = 0, soft_[NPAIR] = {}, cIn_[GLIDE][NPAIR] = {}, cOut_[GLIDE][NPAIR] = {}, thRef_[NPAIR] = {};
    bool pairsStarted_ = false;
    LoadedMesh mesh_[NPAIR], bevel_, fdSpur_[2];
    PlanetSet planet_[2], fdPlanet_[2];
    double boss_ = 1.0, rattleTr_ = 1.0, caseTr_ = 1.0, sideShare_ = 0.5, rCoupling_ = 0.07;
    Sos cplHp_[2], sideLp_[2];
    LooseGear loose_[NPAIR];
    // churn
    Biquad churnBp_; double churnNorm_ = 1, churnScale_ = 1; Rng churnRng_;
    Sos dogHp_;
    FrictionNoise sync_, stClutch_[4], brake_[2], mainClutch_;
    double stN_ = 1, stDrum_ = 1, stR_ = 1, brR_ = 1, mcR_ = 1;
    int pumpTeeth_ = 9; Rng pumpRng_;
    // hydraulics
    Sos oilBp_; double oilNorm_ = 1, aOil_ = 0, oilEnv_ = 0, hydPrev_ = 1, sfrPrev_ = 0, flowPrev_ = 0; Rng oilRng_;
    bool hydStarted_ = false;
    // hull
    Sos mountLp_; double mountTr_ = 0.35;
    // events
    struct EvDef { int bank; double F, tau; };
    EvDef evDef_[int(Ev::COUNT)];
    OverlapAdd evOla_[EB_N];
    Rng evRng_;
    std::vector<double> evScratch_;
    Sos slideBp_;
    // banks
    ModalBankMulti gearbox_, gearboxLever_, steering_, couplingB_[2], brakeB_[2], clutchB_, finalB_[2], sideB_[2],
                   hull_, linkage_;
    // scratch (one block)
    std::vector<double> buf_;         // [inputs][BLOCK]
    double* gb_[G_N]; double* stI_[S_N]; double* brk_[2]; double* mc_[2]; double* fd_[2][3]; double* lk_[3];
    double* cpl_[2]; double* side_[2];
    double* lkSum_; double* mount_; double* outD_[COUNT];
    bool started_ = false;
};

}  // namespace dt
}  // namespace tanksnd
