// Weapon events (design doc 7.1 / 7.2), ported from tank_weapon_sound/wsound
// (blast.py, shock.py, dsp.bl_event, gunmech.recoil_sim). Parameters come from
// data/weapons.json (tools/bake_weapons.py = params/weapon.yaml as wsound.params
// resolves it, plus the decimation filter of bl_event).
//
// What is here (exterior, deterministic):
//   muzzle blast   Kinney & Graham peak / duration scaled by direction-weighted energy,
//                  hand-off to 1/r at 1 % of p0, weak-shock stretch, Friedlander with rise,
//                  arrival time from the shock Mach number (blast.py)
//   precursor      the air column ahead of the projectile, mg34 directivity table,
//                  arriving precursor_lead * min(1, 10 / r) before the blast (render.add_blast)
//   shock wave     RK4 trajectory with Cd(M), Mach-cone emission point, Whitham N-wave (shock.py)
//   recoil         gunmech.recoil_sim (recoil stroke, run-out, time in battery)
// Each event is drawn band-limited exactly as dsp.bl_event: sampled at 16 x 48 kHz,
// decimated with the same 321-tap Kaiser filter as scipy.signal.resample_poly.
// The output is dry pressure at the listener (Pa), direct path only: air absorption,
// ground, head and room come from the propagation chain (tanksnd::Propagation, Steam Audio).
//
// Not here (still Python only, see INTEGRATION.md): gun mechanics modal bodies, armour,
// MG34 mechanics, muzzle jet noise, the interior mixes. Their baked one-shots
// (tank_weapon_sound out/interior_sources.json) go through the interior convolver.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "tanksnd/json.hpp"

namespace tanksnd {
namespace weap {

using Vec3 = std::array<double, 3>;

struct EnergyBudget {
    double E_chem = 0, E_projectile = 0, E_heat = 0, E_rest = 0, E_blast = 0, E_precursor = 0, r_star_doc = 0;
};

struct Ammo {
    std::string name;
    double projectileMass = 0, chargeMass = 0, v0 = 0, length = 0, cdScale = 1;
};

struct BlastInfo {             // blast.muzzle_event info
    double peakPa = 0, T = 0, dirDb = 0, rHandoff = 0, rise = 0, Edir = 0;
};

struct ShockInfo {             // shock.arrival + whitham
    bool valid = false;
    double tEmit = 0, tArr = 0, M = 0, rRay = 0, b = 0, dp = 0, T = 0, tau = 0;
    Vec3 xEmit{{0, 0, 0}}, dir{{0, 0, 0}};
};

struct RecoilSummary {         // gunmech.recoil_sim scalars
    double vRecoil = 0, Efree = 0, Erecoil = 0, Fbuffer = 0, Frec0 = 0, tRecoilEnd = 0;
    double tBattery = -1, vBattery = -1, Ifree = 0, maxX = 0;
};

// One drawable event. kind 0 blast, 1 precursor, 2 shock. The waveform starts
// (its t = 0) at tStart seconds; segDur is the length bl_event draws.
struct Event {
    int kind = 0;
    double tStart = 0, segDur = 0;
    double a = 0, T = 0, tau = 0;        // blast: peak, duration, rise; shock: dp, T, tau
    double t0 = 0;                       // shock: N-wave offset 3 tau
    double r = 0;                        // path length (for a 1/r source equivalent)
    double eval(double t) const;         // pressure (Pa) at t from tStart
};

struct Shot {
    int count = 0;
    Event ev[3];
    BlastInfo blast, precursor;
    ShockInfo shock;
    double rBlast = 0, tBlast = 0;       // listener distance and blast arrival (s after the shot)
};

class Weapons {
public:
    static constexpr int FS = 48000;
    void load(const Json& root);         // data/weapons.json
    bool loaded() const { return !fir_.empty(); }
    void useMg34();                      // after load: fires the rounds of the MG 34 instead (ammo 0)
    double mg34(const char* key) const { return P("mg34", key); }

    // parameters
    double p0() const { return p0_; }
    double c() const { return c_; }
    int ammoIndex(const std::string& name) const;   // -1 if unknown
    const Ammo& ammo(int i) const { return ammo_[size_t(i)]; }
    int ammoCount() const { return int(ammo_.size()); }
    const Vec3& muzzle() const { return muzzle_; }  // vehicle frame, turret 0
    double calibre() const { return calibre_; }

    // blast.py
    EnergyBudget energyBudget(int ammo) const;
    double kinneyRatio(double Z) const;
    double kinneyTd(double Z) const;
    void peakAndDuration(double r, double E, double& Pk, double& T) const;
    double handoffRadius(double E) const;
    enum Table { BLAST = 0, MG34 = 1 };
    double directivityDb(double cosTheta, double sinElev, int table) const;
    static void directionTerms(const Vec3& src, const Vec3& bore, const Vec3& dest, double& c, double& sEl, double& r);
    double riseTime(double dp) const;
    BlastInfo muzzleEvent(double E, double r, double cosTheta, double sinElev, int table) const;
    BlastInfo blastAt(double E, double r) const;     // of an explosion that is the same all round
    double arrivalTime(double r, double Edir) const;

    // shock.py: trajectory into the internal buffer (no allocation after load)
    // heard: only as far as shockAt needs it for this place
    void fly(const Vec3& muzzle, const Vec3& dir, int ammo, const Vec3* heard = nullptr);
    int trajectorySize() const { return nTraj_; }
    const Vec3& trajX(int i) const { return tx_[size_t(i)]; }
    ShockInfo shockAt(const Vec3& L) const;          // arrival + whitham on the last fly()

    // gunmech.recoil_sim (summary only)
    RecoilSummary recoil(int ammo, double tEnd = 2.0) const;

    // the main gun shot heard at listener L (vehicle frame, m): blast, precursor, shock.
    // bore: unit gun axis. Times are seconds after tShot. Runs fly() as far as it matters for L.
    Shot mainGunShot(int ammo, const Vec3& muzzle, const Vec3& bore, const Vec3& L, double tShot);

    // dsp.bl_event: draw one event into out[0..n) (added), sample 0 = time 0 s.
    // Uses the internal oversampled buffer: events up to maxSegSeconds() long.
    void render(const Event& e, float* out, int n, double gain = 1.0);
    double maxSegSeconds() const { return maxSeg_; }

private:
    double P(const char* sec, const char* key) const;
    const Json* raw_ = nullptr;
    Json root_;
    double p0_ = 101325, rho_ = 1.225, c_ = 340.3, gamma_ = 1.4;
    double eTnt_ = 4.184e6, handoff_ = 0.01, lead_ = 0.0006, riseRef_ = 2e-6, lobe_ = 0.75;
    double propE_ = 3.6e6, heatFrac_ = 0.18, blastFrac_ = 0.8;
    bool stretch_ = true;
    double calibre_ = 0.088, tube_ = 4.93;
    struct Gun { double m, gasF, share0, s, Frec0, kc, tb, vro, rob, vbat; } gun_{};
    Vec3 muzzle_{{0, 0, 0}};
    std::vector<Ammo> ammo_;
    // directivity tables: [table] theta, db, vertical db (may be empty)
    std::vector<double> dTh_[2], dDb_[2], dDv_[2];
    double norm_[2] = {0, 0};
    // shock
    double whK_ = 0.53, durK_ = 1.82, bMin_ = 1.0, g_ = 9.81;
    std::vector<double> cdM_, cdV_;
    double trajD_ = 0, trajL_ = 0;
    int nTraj_ = 0;
    std::vector<double> tt_, ts_;
    std::vector<Vec3> tx_;
    // bl_event
    int os_ = 16, centre_ = 160;
    std::vector<double> fir_, hi_;
    double maxSeg_ = 1.0;
    double tableDb(int table, int which, double th) const;
    double lin(double th, double s2, int table) const;
    double cd(double M, double scale) const;
};

}  // namespace weap
}  // namespace tanksnd
