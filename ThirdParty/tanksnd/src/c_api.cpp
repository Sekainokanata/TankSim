// C interface: thin wrappers around the C++ classes (see tanksnd_c.h).
#include "tanksnd/tanksnd_c.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <memory>
#include <new>
#include <string>

#include "tanksnd/auxiliary.hpp"
#include "tanksnd/drivetrain.hpp"
#include "tanksnd/interior.hpp"
#include "tanksnd/weapons.hpp"
#include "tanksnd/engine_start.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/propagation.hpp"
#include "tanksnd/track.hpp"
#include "vehicle_mix.hpp"

using namespace tanksnd;

static_assert(TANKSND_BLOCK == BLOCK, "block size");
static_assert(int(TANKSND_SAMPLE_RATE) == int(FS), "sample rate");

struct tanksnd_data {
    Json track;
    EngineStartParams estart;
    dt::DrivetrainParams drive;
    auxil::AuxParams aux;
    bool hasProp = false, hasHull = false;
    PropagationParams prop;
    HullDirectivity hull;
    bool hasMix = false;
    Json mix;                    // data/vehicle_mix.json (API 6, vehicle_mix.cpp)
    Json surroundings;           // data/surroundings.json (echo.cpp), null without it
    GunData gun;                 // data/weapons.json, gun_shot.json, gun_shot.i16 (API 8)
    MgData coax;                 // data/coax.json, coax.i16 (API 11)
    MgData bowMg;                // data/bow_mg.json, bow_mg.i16 (API 15)
    TurnedTurretData turned;     // data/turned_turret.json, .i16 (API 12)
};
const EngineStartParams* tanksnd::dataStart(const tanksnd_data* d) { return d ? &d->estart : nullptr; }
const GunData* tanksnd::dataGun(const tanksnd_data* d) { return d && d->gun.loaded() ? &d->gun : nullptr; }
const MgData* tanksnd::dataCoax(const tanksnd_data* d) { return d && d->gun.loaded() && d->coax.loaded() ? &d->coax : nullptr; }
const MgData* tanksnd::dataBowMg(const tanksnd_data* d) { return d && d->gun.loaded() && d->bowMg.loaded() ? &d->bowMg : nullptr; }
const Json* tanksnd::dataSurroundings(const tanksnd_data* d) { return d && !d->surroundings.isNull() ? &d->surroundings : nullptr; }
const Json& tanksnd::dataTrack(const tanksnd_data* d) { return d->track; }
const Json* tanksnd::dataVehicleMix(const tanksnd_data* d) { return d && d->hasMix ? &d->mix : nullptr; }
struct tanksnd_track { TrackSide t; Suspension ground; };     // ground: what tanksnd_track_on_ground gave
struct tanksnd_engine_standin { EngineStandin e; EngineFrame f; };
struct tanksnd_intake { IntakeStartSound s; EngineFrame f; };
struct tanksnd_drivetrain {
    dt::DrivetrainSim sim;
    dt::DrivetrainSound snd;
    dt::DrivetrainBlock blk;
};
struct tanksnd_aux { auxil::AuxSound a; };
struct tanksnd_prop { PropagationPath p; const PropagationParams* P = nullptr; };
struct tanksnd_interior_bank { InteriorBank b; };
struct tanksnd_interior { InteriorAsync L; };

namespace {
void putErr(char* err, int len, const char* msg) {
    if (err && len > 0) std::snprintf(err, size_t(len), "%s", msg);
}
template <class T, class F> T* tryNew(char* err, int len, F&& fill) {
    try {
        auto p = std::make_unique<T>();
        fill(*p);
        return p.release();
    } catch (const std::exception& e) {
        putErr(err, len, e.what());
    } catch (...) {
        putErr(err, len, "unknown error");
    }
    return nullptr;
}
void toFrame(const tanksnd_engine_frame& c, EngineFrame& f) {
    const int n = c.n < 0 ? 0 : (c.n > BLOCK ? BLOCK : c.n);
    f.n = n;
    for (int k = 0; k < n; ++k) {
        f.rpm[k] = c.rpm[k]; f.throttle[k] = c.throttle[k];
        f.starterRpm[k] = c.starter_rpm[k]; f.starterTorque[k] = c.starter_torque[k];
        f.slipRpm[k] = c.slip_rpm[k]; f.starterCmd[k] = c.starter_cmd[k];
        for (int i = 0; i < 4; ++i) { f.mdotThrottle[i][k] = c.mdot_throttle[i][k]; f.pPlenum[i][k] = c.p_plenum[i][k]; }
        for (int i = 0; i < 2; ++i) f.mdotExhaustBank[i][k] = c.mdot_exhaust_bank[i][k];
    }
    f.nEv = c.n_ev < 0 ? 0 : (c.n_ev > 64 ? 64 : c.n_ev);
    for (int i = 0; i < f.nEv; ++i) { f.evSample[i] = c.ev_sample[i]; f.evCyl[i] = c.ev_cyl[i]; f.evFired[i] = c.ev_fired[i]; }
}
void fromFrame(const EngineFrame& f, tanksnd_engine_frame& c) {
    c.n = f.n;
    for (int k = 0; k < f.n; ++k) {
        c.rpm[k] = f.rpm[k]; c.throttle[k] = f.throttle[k];
        c.starter_rpm[k] = f.starterRpm[k]; c.starter_torque[k] = f.starterTorque[k];
        c.slip_rpm[k] = f.slipRpm[k]; c.starter_cmd[k] = f.starterCmd[k];
        for (int i = 0; i < 4; ++i) { c.mdot_throttle[i][k] = f.mdotThrottle[i][k]; c.p_plenum[i][k] = f.pPlenum[i][k]; }
        for (int i = 0; i < 2; ++i) c.mdot_exhaust_bank[i][k] = f.mdotExhaustBank[i][k];
    }
    c.n_ev = f.nEv;
    for (int i = 0; i < f.nEv; ++i) { c.ev_sample[i] = f.evSample[i]; c.ev_cyl[i] = f.evCyl[i]; c.ev_fired[i] = f.evFired[i]; }
}
bool fileExists(const std::string& p) { std::ifstream f(p); return bool(f); }
}  // namespace

extern "C" {

int tanksnd_api_version(void) { return TANKSND_API_VERSION; }

tanksnd_data* tanksnd_data_load(const char* dir, char* err, int len) {
    if (!dir) { putErr(err, len, "data_dir is NULL"); return nullptr; }
    const std::string d(dir);
    return tryNew<tanksnd_data>(err, len, [&](tanksnd_data& x) {
        x.track = Json::load(d + "/track.json");
        x.estart.load(Json::load(d + "/engine_start.json"));
        x.drive.load(Json::load(d + "/drivetrain.json"));
        x.aux.load(Json::load(d + "/auxiliary.json"));
        if (fileExists(d + "/propagation.json")) { x.prop.load(Json::load(d + "/propagation.json")); x.hasProp = true; }
        if (fileExists(d + "/vehicle_mix.json")) { x.mix = Json::load(d + "/vehicle_mix.json"); x.hasMix = true; }
        if (fileExists(d + "/hull.json")) { x.hull.load(Json::load(d + "/hull.json")); x.hasHull = true; }
        if (fileExists(d + "/surroundings.json")) x.surroundings = Json::load(d + "/surroundings.json");
        if (fileExists(d + "/weapons.json") && fileExists(d + "/gun_shot.json")) x.gun.load(d);
        if (fileExists(d + "/coax.json")) x.coax.load(d + "/coax");
        if (fileExists(d + "/bow_mg.json")) x.bowMg.load(d + "/bow_mg");
        if (fileExists(d + "/turned_turret.json")) x.turned.load(d);
    });
}
void tanksnd_data_free(tanksnd_data* d) { delete d; }

// ---- track
tanksnd_track* tanksnd_track_create(const tanksnd_data* d, int side, uint64_t seed) {
    if (!d) return nullptr;
    return tryNew<tanksnd_track>(nullptr, 0, [&](tanksnd_track& x) { x.t.init(d->track, side ? 1 : 0, seed); });
}
void tanksnd_track_destroy(tanksnd_track* t) { delete t; }
int tanksnd_track_source_count(void) { return TrackSide::COUNT; }
const char* tanksnd_track_source_name(int s) { return (s >= 0 && s < TrackSide::COUNT) ? TrackSide::sourceName(s) : ""; }
void tanksnd_track_source_position(const tanksnd_track* t, int s, double xyz[3]) {
    auto p = t->t.sourcePosition(s);
    xyz[0] = p[0]; xyz[1] = p[1]; xyz[2] = p[2];
}
int tanksnd_track_latency(void) { return TrackSide::LATENCY; }
void tanksnd_track_set_ground(tanksnd_track* t, int g) { t->t.setGround(Ground(g < 0 ? 0 : (g > 3 ? 3 : g))); }
void tanksnd_track_set_grouped(tanksnd_track* t, int on) { t->t.setGrouped(on != 0); }
void tanksnd_track_process(tanksnd_track* t, const double* speed, const double* const* road, int n, float* const* out) {
    TrackInput in;
    in.speed = speed;
    if (road) for (int i = 0; i < 8; ++i) in.road[i] = road[i];
    t->t.process(in, n, out);
}
const double* tanksnd_track_station_force(const tanksnd_track* t, int station) {
    return (t && station >= 0 && station < 8) ? t->t.stationForce(station) : nullptr;
}
const double* tanksnd_track_sprocket_force(const tanksnd_track* t) { return t ? t->t.sprocketForce() : nullptr; }
const double* tanksnd_track_hull_force(const tanksnd_track* t, int place) {
    return (t && place >= 0 && place < 10) ? t->t.hullForce(place) : nullptr;
}
void tanksnd_track_on_ground(tanksnd_track* t, const double* slide, const double* end_force, const double* hit) {
    if (slide) std::copy_n(slide, 8, t->ground.slide);
    if (end_force) std::copy_n(end_force, 2, t->ground.endForce);
    if (hit) std::copy_n(hit, 10, t->ground.hit);
}

// ---- engine stand-in
tanksnd_engine_standin* tanksnd_engine_standin_create(const tanksnd_data* d, uint64_t seed, double rpm0, double warm) {
    if (!d) return nullptr;
    return tryNew<tanksnd_engine_standin>(nullptr, 0, [&](tanksnd_engine_standin& x) {
        x.e.init(d->estart, seed, rpm0 * 2 * PI / 60, 0.0, warm, nullptr);
    });
}
void tanksnd_engine_standin_destroy(tanksnd_engine_standin* e) { delete e; }
void tanksnd_engine_standin_process(tanksnd_engine_standin* e, const double* thr, const int* st, const int* ign,
                                    const double* tgt, int n, tanksnd_engine_frame* out) {
    e->e.process(thr, st, ign, tgt, n, e->f);
    fromFrame(e->f, *out);
}
double tanksnd_engine_standin_rpm(const tanksnd_engine_standin* e) { return e->e.rpm(); }

// ---- intake / starter
tanksnd_intake* tanksnd_intake_create(const tanksnd_data* d, int kind, uint64_t seed) {
    if (!d) return nullptr;
    return tryNew<tanksnd_intake>(nullptr, 0, [&](tanksnd_intake& x) {
        x.s.init(d->estart, kind == TANKSND_STARTER_KIND_INERTIA ? IntakeStartSound::Inertia : IntakeStartSound::Electric, seed);
    });
}
void tanksnd_intake_destroy(tanksnd_intake* s) { delete s; }
int tanksnd_intake_source_count(void) { return IntakeStartSound::COUNT; }
const char* tanksnd_intake_source_name(int s) {
    return (s >= 0 && s < IntakeStartSound::COUNT) ? IntakeStartSound::sourceName(s) : "";
}
void tanksnd_intake_source_position(int s, double xyz[3]) {
    auto p = IntakeStartSound::sourcePosition(s);
    xyz[0] = p[0]; xyz[1] = p[1]; xyz[2] = p[2];
}
void tanksnd_intake_process(tanksnd_intake* s, const tanksnd_engine_frame* f, float* const* out) {
    toFrame(*f, s->f);
    s->s.process(s->f, out);
}

// ---- drivetrain
tanksnd_drivetrain* tanksnd_drivetrain_create(const tanksnd_data* d, int gear0, double rpm0, uint64_t seed) {
    if (!d) return nullptr;
    return tryNew<tanksnd_drivetrain>(nullptr, 0, [&](tanksnd_drivetrain& x) {
        x.sim.init(d->drive, gear0, rpm0);
        x.snd.init(d->drive, seed);
    });
}
void tanksnd_drivetrain_destroy(tanksnd_drivetrain* t) { delete t; }
int tanksnd_drivetrain_source_count(void) { return dt::DrivetrainSound::COUNT; }
const char* tanksnd_drivetrain_source_name(int s) {
    return (s >= 0 && s < dt::DrivetrainSound::COUNT) ? dt::DrivetrainSound::sourceName(s) : "";
}
void tanksnd_drivetrain_source_position(int s, double xyz[3]) { dt::DrivetrainSound::sourcePosition(s, xyz); }
void tanksnd_drivetrain_request_gear(tanksnd_drivetrain* t, int g) { t->sim.requestGear(g); }
void tanksnd_drivetrain_set_fan_stage(tanksnd_drivetrain* t, int stage) { if (t) t->sim.setFanStage(stage); }
int tanksnd_drivetrain_fan_stage(const tanksnd_drivetrain* t) { return t ? t->sim.fanStage() : 0; }
void tanksnd_drivetrain_set_fans(tanksnd_drivetrain* t, int on) { if (t) t->sim.setFans(on != 0); }
int tanksnd_drivetrain_fans(const tanksnd_drivetrain* t) { return t && t->sim.fansIn(); }
double tanksnd_drivetrain_fan_speed(const tanksnd_drivetrain* t) { return t ? t->sim.chain().fans().w : 0; }
double tanksnd_drivetrain_fan_load(const tanksnd_drivetrain* t) { return t ? t->sim.chain().fanLoad() : 0; }
void tanksnd_track_process_follow(tanksnd_track* t, const double* speed, const double* rise, const double* rate, const double* load,
                                  const double* stop_force, int jump, int n, float* const* out) {
    Suspension u;
    for (size_t i = 0; i < 8; ++i) { u.rise[i] = rise[i]; u.rate[i] = rate[i]; u.load[i] = load[i]; u.stopForce[i] = stop_force[i]; }
    u.jump = jump != 0;
    std::copy_n(t->ground.slide, 8, u.slide); std::copy_n(t->ground.endForce, 2, u.endForce); std::copy_n(t->ground.hit, 10, u.hit);
    t->ground = Suspension();
    TrackInput in;
    in.speed = speed;
    in.suspension = &u;
    t->t.process(in, n, out);
}
void tanksnd_drivetrain_process(tanksnd_drivetrain* t, const tanksnd_driver_input* c, float* const* out) {
    tanksnd_drivetrain_process_follow(t, c, nullptr, out);
}
void tanksnd_drivetrain_process_follow(tanksnd_drivetrain* t, const tanksnd_driver_input* c, const tanksnd_drivetrain_motion* m,
                                       float* const* out) {
    dt::DriverInput in;
    in.throttle = c->throttle; in.pedal = c->clutch_pedal; in.brakeL = c->brake_l; in.brakeR = c->brake_r;
    switch (c->steer) {
        case TANKSND_STEER_RB: in.steer = dt::Steer::RB; break;
        case TANKSND_STEER_LB: in.steer = dt::Steer::LB; break;
        case TANKSND_STEER_RC: in.steer = dt::Steer::RC; break;
        case TANKSND_STEER_LC: in.steer = dt::Steer::LC; break;
        default: in.steer = dt::Steer::None;
    }
    dt::Motion motion;
    if (m) {
        motion.crank = m->crank; motion.sprocket[0] = m->sprocket[0]; motion.sprocket[1] = m->sprocket[1];
        motion.gear = m->gear; motion.jump = m->jump != 0;
    }
    t->sim.processBlock(in, t->blk, m ? &motion : nullptr);
    t->snd.process(t->blk, out);
}
int tanksnd_drivetrain_gear(const tanksnd_drivetrain* t) { return t->blk.gear; }
const double* tanksnd_drivetrain_engine_omega(const tanksnd_drivetrain* t) { return t->blk.rec.v[dt::R_W0]; }
const double* tanksnd_drivetrain_vehicle_speed(const tanksnd_drivetrain* t) { return t->blk.rec.v[dt::R_VX]; }
const double* tanksnd_drivetrain_yaw_rate(const tanksnd_drivetrain* t) { return t->blk.rec.v[dt::R_WPSI]; }
const double* tanksnd_drivetrain_v1_load(const tanksnd_drivetrain* t) { return t->blk.v1Load; }
const double* tanksnd_drivetrain_propshaft_torque(const tanksnd_drivetrain* t) { return t->blk.rec.v[dt::R_T_PS]; }
const double* tanksnd_drivetrain_engine_torque(const tanksnd_drivetrain* t) { return t->blk.rec.v[dt::R_T_ENG]; }
const double* tanksnd_drivetrain_mount_force(const tanksnd_drivetrain* t) { return t->snd.mountForce(); }
double tanksnd_drivetrain_track_pull(const tanksnd_drivetrain* t, int side) {
    double f = 0;
    for (int k = 0; k < BLOCK; ++k) f += t->blk.rec.v[side ? dt::R_F_R : dt::R_F_L][k];
    return f / BLOCK;
}
int tanksnd_drivetrain_event_count(const tanksnd_drivetrain* t) { return t->blk.nEv; }
void tanksnd_drivetrain_event(const tanksnd_drivetrain* t, int i, int* sample, const char** name, double* value) {
    if (i < 0 || i >= t->blk.nEv) { if (sample) *sample = -1; if (name) *name = ""; if (value) *value = 0; return; }
    const dt::Event& e = t->blk.ev[i];
    if (sample) *sample = e.sample;
    if (name) *name = dt::evName(e.type);
    if (value) *value = e.value;
}

// ---- auxiliaries
tanksnd_aux* tanksnd_aux_create(const tanksnd_data* d, int parts, int stage, uint64_t seed) {
    if (!d) return nullptr;
    return tryNew<tanksnd_aux>(nullptr, 0, [&](tanksnd_aux& x) { x.a.init(d->aux, parts, stage, seed); });
}
void tanksnd_aux_destroy(tanksnd_aux* a) { delete a; }
int tanksnd_aux_source_count(void) { return auxil::AuxSound::COUNT; }
const char* tanksnd_aux_source_name(int s) {
    return (s >= 0 && s < auxil::AuxSound::COUNT) ? auxil::AuxSound::sourceName(s) : "";
}
void tanksnd_aux_source_position(const tanksnd_aux* a, int s, double xyz[3]) { a->a.sourcePosition(s, xyz); }
void tanksnd_aux_set_fan_stage(tanksnd_aux* a, int stage) { if (a) a->a.setFanStage(stage); }
int tanksnd_aux_fan_stage(const tanksnd_aux* a) { return a ? a->a.fanStage() : 0; }
void tanksnd_aux_process(tanksnd_aux* a, const tanksnd_aux_input* c, float* const* out) {
    auxil::AuxInput in;
    in.engineRadPerSec = c->engine_rad_per_sec;
    in.fanClutch[0] = c->fan_clutch[0]; in.fanClutch[1] = c->fan_clutch[1];
    in.pedal = c->pedal; in.manual = c->manual; in.handAngle = c->hand_angle;
    in.nPin = c->n_pin < 0 ? 0 : (c->n_pin > 4 ? 4 : c->n_pin);
    for (int i = 0; i < in.nPin; ++i) {
        in.pin[i].sample = c->pin_sample[i];
        in.pin[i].kind = c->pin_kind[i] == TANKSND_PIN_SNAP ? auxil::AuxInput::Snap : auxil::AuxInput::Release;
    }
    in.smokeFan = c->smoke_fan;
    in.turretAzimuth = c->turret_azimuth;
    a->a.process(in, out);
}

// ---- propagation
void tanksnd_prop_env_default(tanksnd_prop_env* e) {
    if (!e) return;
    std::memset(e, 0, sizeof(*e));
    e->temp_c = 15; e->rh = 70; e->p_kpa = 101.325;
    e->ground = TANKSND_PROP_GROUND_GRASS; e->body_screen = 1; e->reflection = 1;
}
tanksnd_prop* tanksnd_prop_create(const tanksnd_data* d, const double pos[3], int kind, double maxDelay) {
    if (!d || !d->hasProp || !pos) return nullptr;
    return tryNew<tanksnd_prop>(nullptr, 0, [&](tanksnd_prop& x) {
        const char* k = kind == TANKSND_PROP_EXHAUST ? "exhaust" : kind == TANKSND_PROP_GRILLE ? "grille" : "omni";
        x.P = &d->prop;
        x.p.init(d->prop, {pos[0], pos[1], pos[2]}, k, maxDelay > 0 ? maxDelay : 3.0);
    });
}
void tanksnd_prop_destroy(tanksnd_prop* p) { delete p; }
int tanksnd_prop_latency(void) { return prop::LATENCY; }
void tanksnd_prop_set_env(tanksnd_prop* p, const tanksnd_prop_env* e) {
    if (!p || !e) return;
    static const char* names[6] = {"concrete", "gravel", "soil", "mud", "grass", "snow"};
    PropagationEnv v;
    v.tempC = e->temp_c; v.rh = e->rh; v.pKpa = e->p_kpa;
    const int g = e->ground < 0 ? 0 : (e->ground > 5 ? 5 : e->ground);
    v.ground = std::max(0, p->P->groundIndex(names[g]));
    v.bodyScreen = e->body_screen != 0; v.reflection = e->reflection != 0;
    const int nw = e->n_walls < 0 ? 0 : (e->n_walls > TANKSND_PROP_MAX_WALLS ? TANKSND_PROP_MAX_WALLS : e->n_walls);
    for (int i = 0; i < nw; ++i) v.walls.push_back({e->walls[i][0], e->walls[i][1], e->walls[i][2], e->walls[i][3], e->walls[i][4]});
    p->p.setEnvironment(v);
}
void tanksnd_prop_set_position(tanksnd_prop* p, const double q[3]) { p->p.setPosition({q[0], q[1], q[2]}); }
void tanksnd_prop_set_front(tanksnd_prop* p, double x) { p->p.setHullFront(x); }
void tanksnd_prop_set_terrain(tanksnd_prop* p, const float* heights, int n) { p->p.setTerrain(heights, n); }
void tanksnd_prop_set_minimum_phase(tanksnd_prop* p, int on) { p->p.setMinimumPhase(on != 0); }
void tanksnd_prop_reset(tanksnd_prop* p, const double pose[3], const double lis[3]) {
    VehiclePose v; v.x = pose[0]; v.y = pose[1]; v.yaw = pose[2];
    p->p.reset(v, {lis[0], lis[1], lis[2]});
}
void tanksnd_prop_process(tanksnd_prop* p, const float* dry, int n, const double pose[3], const double lis[3], float* out) {
    VehiclePose v; v.x = pose[0]; v.y = pose[1]; v.yaw = pose[2];
    p->p.process(dry, n, v, {lis[0], lis[1], lis[2]}, out);
}
double tanksnd_prop_distance(const tanksnd_prop* p) { return p->p.lastDistance(); }
double tanksnd_prop_delay(const tanksnd_prop* p) { return p->p.lastDelayS(); }

// ---- hull directivity
int tanksnd_hull_source_index(const tanksnd_data* d, const char* name) {
    return (d && d->hasHull && name) ? d->hull.sourceIndex(name) : -1;
}
static bool hullOk(const tanksnd_data* d, int s) { return d && d->hasHull && s >= 0 && s < d->hull.sourceCount(); }
void tanksnd_hull_source_position(const tanksnd_data* d, int s, double t, double xyz[3]) {
    if (!hullOk(d, s)) { xyz[0] = xyz[1] = xyz[2] = 0; return; }
    auto p = d->hull.sourcePosition(s, t);
    xyz[0] = p[0]; xyz[1] = p[1]; xyz[2] = p[2];
}
int tanksnd_hull_band_count(const tanksnd_data* d) { return (d && d->hasHull) ? d->hull.bandCount() : 0; }
double tanksnd_hull_band_hz(const tanksnd_data* d, int b) {
    return (d && d->hasHull && b >= 0 && b < d->hull.bandCount()) ? d->hull.bandHz(b) : 0.0;
}
void tanksnd_hull_band_db(const tanksnd_data* d, int s, const double L[3], double t, double* out) {
    if (!hullOk(d, s)) return;
    d->hull.bandDb(s, {L[0], L[1], L[2]}, t, out);
}
void tanksnd_prop_set_hull(tanksnd_prop* p, const tanksnd_data* d, int s, double lo, double hi) {
    if (!p) return;
    if (lo <= 0 || hi <= lo) { lo = 250.0; hi = 500.0; }
    p->p.setHull(hullOk(d, s) ? &d->hull : nullptr, s, lo, hi);
}
void tanksnd_prop_set_turret(tanksnd_prop* p, double t) { if (p) p->p.setTurretDeg(t); }

}  // extern "C"

// ---------------------------------------------------------------- interior
tanksnd_interior_bank* tanksnd_interior_bank_load(const char* dir, const char* crew, const char* const* states,
                                                  int n, char* err, int len) {
    if (!dir || !crew) { putErr(err, len, "dir and crew are required"); return nullptr; }
    return tryNew<tanksnd_interior_bank>(err, len, [&](tanksnd_interior_bank& x) {
        std::vector<std::string> st;
        for (int i = 0; states && i < n; ++i) if (states[i]) st.push_back(states[i]);
        x.b.load(dir, crew, st);
    });
}
void tanksnd_interior_bank_free(tanksnd_interior_bank* b) { delete b; }
int tanksnd_interior_rep_count(const tanksnd_interior_bank* b) { return b ? b->b.repCount() : 0; }
const char* tanksnd_interior_rep_id(const tanksnd_interior_bank* b, int r) {
    return b && r >= 0 && r < b->b.repCount() ? b->b.repId(r).c_str() : "";
}
int tanksnd_interior_rep_for_source(const tanksnd_interior_bank* b, const char* s) {
    return b && s ? b->b.repForSource(s) : -1;
}
int tanksnd_interior_state_index(const tanksnd_interior_bank* b, const char* s) {
    return b && s ? b->b.stateIndex(s) : -1;
}
tanksnd_interior* tanksnd_interior_create(const tanksnd_interior_bank* b, int state) {
    return tanksnd_interior_create_crews(&b, 1, 0, state, 0);
}
tanksnd_interior* tanksnd_interior_create_crews(const tanksnd_interior_bank* const* banks, int n, int crew, int state,
                                                int flags) {
    if (!banks || n < 1 || n > InteriorListener::MAX_CREW) return nullptr;
    const InteriorBank* bk[InteriorListener::MAX_CREW];
    for (int i = 0; i < n; ++i) { if (!banks[i]) return nullptr; bk[i] = &banks[i]->b; }
    return tryNew<tanksnd_interior>(nullptr, 0, [&](tanksnd_interior& x) {
        x.L.init(bk, n, crew, state, (flags & TANKSND_INTERIOR_THREAD) != 0);
    });
}
void tanksnd_interior_destroy(tanksnd_interior* L) { delete L; }
void tanksnd_interior_reset(tanksnd_interior* L) { if (L) L->L.reset(); }
void tanksnd_interior_set_state(tanksnd_interior* L, int s, double f) { if (L) L->L.setState(s, f > 0 ? f : 0.3); }
void tanksnd_interior_set_crew(tanksnd_interior* L, int c, double f) { if (L) L->L.setCrew(c, f > 0 ? f : 0.3); }
int tanksnd_interior_crew(const tanksnd_interior* L) { return L ? L->L.crew() : -1; }
int tanksnd_interior_fading(const tanksnd_interior* L) { return L && L->L.fading() ? 1 : 0; }
int tanksnd_interior_latency_blocks(const tanksnd_interior* L) { return L ? L->L.latencyBlocks() : 0; }
long tanksnd_interior_overruns(const tanksnd_interior* L) { return L ? L->L.overruns() : 0; }
void tanksnd_interior_set_headset(tanksnd_interior* L, int on, uint64_t seed, int hiss) {
    if (L) L->L.setHeadset(on != 0, seed, hiss != 0);
}
int tanksnd_interior_set_turning(tanksnd_interior* L, const tanksnd_data* d) {
    return L && d && d->turned.loaded() && L->L.setTurning(d->turned) ? 1 : 0;
}
void tanksnd_interior_set_turret(tanksnd_interior* L, double a) { if (L) L->L.setTurret(a); }
void tanksnd_interior_add_input(tanksnd_interior* L, int rep, const float* x, float g) {
    if (L && x) L->L.addInput(rep, x, g);
}
void tanksnd_interior_render(tanksnd_interior* L, float* l, float* r) { if (L && l && r) L->L.render(l, r); }

// ---- weapons
struct tanksnd_weapons {
    tanksnd::weap::Weapons w;
    tanksnd::weap::Shot shot;
    bool has = false;
};
tanksnd_weapons* tanksnd_weapons_load(const char* path, char* err, int len) {
    if (!path) { putErr(err, len, "path is required"); return nullptr; }
    return tryNew<tanksnd_weapons>(err, len, [&](tanksnd_weapons& x) { x.w.load(tanksnd::Json::load(path)); });
}
void tanksnd_weapons_free(tanksnd_weapons* w) { delete w; }
int tanksnd_weapons_ammo_index(const tanksnd_weapons* w, const char* name) {
    return w && name ? w->w.ammoIndex(name) : -1;
}
void tanksnd_weapons_muzzle(const tanksnd_weapons* w, double xyz[3]) {
    for (int i = 0; i < 3; ++i) xyz[i] = w ? w->w.muzzle()[size_t(i)] : 0.0;
}
int tanksnd_weapons_shot(tanksnd_weapons* w, int a, const double m[3], const double b[3], const double L[3],
                         double t, tanksnd_shot_info* info) {
    if (!w || a < 0 || a >= w->w.ammoCount() || !m || !b || !L) return 0;
    w->shot = w->w.mainGunShot(a, {m[0], m[1], m[2]}, {b[0], b[1], b[2]}, {L[0], L[1], L[2]}, t);
    w->has = true;
    if (info) {
        const auto& s = w->shot;
        info->events = s.count;
        info->r_m = s.rBlast; info->t_blast_s = s.tBlast;
        info->blast_peak_pa = s.blast.peakPa; info->blast_T_s = s.blast.T; info->blast_dir_db = s.blast.dirDb;
        info->r_handoff_m = s.blast.rHandoff;
        info->has_shock = s.shock.valid ? 1 : 0;
        info->t_shock_s = t + s.shock.tArr; info->shock_dp_pa = s.shock.dp; info->shock_T_s = s.shock.T;
        info->shock_mach = s.shock.M; info->shock_b_m = s.shock.b;
        double e = 0;
        for (int i = 0; i < s.count; ++i) e = std::max(e, s.ev[i].tStart + s.ev[i].segDur);
        info->t_end_s = e;
    }
    return 1;
}
int tanksnd_weapons_event(const tanksnd_weapons* w, int i, int* kind, double* t0, double* r) {
    if (!w || !w->has || i < 0 || i >= w->shot.count) return 0;
    if (kind) *kind = w->shot.ev[i].kind;
    if (t0) *t0 = w->shot.ev[i].tStart;
    if (r) *r = w->shot.ev[i].r;
    return 1;
}
void tanksnd_weapons_render(tanksnd_weapons* w, int event, float* out, int n, double tb, float gain) {
    if (!w || !w->has || !out || n <= 0) return;
    for (int i = 0; i < w->shot.count; ++i) {
        if (event >= 0 && i != event) continue;
        tanksnd::weap::Event e = w->shot.ev[i];
        e.tStart -= tb;
        w->w.render(e, out, n, gain);
    }
}
void tanksnd_weapons_recoil(const tanksnd_weapons* w, int a, tanksnd_recoil_info* o) {
    if (!w || !o || a < 0 || a >= w->w.ammoCount()) return;
    auto r = w->w.recoil(a);
    o->v_recoil = r.vRecoil; o->max_x_m = r.maxX; o->t_recoil_end_s = r.tRecoilEnd;
    o->t_battery_s = r.tBattery; o->v_battery = r.vBattery;
}
