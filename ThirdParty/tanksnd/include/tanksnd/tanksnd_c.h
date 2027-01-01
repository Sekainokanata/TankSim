/*
 * tanksnd C interface (for a UE plugin or any other host).
 *
 * Everything runs at TANKSND_SAMPLE_RATE in blocks of TANKSND_BLOCK samples.
 * Every source writes mono pressure at 1 m from its emitter [Pa*m] as float.
 * The host places each source at its emitter position (hull coordinates:
 * x forward, y left, z up, metres; see the *_source_position functions),
 * applies distance, air absorption, ground, Doppler and so on, and mixes.
 *
 * Threads: *_create / *_destroy allocate and may throw internally (errors
 * are returned as NULL plus a message); call them off the audio thread.
 * *_process never allocates, locks or does I/O and is safe on the audio
 * thread. One handle must only be used by one thread at a time.
 *
 * Inputs that are "per sample" are arrays of TANKSND_BLOCK doubles for the
 * current block. A NULL optional input means its default.
 */
#ifndef TANKSND_C_H
#define TANKSND_C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TANKSND_SAMPLE_RATE 48000
#define TANKSND_BLOCK 256
#define TANKSND_API_VERSION 20  /* 20 (2027-01-01): the clutch of the cooling fans (tanksnd_vehicle_set_fans);
                                 * 19 (2026-12-31): the squeal comes and goes (data squeal.patch_*, no new function);
                                 * 18 (2026-12-30): the squeal of the tracks (tanksnd_vehicle_set_squeal);
                                 * 17 (2026-12-30): slopes and hills between source and listener (tanksnd_*_set_terrain);
                                 * 16 (2026-12-30): the start by hand (tanksnd_vehicle_engine);
                                 * 15 (2026-12-30): the machine gun in the hull's front plate (tanksnd_vehicle_bow_mg);
                                 * 14 (2026-12-24): where the projectiles arrive (tanksnd_vehicle_hit) and the change of the
                                      machine gun's belt (tanksnd_vehicle_coax_belt);
                                 * 13 (2026-12-24): the auxiliaries as a step of their own (tanksnd_vehicle_auxiliaries);
                                   12 (2026-12-24): the track on the ground (tanksnd_track_on_ground, three more
                                      values in tanksnd_vehicle_motion) and the turned turret inside
                                      (tanksnd_interior_set_turret);
                                   11 (2026-12-24): the coaxial machine gun (tanksnd_vehicle_coax);
                                 * 10 (2026-12-24): echoes of the shot from data/surroundings.json, tanksnd_prop_set_minimum_phase;
                                 * 9 (2026-12-23): engine off and started by the electric starter (tanksnd_vehicle_engine);
                                 * 8 (2026-12-23): the main gun fired from the vehicle (tanksnd_vehicle_fire), tanksnd_prop_set_position;
                                 * 7 (2026-12-23): follows a vehicle the host moves (tanksnd_vehicle_follow), reverse gears -2..-4;
                                 * 6 (2026-12-22): structure-borne forces for the interior (track stations,
                                 * sprocket, gearbox mounts) and the engine torque; 5 (2026-12-18): cooling fan stage while running; 4: aux smoke fan, interior crews / thread */

int tanksnd_api_version(void);

/* ---- data: all baked parameter files (the JSON files in data/) ----------- */
typedef struct tanksnd_data tanksnd_data;
/* data_dir holds track.json, engine_start.json, drivetrain.json and
 * auxiliary.json (required) and propagation.json, hull.json, vehicle_mix.json (optional: the
 * matching *_create returns NULL without them). The interior bank
 * (data/interior/, large) and the weapons (data/weapons.json) have their own
 * loaders below.
 * Returns NULL on error and writes a message to err. */
tanksnd_data* tanksnd_data_load(const char* data_dir, char* err, int err_len);
void tanksnd_data_free(tanksnd_data* d);

/* ---- tracks and running gear (one handle per side) ----------------------- */
typedef struct tanksnd_track tanksnd_track;
enum { TANKSND_GROUND_CONCRETE = 0, TANKSND_GROUND_GRAVEL = 1, TANKSND_GROUND_SOIL = 2, TANKSND_GROUND_MUD = 3 };
tanksnd_track* tanksnd_track_create(const tanksnd_data* d, int side /* 0 left, 1 right */, uint64_t seed);
void tanksnd_track_destroy(tanksnd_track* t);
int tanksnd_track_source_count(void);
const char* tanksnd_track_source_name(int s);
void tanksnd_track_source_position(const tanksnd_track* t, int s, double xyz[3]);
/* the output is delayed by this many samples (central look-ahead of impacts) */
int tanksnd_track_latency(void);
void tanksnd_track_set_ground(tanksnd_track* t, int ground);
/* grouped: wheel and top-run contacts summed into 3 emitters, ~2.5x cheaper */
void tanksnd_track_set_grouped(tanksnd_track* t, int on);
/* speed: track speed relative to the hull [m/s] per sample (required).
 * road: NULL, or 8 arrays (some may be NULL) of ground height under road
 * wheel station 1..8 [m] per sample. out: source_count arrays of n floats
 * (an entry may be NULL to drop that source). n <= TANKSND_BLOCK. */
void tanksnd_track_process(tanksnd_track* t, const double* speed, const double* const* road, int n,
                           float* const* out);
/* API 7: the same for a vehicle with its own suspension. Per road wheel 1..8, at the END of these n
 * samples: rise over the place at rest [m, against the hull], rate [m/s], load = ground force over
 * that at rest (0 = in the air) and the force on the bump stop [N]. jump: no way from the last values. */
void tanksnd_track_process_follow(tanksnd_track* t, const double* speed, const double* rise, const double* rate, const double* load,
                                  const double* stop_force, int jump, int n, float* const* out);
/* API 12: before process_follow, for its next block (zero again after it): what the track does on the ground.
 * slide[8]: speed over the ground under wheel 1..8 [m/s], spinning, turning or with locked brakes.
 * end_force[2]: of the ground on the track in front of the first / behind the last wheel [N], a step or a slope.
 * hit[10]: the track meets the ground within these samples, speed towards it [m/s], under wheel 1..8, in front,
 * behind; 0 = no. NULL: nothing. */
void tanksnd_track_on_ground(tanksnd_track* t, const double* slide, const double* end_force, const double* hit);
/* API 6: contact forces of the last block [N], n doubles, valid until the next process: station
 * 0..7 = road wheel plus the top run on it, and the sprocket. The hull path is not in them: the
 * interior low-passes them and applies its shares (tank_interior_sound sources.track). */
const double* tanksnd_track_station_force(const tanksnd_track* t, int station);   /* NULL if out of range */
const double* tanksnd_track_sprocket_force(const tanksnd_track* t);
/* API 12: what presses on the hull directly: 0..7 the stops of the arms, 8 / 9 the track in front / behind */
const double* tanksnd_track_hull_force(const tanksnd_track* t, int place);        /* NULL if out of range */

/* ---- engine values for the intake / starter sound ------------------------ */
/* One block of engine values. Fill it from the host's engine model, or let
 * tanksnd_engine_standin_process fill it. */
typedef struct tanksnd_engine_frame {
    int n;                                     /* samples in this block (<= TANKSND_BLOCK) */
    double rpm[TANKSND_BLOCK];                 /* crank speed */
    double throttle[TANKSND_BLOCK];            /* 0..1 */
    double starter_rpm[TANKSND_BLOCK];         /* starter motor / inertia flywheel speed */
    double starter_torque[TANKSND_BLOCK];      /* N*m on the ring gear */
    double slip_rpm[TANKSND_BLOCK];            /* starter clutch slip */
    int starter_cmd[TANKSND_BLOCK];            /* TANKSND_STARTER_* */
    double mdot_throttle[4][TANKSND_BLOCK];    /* air mass flow per carburettor [kg/s] */
    double p_plenum[4][TANKSND_BLOCK];         /* manifold pressure behind each carburettor [Pa] */
    double mdot_exhaust_bank[2][TANKSND_BLOCK];/* stand-in exhaust only */
    int n_ev;                                  /* intake valve closings in this block */
    int ev_sample[64], ev_cyl[64] /* 1..12 */, ev_fired[64];
} tanksnd_engine_frame;

enum { TANKSND_STARTER_OFF = 0, TANKSND_STARTER_ELECTRIC = 1, TANKSND_STARTER_INERTIA_SPIN = 2,
       TANKSND_STARTER_INERTIA_ENGAGE = 3 };

/* Stand-in engine (crank, starter, idle governor) of the Python prototype.
 * Use it until the host engine gives the values above. */
typedef struct tanksnd_engine_standin tanksnd_engine_standin;
tanksnd_engine_standin* tanksnd_engine_standin_create(const tanksnd_data* d, uint64_t seed, double rpm0, double warm);
void tanksnd_engine_standin_destroy(tanksnd_engine_standin* e);
/* throttle < 0 = idle governor towards rpm_target. All arrays n long. */
void tanksnd_engine_standin_process(tanksnd_engine_standin* e, const double* throttle, const int* starter_cmd,
                                    const int* ignition, const double* rpm_target, int n,
                                    tanksnd_engine_frame* out);
double tanksnd_engine_standin_rpm(const tanksnd_engine_standin* e);

/* ---- intake (4 carburettor grilles), air hiss, starter ------------------- */
typedef struct tanksnd_intake tanksnd_intake;
enum { TANKSND_STARTER_KIND_ELECTRIC = 0, TANKSND_STARTER_KIND_INERTIA = 1 };
tanksnd_intake* tanksnd_intake_create(const tanksnd_data* d, int starter_kind, uint64_t seed);
void tanksnd_intake_destroy(tanksnd_intake* s);
int tanksnd_intake_source_count(void);
const char* tanksnd_intake_source_name(int s);
void tanksnd_intake_source_position(int s, double xyz[3]);
/* out: source_count arrays of f->n floats (NULL drops). 1 sample latency. */
void tanksnd_intake_process(tanksnd_intake* s, const tanksnd_engine_frame* f, float* const* out);

/* ---- drivetrain (clutch, gearbox, steering, brakes, final drives) -------- */
typedef struct tanksnd_drivetrain tanksnd_drivetrain;
enum { TANKSND_STEER_NONE = 0, TANKSND_STEER_RB = 1, TANKSND_STEER_LB = 2, TANKSND_STEER_RC = 3, TANKSND_STEER_LC = 4 };
typedef struct tanksnd_driver_input {
    double throttle;        /* 0..1, value at the end of this block */
    double clutch_pedal;    /* 1 = fully down */
    double brake_l, brake_r;/* 0..1 */
    int steer;              /* TANKSND_STEER_*: B = small radius, C = large radius */
} tanksnd_driver_input;
/* gear0: -4..-1 reverse, 0 neutral, 1..8. The chain keeps a stand-in crank
 * (DOF 0) with the v1 full-load torque curve; the v1 engine sound is driven
 * from engine_omega and v1_load below. See INTEGRATION.md. */
tanksnd_drivetrain* tanksnd_drivetrain_create(const tanksnd_data* d, int gear0, double rpm0, uint64_t seed);
void tanksnd_drivetrain_destroy(tanksnd_drivetrain* t);
int tanksnd_drivetrain_source_count(void);
const char* tanksnd_drivetrain_source_name(int s);
void tanksnd_drivetrain_source_position(int s, double xyz[3]);
void tanksnd_drivetrain_request_gear(tanksnd_drivetrain* t, int gear);
/* API 5: cooling fan stage (1 = flange 1:1, 2 = 1:1.5; D 656/21 p.82) for the auxiliaries'
 * crank torque (fan load x 3.375 in stage 2). Starts at the baked default (1). Safe from any
 * thread; taken at the start of the next process(). Call tanksnd_aux_set_fan_stage with the
 * same stage so the fan sound follows. Other values than 2 mean 1. */
void tanksnd_drivetrain_set_fan_stage(tanksnd_drivetrain* t, int stage);
int tanksnd_drivetrain_fan_stage(const tanksnd_drivetrain* t);   /* stage in use (after the last process) */
/* API 20: the clutch of the cooling fans, 1 in (as it starts) / 0 out; threads and time as the stage, which it keeps. Out, their
 * load leaves the crank as the lever moves (0.35 s) and they run down; in, it carries what the slipping clutch passes on until they turn with
 * it, then their steady load. tanksnd_aux_input.fan_clutch needs the same value; its fans then have the same speed. */
void tanksnd_drivetrain_set_fans(tanksnd_drivetrain* t, int on);
int tanksnd_drivetrain_fans(const tanksnd_drivetrain* t);           /* after the last process */
double tanksnd_drivetrain_fan_speed(const tanksnd_drivetrain* t);   /* rad/s, at the end of it */
double tanksnd_drivetrain_fan_load(const tanksnd_drivetrain* t);    /* N m at the crank, there too */
/* Runs one block of TANKSND_BLOCK samples. out: source_count arrays. */
void tanksnd_drivetrain_process(tanksnd_drivetrain* t, const tanksnd_driver_input* in, float* const* out);
/* API 7: the same behind a vehicle that the host moves. Crank and sprockets have these speeds at the
 * END of the block; what lies between them (clutch, gears, shafts with their backlash, brakes) is
 * computed here, so its sounds have the host's speeds and loads. in->throttle is then the part of the
 * full torque curve the host's engine gives, with its governor and idling; clutch_pedal, brakes and
 * steer as the host has them. m NULL: as tanksnd_drivetrain_process. */
typedef struct tanksnd_drivetrain_motion {
    double crank;           /* rad/s */
    double sprocket[2];     /* rad/s, left and right, + = forward */
    int gear;               /* wanted gear -4..8; a change runs through the OLVAR's sequence here */
    int jump;               /* the vehicle was put somewhere else: take the speeds and the gear at once */
} tanksnd_drivetrain_motion;
void tanksnd_drivetrain_process_follow(tanksnd_drivetrain* t, const tanksnd_driver_input* in, const tanksnd_drivetrain_motion* m,
                                       float* const* out);
int tanksnd_drivetrain_gear(const tanksnd_drivetrain* t);
/* per-sample values of the last block (TANKSND_BLOCK doubles each) */
const double* tanksnd_drivetrain_engine_omega(const tanksnd_drivetrain* t);   /* rad/s */
const double* tanksnd_drivetrain_vehicle_speed(const tanksnd_drivetrain* t);  /* m/s */
const double* tanksnd_drivetrain_yaw_rate(const tanksnd_drivetrain* t);       /* rad/s */
/* Load 0..1 for the v1 engine (UE HL230 'Load'): the v1 torque table inverted
 * at max(rpm, 0) for the 10 Hz low-passed engine torque, as the Python
 * interior does. Feed it with rpm = engine_omega * 60 / 2 pi. */
const double* tanksnd_drivetrain_v1_load(const tanksnd_drivetrain* t);
/* propeller-shaft torque, engine side (N m): the load torque on the crank */
const double* tanksnd_drivetrain_propshaft_torque(const tanksnd_drivetrain* t);
/* API 6: engine torque with its firing pulsation (N m), for the engine mount forces, and the force
 * on the gearbox / steering mounts (N, input of the hull front plate; the interior puts 0.25 of it
 * into each of its 4 mount points) */
const double* tanksnd_drivetrain_engine_torque(const tanksnd_drivetrain* t);
const double* tanksnd_drivetrain_mount_force(const tanksnd_drivetrain* t);
/* events of the last block (lever, valve, clutch, dogs, synchro ...) */
/* API 18: force of the sprocket on its track over the last block [N], + = in the direction of travel; side 0 = left */
double tanksnd_drivetrain_track_pull(const tanksnd_drivetrain* t, int side);
int tanksnd_drivetrain_event_count(const tanksnd_drivetrain* t);
void tanksnd_drivetrain_event(const tanksnd_drivetrain* t, int i, int* sample, const char** name, double* value);

/* ---- auxiliaries (cooling fans, turret traverse, generator, smoke fan) ---- */
typedef struct tanksnd_aux tanksnd_aux;
enum { TANKSND_AUX_FANS = 1, TANKSND_AUX_TRAVERSE = 2, TANKSND_AUX_GENERATOR = 4, TANKSND_AUX_SMOKE_FAN = 8,
       TANKSND_AUX_ALL = 15 };   /* 2026-12-18: smoke fan added (ALL was 7) */
enum { TANKSND_PIN_RELEASE = 0, TANKSND_PIN_SNAP = 1 };
typedef struct tanksnd_aux_input {
    const double* engine_rad_per_sec;   /* required: crank speed */
    const double* fan_clutch[2];        /* per side and sample 0 out / 1 in, NULL = in */
    const double* pedal;                /* gunner's traverse pedal -1..1, smoothed (~0.05 s); NULL = 0 */
    const double* manual;               /* 1 = manual traverse; NULL = 0 */
    const double* hand_angle;           /* handwheel angle of the hand [rad]; NULL = 0 */
    int n_pin;                          /* turret lock pin events in this block (<= 4) */
    int pin_sample[4];
    int pin_kind[4];                    /* TANKSND_PIN_* */
    /* 2026-12-18 (API 4): turret smoke extractor. Zero-initialise the struct ({0}) so
     * older callers get "off" and 0 deg. */
    const double* smoke_fan;            /* its switch 0/1 per sample; NULL = off */
    double turret_azimuth;              /* turret azimuth [rad, + = left] for the smoke fan positions */
} tanksnd_aux_input;
tanksnd_aux* tanksnd_aux_create(const tanksnd_data* d, int parts, int fan_stage /* 1 or 2 */, uint64_t seed);
void tanksnd_aux_destroy(tanksnd_aux* a);
int tanksnd_aux_source_count(void);
const char* tanksnd_aux_source_name(int s);
void tanksnd_aux_source_position(const tanksnd_aux* a, int s, double xyz[3]);
/* Cooling fan stage 1 / 2 while running (API 5; before, only with the engine stopped). Safe from
 * any thread; taken at the start of the next process(): the drive ratio steps there and each
 * side's slip clutch carries the fans over (slip noise while it slips). Initial stage = the
 * fan_stage given to tanksnd_aux_create (1 = the default). Give the drivetrain the same stage. */
void tanksnd_aux_set_fan_stage(tanksnd_aux* a, int stage);
int tanksnd_aux_fan_stage(const tanksnd_aux* a);                  /* stage in use (after the last process) */
/* Runs one block of TANKSND_BLOCK samples. out: source_count arrays
 * (all overwritten; parts that are off give zeros). */
void tanksnd_aux_process(tanksnd_aux* a, const tanksnd_aux_input* in, float* const* out);

/* ---- outdoor propagation of one emitter to one listener ------------------ */
/* Port of tank_propagation_sound (tprop.render, head centre): retarded-time
 * delay with Doppler, 1/R, ISO 9613-1 air absorption, ground reflection
 * (spherical-wave Q), screening by the hull / turret boxes and by thin walls,
 * pipe / piston / omni directivity. One handle per emitter (and per listener).
 *
 * Frame: the tanksnd world frame is right-handed, metres, z up (the vehicle
 * frame of tank_common/vehicle_frame.yaml placed at (x, y) with heading yaw,
 * rad from world +x towards +y). From UE (left-handed, cm): x = X/100,
 * y = -Y/100, z = Z/100, yaw = -Yaw * pi/180 (INTEGRATION.md 8).
 * The output is delayed by tanksnd_prop_latency() samples on top of the
 * acoustic delay; it replaces UE / Steam Audio distance attenuation, air
 * absorption and Doppler for this emitter. */
typedef struct tanksnd_prop tanksnd_prop;
enum { TANKSND_PROP_GROUND_CONCRETE = 0, TANKSND_PROP_GROUND_GRAVEL = 1, TANKSND_PROP_GROUND_SOIL = 2,
       TANKSND_PROP_GROUND_MUD = 3, TANKSND_PROP_GROUND_GRASS = 4, TANKSND_PROP_GROUND_SNOW = 5 };
enum { TANKSND_PROP_OMNI = 0, TANKSND_PROP_EXHAUST = 1, TANKSND_PROP_GRILLE = 2 };
#define TANKSND_PROP_MAX_WALLS 8
typedef struct tanksnd_prop_env {
    double temp_c, rh, p_kpa;           /* 15, 70, 101.325 by default */
    int ground;                         /* TANKSND_PROP_GROUND_* */
    int body_screen, reflection;        /* 1 / 1 by default */
    int n_walls;                        /* thin terrain walls (<= TANKSND_PROP_MAX_WALLS) */
    double walls[TANKSND_PROP_MAX_WALLS][5];   /* x1, y1, x2, y2 (world, m), top height (m) */
} tanksnd_prop_env;
void tanksnd_prop_env_default(tanksnd_prop_env* e);
/* pos: emitter position in the vehicle frame (the *_source_position values).
 * max_delay_s: longest acoustic delay kept (distance / c), e.g. 3 s = 1 km. */
tanksnd_prop* tanksnd_prop_create(const tanksnd_data* d, const double pos[3], int kind, double max_delay_s);
void tanksnd_prop_destroy(tanksnd_prop* p);
int tanksnd_prop_latency(void);
/* Not on the audio thread while process runs on another one; takes effect from the next frame. */
void tanksnd_prop_set_env(tanksnd_prop* p, const tanksnd_prop_env* e);
/* Starts the stream. pose: x, y, yaw of the vehicle; listener: x, y, z (world). */
/* API 8: moves the source to another place of the vehicle; call tanksnd_prop_reset after it. No allocation. */
void tanksnd_prop_set_position(tanksnd_prop* p, const double pos_vehicle[3]);
/* API 15: the hull that hides the source ends at this x of the vehicle frame instead of at the nose (1.167): for a source on
 * the front plate, over the nose. Call tanksnd_prop_set_position after it. No allocation. */
void tanksnd_prop_set_front(tanksnd_prop* p, double x);
/* API 17: the heights of the ground (m, any datum, z up) at n points, evenly spaced on the straight line from the vehicle's origin
 * to the listener, both ends included; 129 points are kept as they are, others are interpolated. n = 0: level ground (default,
 * not one sample different). The listener's z stays its height over its own ground. The sound is then reflected by the slope
 * that is there (image source), and goes round a ridge in the way, with the ground reflecting before and behind it. Between
 * blocks, as often as the way changes (at 10 Hz or more it is smooth); switching it on or off does make a step, so do that with
 * tanksnd_prop_reset. No allocation. */
void tanksnd_prop_set_terrain(tanksnd_prop* p, const float* heights, int n);
/* API 10: for bangs. The gains of the path as a minimum-phase filter: nothing is heard before the front.
 * Default 0 (zero phase). Allocates. */
void tanksnd_prop_set_minimum_phase(tanksnd_prop* p, int on);
void tanksnd_prop_reset(tanksnd_prop* p, const double pose[3], const double listener[3]);
/* dry: n samples (Pa*m at 1 m) of the emitter; pose and listener at the END of
 * this block. out: n samples of pressure at the listener's head centre (Pa).
 * Any n <= 4096. */
void tanksnd_prop_process(tanksnd_prop* p, const float* dry, int n, const double pose_end[3],
                          const double listener_end[3], float* out);
double tanksnd_prop_distance(const tanksnd_prop* p);       /* m, last frame */
double tanksnd_prop_delay(const tanksnd_prop* p);          /* s, last frame */

/* ---- hull BEM directivity (tank_hull_model tables, 25 .. 250 Hz) --------- */
/* Sources by name (exhaust_L, intake, fan_L_front, sprocket_L, muzzle, ... see
 * data/hull.json). turret_deg: turret angle relative to the hull, 90 = left. */
int tanksnd_hull_source_index(const tanksnd_data* d, const char* name);   /* -1 if unknown / no hull.json */
void tanksnd_hull_source_position(const tanksnd_data* d, int source, double turret_deg, double xyz[3]);
int tanksnd_hull_band_count(const tanksnd_data* d);
double tanksnd_hull_band_hz(const tanksnd_data* d, int band);
/* band gains (dB) of the source towards a listener at L (vehicle frame, m) */
void tanksnd_hull_band_db(const tanksnd_data* d, int source, const double L[3], double turret_deg, double* out);
/* Puts the hull gain of one source into a propagation path (direct and ground-reflected
 * parts). Below cross_lo_hz the table replaces the box screening, above cross_hi_hz the box
 * screening takes over (0 / 0 = 250 / 500 Hz). source < 0 switches it off. */
void tanksnd_prop_set_hull(tanksnd_prop* p, const tanksnd_data* d, int source, double cross_lo_hz, double cross_hi_hz);
void tanksnd_prop_set_turret(tanksnd_prop* p, double turret_deg);

/* ---- interior: the ear signals at one crew position (tank_interior_sound) -
 * The bank is baked by tools/bake_interior.py into data/interior/ (index.json and
 * ir_<crew>_<state>.f32). crew: commander, gunner, loader, driver, radio_operator.
 * states: names to load (closed, commander_open, open), NULL / 0 = all baked ones.
 * Memory: about 1 MiB per point, ear and state (104 points x 2 x 3 = 330 MiB).
 * Inputs: every source signal (the same Pa*m blocks the host sends to Steam Audio for
 * the exterior listener) goes to its point: tanksnd_interior_rep_for_source(name).
 * Ears: 0 = left (+y), 1 = right. Output in Pa at the ear. No added latency. */
typedef struct tanksnd_interior_bank tanksnd_interior_bank;
tanksnd_interior_bank* tanksnd_interior_bank_load(const char* dir, const char* crew, const char* const* states,
                                                  int n_states, char* err, int err_len);
void tanksnd_interior_bank_free(tanksnd_interior_bank* b);
int tanksnd_interior_rep_count(const tanksnd_interior_bank* b);
const char* tanksnd_interior_rep_id(const tanksnd_interior_bank* b, int rep);
int tanksnd_interior_rep_for_source(const tanksnd_interior_bank* b, const char* source);   /* -1 unknown */
int tanksnd_interior_state_index(const tanksnd_interior_bank* b, const char* state);       /* -1 not loaded */

typedef struct tanksnd_interior tanksnd_interior;
tanksnd_interior* tanksnd_interior_create(const tanksnd_interior_bank* b, int state);
/* 2026-12-18 (本拠レビュー v3): several crew positions, only the current one is computed (the
 * others are stopped: no CPU). banks: 1-8 banks of the same index.json (same points, states,
 * taps), e.g. the five crew; they must outlive the listener. crew: index into banks.
 * flags TANKSND_INTERIOR_THREAD: the convolution runs on its own worker thread, one block
 * (256 samples, 5.3 ms) of latency; the audio-thread calls never block or allocate; if the
 * worker is late the block is silent and counted (tanksnd_interior_overruns).
 * Source blocks at or below 1e-9 Pa peak are skipped (no CPU once their tail has run out).
 * All calls on one listener from one thread (the audio thread). */
#define TANKSND_INTERIOR_THREAD 1
tanksnd_interior* tanksnd_interior_create_crews(const tanksnd_interior_bank* const* banks, int n_banks, int crew,
                                                int state, int flags);
void tanksnd_interior_destroy(tanksnd_interior* L);
void tanksnd_interior_reset(tanksnd_interior* L);      /* not with TANKSND_INTERIOR_THREAD */
/* player moves to another crew position: fades like a hatch state change */
void tanksnd_interior_set_crew(tanksnd_interior* L, int crew, double fade_s);
int tanksnd_interior_crew(const tanksnd_interior* L);
int tanksnd_interior_latency_blocks(const tanksnd_interior* L);   /* 0, or 1 with the thread */
long tanksnd_interior_overruns(const tanksnd_interior* L);
/* hatch state change: fades over fade_s (0.3 s) from 85 to 171 ms after the call */
void tanksnd_interior_set_state(tanksnd_interior* L, int state, double fade_s);
int tanksnd_interior_fading(const tanksnd_interior* L);
/* headset: isound.render.headset filter and, with hiss, the intercom noise */
void tanksnd_interior_set_headset(tanksnd_interior* L, int on, uint64_t seed, int hiss);
/* API 12: the points on the turret turn with it, for the driver (data/turned_turret.*). d stays alive while L is
 * used; before the first render. 1 = yes, 0 = no such data, or the driver is not among the crew of L (tanksnd_vehicle_
 * set_interior does this, and gives the angle of every block). azimuth: rad, + = left, for the blocks from now on. */
int tanksnd_interior_set_turning(tanksnd_interior* L, const tanksnd_data* d);
void tanksnd_interior_set_turret(tanksnd_interior* L, double azimuth);
/* per block: add every source (a point may get several, gain multiplies), then render */
void tanksnd_interior_add_input(tanksnd_interior* L, int rep, const float* x, float gain);
void tanksnd_interior_render(tanksnd_interior* L, float* left, float* right);

/* ---- weapons: the main gun shot heard at one point (tank_weapon_sound) -------
 * data/weapons.json (tools/bake_weapons.py). One object per listener: it owns the
 * scratch buffers. tanksnd_weapons_shot computes the shot (blast, precursor and
 * projectile shock towards listener L; about 0.7 ms, runs the trajectory) and
 * keeps it; tanksnd_weapons_render draws it (band-limited, about 2-3 ms) into a
 * buffer whose sample 0 is t_begin seconds after time 0 of the shot clock (the same
 * clock as t_shot). Output: dry pressure at L in Pa, direct path only. Positions
 * are the vehicle frame in metres (tank_common/vehicle_frame.yaml). No allocation
 * in shot / render. Not thread-safe per object. */
typedef struct tanksnd_weapons tanksnd_weapons;
typedef struct {
    int events;                 /* 2 (blast, precursor) or 3 (with the shock wave) */
    double r_m;                 /* muzzle to listener */
    double t_blast_s;           /* blast arrival (s on the shot clock) */
    double blast_peak_pa, blast_T_s, blast_dir_db, r_handoff_m;
    int has_shock;
    double t_shock_s, shock_dp_pa, shock_T_s, shock_mach, shock_b_m;
    double t_end_s;             /* last event start + its drawn length */
} tanksnd_shot_info;
tanksnd_weapons* tanksnd_weapons_load(const char* weapons_json, char* err, int err_len);
void tanksnd_weapons_free(tanksnd_weapons* w);
int tanksnd_weapons_ammo_index(const tanksnd_weapons* w, const char* name);     /* Pzgr39, Pzgr40, Sprgr, Gr39HL; -1 */
void tanksnd_weapons_muzzle(const tanksnd_weapons* w, double xyz[3]);           /* turret 0 */
int tanksnd_weapons_shot(tanksnd_weapons* w, int ammo, const double muzzle[3], const double bore[3],
                         const double listener[3], double t_shot, tanksnd_shot_info* info);   /* 0 on error */
/* event i of the last shot: kind 0 blast, 1 precursor, 2 shock; start (s) and path length (m) */
int tanksnd_weapons_event(const tanksnd_weapons* w, int i, int* kind, double* t_start, double* r_m);
/* draw the last shot (or one event, event >= 0) into out[0..n), added */
void tanksnd_weapons_render(tanksnd_weapons* w, int event, float* out, int n, double t_begin, float gain);
typedef struct {
    double v_recoil, max_x_m, t_recoil_end_s, t_battery_s, v_battery;   /* t_battery_s < 0: not back in battery */
} tanksnd_recoil_info;
void tanksnd_weapons_recoil(const tanksnd_weapons* w, int ammo, tanksnd_recoil_info* out);

/* ---- the whole vehicle: one block of every part, heard outside or inside (API 6) --------
 * Puts the parts above together the way the Python scenes do (tprop.sources, isound.sources),
 * with the settings of data/vehicle_mix.json (tools/bake_vehicle_mix.py). The engine sound v1
 * stays in the host (UE HL230 models), so a block has three steps:
 *
 *   tanksnd_vehicle_begin(v, 0, &in);                 drivetrain, tracks, auxiliaries
 *   rpm  = tanksnd_vehicle_engine_omega(v, 0)[k] * 60 / 2 pi,  load = tanksnd_vehicle_v1_load(v, 0)[k]
 *        -> host: exhaust left / right (Pa*m), intake (Pa*m), 256 samples each
 *   tanksnd_vehicle_render(v, 0, exhaust_L, exhaust_R, intake, &listener, left, right);
 *
 * render gives the pressure at the two ears (Pa). Outside: about 20 emitters, each through its own
 * tanksnd_prop path, then a simple head (ear delay and head shadow, tprop.ear) for headphones;
 * inside: the baked interior of the crew position given with tanksnd_vehicle_set_interior,
 * including the forces that travel through the hull (engine and gearbox mounts, suspension arms,
 * torsion bars, sprocket) and the engine block in its bay. Only the side that is heard is
 * computed; a change of listener->inside is a 0.3 s cross-fade. No allocation in begin / render.
 * Threads: it need not be the audio thread (render ahead into a ring buffer). A block passes from
 * begin to render in a frame (0 .. TANKSND_VEHICLE_FRAMES - 1). With one frame everything runs in
 * turn on one thread; with three, begin of block b, the host's engine of block b - 1 and render of
 * block b - 2 may run at the same time (each function on one thread at a time, each on its own
 * frame, joined before the frames move on). The set functions go between the blocks.
 * API 13: after tanksnd_vehicle_separate_auxiliaries(v, 1) begin leaves the auxiliaries out, and
 * tanksnd_vehicle_auxiliaries(v, frame) makes them, between begin and render of the block: at the
 * same time as its engine models. */
#define TANKSND_VEHICLE_FRAMES 3
typedef struct tanksnd_vehicle tanksnd_vehicle;
typedef struct tanksnd_vehicle_input {
    tanksnd_driver_input driver;
    double traverse_pedal;       /* gunner's pedal -1..1 (smoothed here, 0.05 s) */
    double turret_azimuth;       /* rad, + = left */
    int smoke_fan;               /* turret smoke extractor on / off */
} tanksnd_vehicle_input;
typedef struct tanksnd_vehicle_listener {
    int inside;                  /* 1 = at the crew position of the interior (if one is set) */
    double pos[3];               /* outside: head centre, tanksnd world frame (m, z up) */
    double left[3];              /* unit vector out of the left ear */
} tanksnd_vehicle_listener;
enum { TANKSND_GROUP_ENGINE = 1, TANKSND_GROUP_TRACK = 2, TANKSND_GROUP_DRIVETRAIN = 4, TANKSND_GROUP_AUX = 8,
       TANKSND_GROUP_GUN = 16, TANKSND_GROUP_ALL = 31 };
/* d must stay alive while the vehicle is used. Needs propagation.json and vehicle_mix.json. */
tanksnd_vehicle* tanksnd_vehicle_create(const tanksnd_data* d, int gear0, double rpm0, uint64_t seed, char* err, int err_len);
void tanksnd_vehicle_destroy(tanksnd_vehicle* v);
/* L: an interior listener made from b (not with TANKSND_INTERIOR_THREAD when blocks are rendered
 * ahead in bursts); both stay the caller's. NULL, NULL takes it away. Returns the number of
 * interior points that found a source, -1 on error. Not while render runs. */
int tanksnd_vehicle_set_interior(tanksnd_vehicle* v, tanksnd_interior* L, const tanksnd_interior_bank* b);
void tanksnd_vehicle_request_gear(tanksnd_vehicle* v, int gear);
/* cooling fan stage 1 / 2: the crank load (drivetrain) and the fan sound (auxiliaries) together */
void tanksnd_vehicle_set_fan_stage(tanksnd_vehicle* v, int stage);
int tanksnd_vehicle_fan_stage(const tanksnd_vehicle* v);         /* since the last begin */
/* API 20: the clutch of the cooling fans: 0 out, 1 in (at first). Load and sound together, both sides; the stage is kept and may be
 * changed meanwhile. Out, the fans and their gears run down and are silent when they stand; in, the clutch slips until they turn
 * with the engine again. Safe from any thread, from the next begin on. Never called: not one sample different. */
void tanksnd_vehicle_set_fans(tanksnd_vehicle* v, int on);
int tanksnd_vehicle_fans(const tanksnd_vehicle* v);              /* since the last begin */
double tanksnd_vehicle_fan_speed(const tanksnd_vehicle* v, int side);     /* rad/s at the end of that block, 0 left, 1 right: for the eye */
void tanksnd_vehicle_separate_auxiliaries(tanksnd_vehicle* v, int on);        /* default 0 */
void tanksnd_vehicle_auxiliaries(tanksnd_vehicle* v, int frame);
/* TANKSND_PROP_GROUND_*: tracks (grass and snow sound as soil there) and outdoor reflection */
void tanksnd_vehicle_set_ground(tanksnd_vehicle* v, int ground);
/* hull: use the BEM directivity below 250..500 Hz (default 1). reflection: ground (default 1) */
void tanksnd_vehicle_set_outdoor(tanksnd_vehicle* v, int hull, int reflection);
void tanksnd_vehicle_set_groups(tanksnd_vehicle* v, int mask);   /* TANKSND_GROUP_*, for listening checks */
/* pose of the vehicle origin in the world: x, y, yaw (rad, + = left). begin moves it with the
 * drivetrain's speed and yaw rate; set_pose puts it somewhere else (the outdoor paths restart). */
void tanksnd_vehicle_set_pose(tanksnd_vehicle* v, const double pose[3]);
void tanksnd_vehicle_hold_pose(tanksnd_vehicle* v, int on);   /* 1: stays where it is while the tracks run (test bench) */
void tanksnd_vehicle_pose(const tanksnd_vehicle* v, double pose[3]);
/* API 7: the host moves the vehicle. Give this before every begin, values at the END of that block;
 * NULL = back to the vehicle of the drivetrain here. Pose, speeds, gear and suspension come from
 * these values (request_gear and hold_pose do nothing then), the pedals from the input of begin
 * (see tanksnd_drivetrain_process_follow). The outdoor world is flat: give the listener's height over the
 * ground at the vehicle. */
typedef struct tanksnd_vehicle_motion {
    tanksnd_drivetrain_motion drive;
    double pose[3];              /* vehicle origin x, y [m] and yaw [rad, + = left] */
    double wheel_rise[2][8], wheel_rate[2][8], wheel_load[2][8], stop_force[2][8];   /* [left, right], see tanksnd_track_process_follow */
    double slide[2][8], end_force[2][2], hit[2][10];     /* API 12, see tanksnd_track_on_ground; 0 = nothing */
    double accel[3];             /* API 12: of the hull, forward, left, up [m/s2], 0 when it stands: the thump inside */
} tanksnd_vehicle_motion;
void tanksnd_vehicle_follow(tanksnd_vehicle* v, const tanksnd_vehicle_motion* m);
/* API 8: the main gun. Between the blocks: the primer fires delay_s after the start of the next block
 * (0 .. one block); the projectile leaves 9 ms later. Turret and gun as they stand then. Outside: blast
 * and precursor as they are at the listener's place (nonlinear near the muzzle), shock wave of the
 * projectile (in front of the vehicle), gas jet; each through its own outdoor path. Inside: plates, the
 * gun's mechanism, the case, loading and closing of the next round, 6 s of Pzgr. 39 (data/gun_shot.*). Two shots may sound at a time; a third one takes the
 * place of the older. Costs about 1 ms once (the trajectory). 0 = ok, -1 = no data/weapons.json or
 * gun_shot.*, or unknown ammo. */
typedef struct tanksnd_vehicle_shot {
    const char* ammo;            /* Pzgr39, Pzgr40, Sprgr, Gr39HL; NULL = Pzgr39 */
    double turret_azimuth;       /* rad, + = left */
    double elevation;            /* rad, + = up */
    double delay_s;
} tanksnd_vehicle_shot;
int tanksnd_vehicle_fire(tanksnd_vehicle* v, const tanksnd_vehicle_shot* s);
/* API 11: the coaxial MG 34. Between the blocks: whether the trigger is pressed from the next block on, and
 * where the gun points (rad, + = up); the turret from the input of begin. The gun runs its cycle by itself: it
 * fires from the open bolt, the first round 39 ms after the trigger, then 900 a minute, and stops with the bolt
 * at the rear, as long as there is a belt (tanksnd_vehicle_coax_belt). Outside: blast and, in front, the bullet's shock wave, each for the place
 * of the listener, and echoes; inside: data/coax.*. 0 = ok, -1 = no data. */
int tanksnd_vehicle_coax(tanksnd_vehicle* v, int trigger, double elevation);
/* API 14: the belt of the coaxial gun, between the blocks, as often as the host likes: seconds until a new one lies
 * in the gun, 0 = there is one. When it leaves 0 the last round was fired: the bolt runs home on the empty chamber
 * and the belt is changed (8 s, heard inside); no trigger fires the gun until then. 0 = ok, -1 = no data. */
int tanksnd_vehicle_coax_belt(tanksnd_vehicle* v, double change_s);
/* API 15: the MG 34 in the ball mount of the hull's front plate, as the coaxial one and at the same time as it if both
 * fire. azimuth, elevation: of the gun against the hull [rad, + = left, + = up]; it swings about the middle of its ball,
 * no further than data/bow_mg.json allows (+-15 deg, -7 to +20). The turret does not move it. Inside: data/bow_mg.*. The
 * hits of its bullets are the host's (tanksnd_vehicle_hit, "sS"). 0 = ok, -1 = no data. */
int tanksnd_vehicle_bow_mg(tanksnd_vehicle* v, int trigger, double azimuth, double elevation);
int tanksnd_vehicle_bow_mg_belt(tanksnd_vehicle* v, double change_s);        /* as tanksnd_vehicle_coax_belt */
/* API 14: a projectile arrives, between the blocks. The host works out its way and what the ground does; it calls
 * this when it arrives, and the sound gets to the listener when it does. Heard: the burst, the blow, the thrown soil
 * and the whine of what flies on; echoes of bursts from the hills; inside through the turret's roof. Up to 8 for one block. No
 * allocation. 0 = ok, -1 = no data, unknown ammo or too many. */
typedef struct tanksnd_hit {
    const char* ammo;            /* as tanksnd_vehicle_shot, or "sS": a bullet of the machine guns */
    int soil;                    /* 0 hard (rock, road), 1 dry field, 2 soft */
    double place[2];             /* world, m */
    double speed;                /* m/s when it arrives; 0: it bursts in the air */
    double leaves[3];            /* m/s, world, z up: how it flies on; 0: it does not */
    int bursts;
    double depth;                /* m under the ground where it bursts; < 0: over it */
    double in_ground_s;          /* from the ground's surface to the burst, or to its rest */
    double thrown, thrown_energy;/* m3 of soil, J */
    double delay_s;              /* after the start of the next block */
} tanksnd_hit;
int tanksnd_vehicle_hit(tanksnd_vehicle* v, const tanksnd_hit* h);
/* API 9: the engine, between the blocks. STOP: the ignition is off. START: the electric starter turns the
 * engine from standstill until it runs, then it is RUN (the state after create). Only for a vehicle that
 * follows a host: the crank speed stays the host's (motion.drive.crank, fuel 0 while the ignition is off or
 * the starter turns); a start takes about 4 s, its crank speed is in the output of apps/start_trace.cpp.
 * The starter sounds from the engine bay, as the engine block. */
enum { TANKSND_ENGINE_STOP = 0, TANKSND_ENGINE_RUN = 1, TANKSND_ENGINE_START = 2,
/* API 16: by hand, with the inertia starter. HAND_CRANK: two men turn the crank at the rear plate and the flywheel gets
 * faster, 45 s to nearly its full speed; the engine stands. STOP lets the flywheel run down (it is still heard),
 * HAND_CRANK goes on from there. HAND_LEVER, once: the pinion goes into the ring gear and the flywheel turns the engine
 * until it runs by itself (then it is RUN), or, if the flywheel was too slow, until both stand (then it is STOP). What the
 * crankshaft does meanwhile depends only on the speed of the hand crank at the lever; the tables for the host come from
 * apps/start_trace.cpp (hand). Heard from the engine bay, as the electric starter. */
       TANKSND_ENGINE_HAND_CRANK = 3, TANKSND_ENGINE_HAND_LEVER = 4 };
void tanksnd_vehicle_engine(tanksnd_vehicle* v, int what);
double tanksnd_vehicle_hand_crank_rpm(const tanksnd_vehicle* v);     /* the flywheel turns 143 times as fast */
/* The speed that the host has, before HAND_CRANK and HAND_LEVER: both then take the same curve. Nothing while the lever is in. */
void tanksnd_vehicle_set_hand_crank(tanksnd_vehicle* v, double rpm);
/* After begin: which of the coming cylinders burn, for the host's exhaust. Returns how many were decided in
 * this block, in their order (fired[i] = 1 burns, 0 only pumps); -1 = all of them burn, -2 = none. */
int tanksnd_vehicle_ignition(const tanksnd_vehicle* v, int frame, const int** fired);
void tanksnd_vehicle_begin(tanksnd_vehicle* v, int frame, const tanksnd_vehicle_input* in);
const double* tanksnd_vehicle_engine_omega(const tanksnd_vehicle* v, int frame);
const double* tanksnd_vehicle_v1_load(const tanksnd_vehicle* v, int frame);
/* API 17: the ground between the vehicle and the listener for all sounds of the vehicle, its guns included (tanksnd_prop_set_terrain).
 * Before render, on the thread that renders; the line goes to the listener given to that render. Not for what hits elsewhere
 * (tanksnd_vehicle_hit); the echoes have the hills of data/surroundings.json already. */
void tanksnd_vehicle_set_terrain(tanksnd_vehicle* v, const float* heights, int n);
/* API 18: squeal and creak of the tracks: the dry pins where the track bends, the guide teeth on the rims of the wheels. By the
 * state of pins and teeth: DRY dust and rust, WET soil, packed with MUD (hardly a sound). It comes and goes as the dust in the contacts does (API 19). gain_db is added to the provisional
 * squeal.gain_db of the data. Forces and speeds come from the drivetrain and tanksnd_vehicle_follow (yaw from the pose), the
 * host has to give nothing else. OFF (default): not one sample different. Before begin, on its thread; fades in 50 ms. */
enum { TANKSND_SQUEAL_OFF = 0, TANKSND_SQUEAL_DRY = 1, TANKSND_SQUEAL_WET = 2, TANKSND_SQUEAL_MUD = 3 };
void tanksnd_vehicle_set_squeal(tanksnd_vehicle* v, int state, double gain_db);
void tanksnd_vehicle_render(tanksnd_vehicle* v, int frame, const float* exhaust_l, const float* exhaust_r,
                            const float* intake, const tanksnd_vehicle_listener* listener, float* left, float* right);
const tanksnd_drivetrain* tanksnd_vehicle_drivetrain(const tanksnd_vehicle* v);   /* gear, speed, events ... */
int tanksnd_vehicle_emitter_count(const tanksnd_vehicle* v);
const char* tanksnd_vehicle_emitter_name(const tanksnd_vehicle* v, int i);
void tanksnd_vehicle_emitter_position(const tanksnd_vehicle* v, int i, double xyz[3]);
const float* tanksnd_vehicle_emitter_dry(const tanksnd_vehicle* v, int i);   /* last block, Pa*m at 1 m */
/* the dry signal of an interior point in the last block (NULL: no such route), for checks */
const float* tanksnd_vehicle_interior_dry(const tanksnd_vehicle* v, const char* rep);

#ifdef __cplusplus
}
#endif
#endif
