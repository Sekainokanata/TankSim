// Drives TigerDrive over a ground and plays its sound as UTankVehicleSoundComponent does, offline.
//
//   drive_sound_check <drive.txt> <tanksnd data> <interior or -> <out> <ground> [options] [events...]
//     -> <out>.wav (Pa, 32-bit float, stereo), <out>_played.wav (what the headphones get, -1..1) and
//        <out>.csv (one line per block)
//
// ground: flat | course (the lane ahead of cad/build_course.py) | slope:<deg> (from X = 10 m) | hill:<m> (all round, 100 m from the start)
// options (before the events): fps=<mean> (55)  jitter=<0..1> (0.4)  view=chase|side|far|driver (chase; far: 200 m to the left)
//         lift=1 (the played file with the quiet parts turned up)  groups=<mask>  azimuth=<deg> elevation=<deg> (turret and gun when it fires, 0)
//         squeal=dry|wet|mud[:<dB>] (off)
// events: t=<s> with any of cruise=<km/h> (throttle to hold it, 0: off) throttle= brake= gear= steer= hold= auto= fan=0|1|2 home=1 fire=1 coax=0|1, bow=0|1 (triggers of the machine guns) belt=<s> (until a new
// belt lies in the coaxial one) hit=<Sprgr|Pzgr39|sS>:<x>:<y> (a shell bursts there, a bullet flies on) engine=0|1 (off, starter)
// crank=0|1 lever=1 (engine off: two men at the hand crank, the lever of the inertia starter) end=1, as
// sim/drive_check
//
// Checked by check.py.

#include "DriveSound.h"
#include "Playback.h"
#include "TankVehicleSound.h"
#include "TigerDrive.h"
#include "HandCrank.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

using namespace TigerDrive;

namespace
{
	constexpr double Pi = 3.14159265358979323846;

	struct FGround : IGround
	{
		std::string Kind = "flat";
		double A = 0;
		static double Bump(double X, double Start, double Length, double High)
		{
			const double U = (X - Start) / Length;
			return U > 0 && U < 1 ? High / 2 * (1 - std::cos(2 * Pi * U)) : 0;
		}
		double Height(double X, double Y) override
		{
			if (Kind == "slope") { return X > 10 ? (X - 10) * std::tan(A * Pi / 180) : 0; }
			if (Kind == "hill") { return Bump(std::hypot(X, Y), 60, 80, A); }
			if (Kind != "course") { return 0; }
			double Z = 0;
			for (int K = 0; K < 6; ++K) { Z += Bump(X, 14 + 3 * K, 3, 0.15); }
			Z += Y > 0 ? Bump(X, 38, 1.5, 0.2) + Bump(X, 46, 1.5, 0.2) : Bump(X, 42, 1.5, 0.2);
			const double Line[][2] = {{56, 0}, {56, 0.5}, {66, 0.5}, {67.866, 0}, {76, 0}, {86.99, 4}, {95, 4}, {101.93, 0}};
			for (int K = 0; K < 7; ++K)
			{
				if (X > Line[K][0] && X <= Line[K + 1][0]) { Z += Line[K][1] + (Line[K + 1][1] - Line[K][1]) * (X - Line[K][0]) / (Line[K + 1][0] - Line[K][0]); }
			}
			return Z;
		}
	};

	double Mix(double A, double B, double U) { return A + (B - A) * U; }

	bool WriteWav(const std::string& Path, const std::vector<float>& X)
	{
		std::FILE* F = std::fopen(Path.c_str(), "wb");
		if (!F) { return false; }
		const uint32_t Bytes = static_cast<uint32_t>(X.size() * 4), Rate = TANKSND_SAMPLE_RATE;
		const uint32_t Riff = 36 + Bytes, Size = 16, PerS = Rate * 8;
		const uint16_t Format[2] = {3, 2}, Align[2] = {8, 32};
		std::fwrite("RIFF", 1, 4, F); std::fwrite(&Riff, 4, 1, F); std::fwrite("WAVEfmt ", 1, 8, F); std::fwrite(&Size, 4, 1, F);
		std::fwrite(Format, 2, 2, F); std::fwrite(&Rate, 4, 1, F); std::fwrite(&PerS, 4, 1, F); std::fwrite(Align, 2, 2, F);
		std::fwrite("data", 1, 4, F); std::fwrite(&Bytes, 4, 1, F); std::fwrite(X.data(), 4, X.size(), F);
		return std::fclose(F) == 0;
	}
}

int main(int Argc, char** Argv)
{
	if (Argc < 6) { std::fprintf(stderr, "usage: drive_sound_check <drive.txt> <data> <interior|-> <out> <ground> [options] [events]\n"); return 2; }
	FParams P;
	std::ifstream File(Argv[1]);
	for (std::string Line; std::getline(File, Line);)
	{
		std::istringstream S(Line);
		std::string Name;
		int N = 0;
		S >> Name >> N;
		std::vector<double> V(static_cast<size_t>(N));
		for (double& X : V) { S >> X; }
		if (!S || !P.Set(Name.c_str(), V.data(), N)) { std::fprintf(stderr, "bad value: %s\n", Line.c_str()); return 2; }
	}
	FGround Ground;
	{
		std::string Text = Argv[5];
		for (char& Ch : Text) { if (Ch == ':') { Ch = ' '; } }
		std::istringstream S(Text);
		S >> Ground.Kind >> Ground.A;
	}
	auto Drive = std::make_unique<FDrive>();
	if (const char* Error = Drive->Init(P)) { std::fprintf(stderr, "missing: %s\n", Error); return 2; }
	Drive->Place(0, 0, 0, Ground);

	double Fps = 55, Jitter = 0.4;
	std::string View = "chase";
	int Groups = TANKSND_GROUP_ALL, Event = 6, Squeal = TANKSND_SQUEAL_OFF;
	double SquealGain = 0;
	bool bLift = false;
	tanksnd_vehicle_shot Shot = {};
	for (; Event < Argc; ++Event)
	{
		const std::string E = Argv[Event];
		if (E.rfind("fps=", 0) == 0) { Fps = std::atof(E.c_str() + 4); }
		else if (E.rfind("jitter=", 0) == 0) { Jitter = std::atof(E.c_str() + 7); }
		else if (E.rfind("view=", 0) == 0) { View = E.substr(5); }
		else if (E.rfind("groups=", 0) == 0) { Groups = std::atoi(E.c_str() + 7); }
		else if (E.rfind("squeal=", 0) == 0)
		{
			const std::string Of = E.substr(7, 3);
			Squeal = Of == "dry" ? TANKSND_SQUEAL_DRY : Of == "wet" ? TANKSND_SQUEAL_WET : Of == "mud" ? TANKSND_SQUEAL_MUD : TANKSND_SQUEAL_OFF;
			SquealGain = E.size() > 11 ? std::atof(E.c_str() + 11) : 0;
		}
		else if (E.rfind("lift=", 0) == 0) { bLift = std::atoi(E.c_str() + 5) != 0; }
		else if (E.rfind("azimuth=", 0) == 0) { Shot.turret_azimuth = std::atof(E.c_str() + 8) * Pi / 180; }
		else if (E.rfind("elevation=", 0) == 0) { Shot.elevation = std::atof(E.c_str() + 10) * Pi / 180; }
		else { break; }
	}

	auto Sound = std::make_unique<TankVehicleSound::FTankVehicleSound>();
	TankVehicleSound::FSettings S;
	S.DataDir = Argv[2];
	S.InteriorDir = std::strcmp(Argv[3], "-") ? Argv[3] : nullptr;
	if (!Sound->Init(S)) { std::fprintf(stderr, "sound: %s\n", Sound->Error()); return 1; }
	tanksnd_vehicle_set_ground(Sound->Get(), TANKSND_PROP_GROUND_SOIL);
	tanksnd_vehicle_set_groups(Sound->Get(), Groups);
	tanksnd_vehicle_set_squeal(Sound->Get(), Squeal, SquealGain);
	const tanksnd_drivetrain* Chain = tanksnd_vehicle_drivetrain(Sound->Get());

	std::FILE* Csv = std::fopen((std::string(Argv[4]) + ".csv").c_str(), "w");
	if (!Csv) { return 1; }
	std::fprintf(Csv, "t,x,game_t,game_rpm,rpm,game_gear,gear,game_speed,speed,game_torque,torque,fuel,load,clutch,prop_torque,brake,yaw_rate,rise_l1,rate_l1,load_l1,stop_l1,peak,ms,blows,due,hits,wrong_hits,slide,accel_x,fans\n");

	constexpr int N = TANKSND_BLOCK;
	const double Block = static_cast<double>(N) / TANKSND_SAMPLE_RATE;
	DriveSound::FTimeline Timeline(0);
	DriveSound::FMoment Now, Arrived;
	double Belt = 0;
	std::mt19937 Random(1);
	std::uniform_real_distribution<double> Uniform(-1, 1);
	std::vector<float> Wav, Played;
	TankVehicleSound::FPlayback Playback;
	Playback.bLiftQuiet = bLift;
	Playback.bInside = View == "driver" && Sound->HasInterior();
	const float FullScale = Playback.bInside ? 200.f : 50.f;      // of the level Tiger131
	FInput Input;
	double Cruise = 0, Shift = 0, Since = 0, End = 1e9, Game = 0, Heard = 0;
	double WasOff = 0, FanGear = 1;
	bool bAuto = false, bJump = true, bOpen = true, bFires = false, bCoax = false, bBow = false;
	FHandCrank Crank;
	int Engine = TANKSND_ENGINE_RUN, Blows = 0, Due = 0, Hits = 0, WrongHits = 0;
	struct FBlow { double Time, Speed; int Place; };
	std::vector<FBlow> Coming;                    // blows of the track on the ground that the sound has not reached yet
	while (bOpen && Heard < End)
	{
		// one frame of the game
		const double Dt = 1 / Fps * (1 + Jitter * Uniform(Random));
		for (; Event < Argc; ++Event)
		{
			const char* E = Argv[Event];
			const char* V = std::strchr(E, '=');
			if (!V) { std::fprintf(stderr, "bad event %s\n", E); return 2; }
			const std::string Key(E, static_cast<size_t>(V - E));
			const double X = std::atof(V + 1);
			if (Key == "t") { if (X > Game) { break; } }
			else if (Key == "throttle") { Input.Throttle = X; }
			else if (Key == "cruise") { Cruise = X / 3.6; }
			else if (Key == "brake") { Input.Brake = X; }
			else if (Key == "steer") { Input.Steer = static_cast<int>(X); }
			else if (Key == "gear") { Input.Gear = static_cast<int>(X); Shift = 0.8; }
			else if (Key == "fan") { Input.FanStage = static_cast<int>(X); FanGear = X > 1 ? 1.5 : X > 0 ? 1 : FanGear; }
			else if (Key == "hold") { Input.bHold = X != 0; }
			else if (Key == "auto") { bAuto = X != 0; }
			else if (Key == "home") { Drive->Place(0, 0, 0, Ground); bJump = true; }
			else if (Key == "engine") { Input.bIgnition = X != 0; Input.StartTime = X != 0 ? 0 : -1; Input.Gear = 0; }
			else if (Key == "crank") { Input.bHandCranks = X != 0; }
			else if (Key == "lever") { Input.bHandCranks = false; Input.bIgnition = true; Input.StartTime = 0; Input.StartLevel = Crank.Level(); }
			else if (Key == "fire") { bFires = X != 0; }
			else if (Key == "coax") { bCoax = X != 0; }
			else if (Key == "bow") { bBow = X != 0; }
			else if (Key == "belt") { Belt = X; }
			else if (Key == "hit")
			{
				char Ammo[8] = "";
				tanksnd_hit H = {};
				if (std::sscanf(V + 1, "%7[^:]:%lf:%lf", Ammo, &H.place[0], &H.place[1]) != 3) { std::fprintf(stderr, "bad event %s\n", E); return 2; }
				const std::string A = Ammo;
				H.soil = 1;
				if (A == "Sprgr") { H.ammo = "Sprgr"; H.speed = 600; H.bursts = 1; H.depth = 0.1; H.in_ground_s = 2e-4; H.thrown = 0.07; H.thrown_energy = 2e5; }
				else if (A == "Pzgr39") { H.ammo = "Pzgr39"; H.speed = 600; H.bursts = 1; H.depth = 2; H.in_ground_s = 0.012; H.thrown = 0.05; H.thrown_energy = 2.5e5; }
				else { H.ammo = "sS"; H.speed = 500; H.in_ground_s = 0.002; H.thrown = 1e-4; H.thrown_energy = 60; H.leaves[0] = 250; H.leaves[2] = 40; }
				Arrived.AddImpact(H, 0);
			}
			else if (Key == "end") { bOpen = false; }
			else { std::fprintf(stderr, "bad event %s\n", E); return 2; }
		}
		Since = Shift > 0 ? 0 : Since + Dt;
		if (bAuto && Since > 0.4)
		{
			const int Wanted = Drive->ChooseGear(Input.Gear, Input);
			if (Wanted != Input.Gear) { Input.Gear = Wanted; Shift = 0.8; }
		}
		Input.bShifting = Shift > 0;
		if (Cruise > 0)
		{
			const double Off = Cruise - std::fabs(Drive->ForwardSpeed());
			Input.Throttle = std::fmin(std::fmax(Input.Throttle + Dt * 0.3 * Off + 0.4 * (Off - WasOff), 0), 1);
			WasOff = Off;
		}
		Shift -= Dt;
		Drive->Step(Dt, Input, Ground);
		if (Input.StartTime < 0) { Crank.Step(Dt, Input.bHandCranks); }
		else if ((Input.StartTime += Dt) >= StartSeconds(Input.StartLevel))
		{
			Input.bIgnition = StartCatches(Input.StartLevel);
			Input.StartTime = Input.StartLevel = -1;
			Crank.Rpm = 0;
		}
		Input.HandCrankRpm = Crank.Rpm;
		Game += Dt;
		for (int K = 0; K < 20; ++K)
		{
			const FDrive::FHit& Blow = Drive->Hit(K / 10, K % 10);
			if (Blow.Speed > 0) { Coming.push_back({Game - Blow.Age, Blow.Speed, K}); }
		}

		DriveSound::FMoment M;
		M.Time = Game;
		DriveSound::Read(*Drive, Input, M);
		M.Motion.drive.jump = bJump ? 1 : 0;
		bJump = false;
		M.bFires = bFires;
		M.Shot = Shot;
		Belt = std::fmax(Belt - Dt, 0);
		M.Coax = {bCoax, Belt};
		M.Hull = {bBow, 0};
		for (int K = 0; K < Arrived.NumImpacts; ++K) { M.AddImpact(Arrived.Impacts[K], 0); }
		Arrived.NumImpacts = 0;
		bFires = false;
		M.Input.turret_azimuth = Shot.turret_azimuth;
		const double Yaw = M.Motion.pose[2], Look = View == "side" ? -Pi / 2 : Yaw - 30 * Pi / 180, Down = 14 * Pi / 180;
		const double Mid[2] = {M.Motion.pose[0] - 1.6 * std::cos(Yaw), M.Motion.pose[1] - 1.6 * std::sin(Yaw)};
		M.Listener.pos[0] = View == "side" ? 30 : Mid[0] - 11 * std::cos(Down) * std::cos(Look);
		M.Listener.pos[1] = View == "side" ? 10 : Mid[1] - 11 * std::cos(Down) * std::sin(Look);
		M.Listener.pos[2] = View == "side" ? 1.6 : 1.3 + 11 * std::sin(Down);
		if (View == "far") { M.Listener.pos[0] = 0; M.Listener.pos[1] = 200; M.Listener.pos[2] = 1.6; }
		// the heights of the world; what is far from the vehicle stands on its own ground
		M.Floor = Ground.Height(M.Motion.pose[0], M.Motion.pose[1]);
		if (View == "side" || View == "far") { M.Listener.pos[2] += Ground.Height(M.Listener.pos[0], M.Listener.pos[1]) - M.Floor; }
		const double Far = std::hypot(M.Listener.pos[0] - M.Motion.pose[0], M.Listener.pos[1] - M.Motion.pose[1]);
		M.Land.Num = std::min(std::max(static_cast<int>(std::ceil(Far / 0.5)), 2), DriveSound::FLand::Most - 1) + 1;
		M.Land.Length = Far;
		for (int K = 0; K < M.Land.Num; ++K)
		{
			const double U = static_cast<double>(K) / (M.Land.Num - 1);
			M.Land.High[K] = static_cast<float>(Ground.Height(Mix(M.Motion.pose[0], M.Listener.pos[0], U), Mix(M.Motion.pose[1], M.Listener.pos[1], U)));
		}
		M.Listener.left[0] = -std::sin(Look);
		M.Listener.left[1] = std::cos(Look);
		M.Listener.inside = View == "driver";
		M.bListenerFollows = View == "chase";
		Timeline.Add(M);

		// the sound catches up, as the worker thread does
		while (Heard + Block <= Game && Timeline.Next(Now))
		{
			float L[N], R[N];
			tanksnd_vehicle_follow(Sound->Get(), &Now.Motion);
			const auto T0 = std::chrono::steady_clock::now();
			Sound->SetFanStage(Now.FanStage);
			if (Engine != Now.Engine) { Sound->SetEngine(Now.Engine, Now.HandCrankRpm); Engine = Now.Engine; }
			if (Now.bFires && !Sound->Fire(Now.Shot)) { std::fprintf(stderr, "no data of the gun\n"); return 1; }
			if (!Sound->SetCoax(Now.Coax.bFires, Now.Coax.BeltChange, Now.Shot.elevation)
				|| !Sound->SetHullGun(Now.Hull.bFires, Now.Hull.BeltChange, Now.HullAim[0], Now.HullAim[1])) { std::fprintf(stderr, "no data of the machine guns\n"); return 1; }
			for (int K = 0; K < Now.NumImpacts; ++K)
			{
				if (!Sound->Impact(Now.Impacts[K])) { std::fprintf(stderr, "impact not taken\n"); return 1; }
			}
			Sound->SetLand(Now.Land.High, Now.Land.Num);
			Sound->ProcessBlock(Now.Input, Now.Listener, L, R);
			const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count();
			Heard += Block;
			double Peak = 0;
			for (int K = 0; K < N; ++K)
			{
				Wav.push_back(L[K]);
				Wav.push_back(R[K]);
				float Pl = L[K] / FullScale, Pr = R[K] / FullScale;
				Playback.Process(Pl, Pr);
				Played.push_back(Pl);
				Played.push_back(Pr);
				Peak = std::fmax(Peak, std::fmax(std::fabs(L[K]), std::fabs(R[K])));
			}
			auto Mean = [](const double* X) { double Sum = 0; for (int K = 0; K < TANKSND_BLOCK; ++K) { Sum += X[K]; } return Sum / TANKSND_BLOCK; };
			const tanksnd_vehicle_motion& W = Now.Motion;
			double Slide = 0;
			// of the blows at one place that fall into one block the hardest is played
			double Hardest[20] = {};
			for (size_t K = 0; K < Coming.size();)
			{
				const FBlow B = Coming[K];
				if (B.Time > Now.Time) { ++K; continue; }
				++Blows;
				Hardest[B.Place] = std::fmax(Hardest[B.Place], B.Speed);
				Coming.erase(Coming.begin() + static_cast<std::ptrdiff_t>(K));
			}
			for (int K = 0; K < 20; ++K)
			{
				const double Hit = W.hit[K / 10][K % 10];
				Due += Hardest[K] > 0;
				Hits += Hit > 0;
				WrongHits += std::fabs(Hit - Hardest[K]) > 1e-9;
			}
			for (int K = 0; K < 16; ++K) { Slide += W.slide[K / 8][K % 8]; }
			std::fprintf(Csv, "%.5f,%.4f,%.5f,%.2f,%.2f,%d,%d,%.4f,%.4f,%.1f,%.1f,%.4f,%.4f,%.3f,%.1f,%.3f,%.4f,%.5f,%.4f,%.3f,%.0f,%.4f,%.3f,%d,%d,%d,%d,%.4f,%.2f,%.4f\n", Heard, W.pose[0], Now.Time,
				W.drive.crank * 30 / Pi, tanksnd_drivetrain_engine_omega(Chain)[N - 1] * 30 / Pi, W.drive.gear, tanksnd_drivetrain_gear(Chain),
				(W.drive.sprocket[0] + W.drive.sprocket[1]) / 2 * P.Pitch * P.SprocketTeeth / (2 * Pi), tanksnd_drivetrain_vehicle_speed(Chain)[N - 1],
				Drive->EngineTorque, Mean(tanksnd_drivetrain_engine_torque(Chain)), Now.Input.driver.throttle, tanksnd_drivetrain_v1_load(Chain)[N - 1],
				1 - Now.Input.driver.clutch_pedal, Mean(tanksnd_drivetrain_propshaft_torque(Chain)), Now.Input.driver.brake_l,
				tanksnd_drivetrain_yaw_rate(Chain)[N - 1], W.wheel_rise[0][0], W.wheel_rate[0][0], W.wheel_load[0][0], W.stop_force[0][0], Peak, Ms,
				Blows, Due, Hits, WrongHits, Slide / 16, W.accel[0],
				Sound->State().FanSpeed / (Sound->State().Rpm * Pi / 30 * FanGear * 124 / 110 * 70 / 66));       // as TigerMechanism turns them
		}
	}
	std::fclose(Csv);
	return WriteWav(std::string(Argv[4]) + ".wav", Wav) && WriteWav(std::string(Argv[4]) + "_played.wav", Played) ? 0 : 1;
}
