// Runs TigerDrive on simple grounds and writes what happens, for check.py.
//
//   drive_check <drive.txt> <ground> [events...]
//   drive_check <drive.txt> belt <pitches...>     pins of the left track after this travel, wheels at rest
//   drive_check <drive.txt> wall <soil> <depth> <way> <steps>
//                                                 a track that stands this deep (m) is pushed to the left by this way: way (m), heap beside it (m),
//                                                 force of the soil on its side without and with the heap, and with that on the other side (N per m)
//   drive_check <drive.txt> antenna <deg/s> <elevation> <from> <to>
//                                                 the turret sweeps past the antenna on a standing vehicle, then 3 s of rest:
//                                                 t, traverse (deg), rod as a unit vector, depth of the rod in the gun or turret (m)
//
// ground: flat | slope:<deg> (up along X from 10 m) | step:<x>:<height> | side:<deg> (left side higher) |
//         waves:<length>:<height> | one:<x>:<length>:<height> (bumps under the left track only) |
//         edge:<y>:<height>:<deg> (a terrace whose right edge runs aslant under the vehicle) | edgel:... (the same mirrored) |
//         trap:<y>:<height> (the ground to the right of y falls away by this height under the standing vehicle) | trapl:... (mirrored) |
//         drop:<height> (level ground, and the vehicle is put down this far above it)
//         soil:<0 hard | 1 firm field | 2 soft>:<any of these> , for example soil:2:flat ; grid:<any of these>, after soil: if that is there too:
//         heights from points every 0.1 m as in the game, a wall is then a steep slope
// events: t=<s> with any of throttle= brake= hand= lever_l= lever_r= (0..1) engine=<0|1> gear= steer= fan=<0|1|2> cold=<N m> hold= auto= traverse= elevation=<deg>
//         turret=<0|1, cone clutch of its drive> fire=1 end=1
//         step=<ms, of the calculation inside, 0.5>, for example
//         t=0 gear=1 throttle=1 t=3 gear=2 t=10 end=1
//         shape=<file>: from here on also the shape of both tracks, 50 times per second, for cad/check_clearance.py:
//         t, side (0 left), 8 arm angles (rad against the CAD, + about Y), then X and Z of the pins (m, vehicle)
// Output: CSV, 50 lines per second. The last columns: up, the upward part of the vehicle's Z axis (1 upright, -1 upside down), body_depth, how deep hull or turret are in
//         the ground (m), and the energy
//         (kJ, see FEnergy): e_sum what there is, e_engine what the engine gave, e_error what neither explains, lost_* where it went;
//         across_* force of the ground across each track (N, + to the left), bank_* the highest soil beside one of its wheels, heap the highest anywhere (m)

#include "Antenna.h"
#include "TigerDrive.h"
#include "TigerPrint.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace TigerDrive;

namespace
{
	struct FGround : IGround
	{
		std::string Kind = "flat";
		double A = 0, B = 0, C = 0;
		double Height(double X, double Y) override
		{
			if (!bGrid) { return Exact(X, Y); }
			const double U = X / 0.1, V = Y / 0.1, I = std::floor(U), J = std::floor(V), Fx = U - I, Fy = V - J;
			auto At = [&](double Di, double Dj) { return Exact((I + Di) * 0.1, (J + Dj) * 0.1); };
			return (1 - Fx) * ((1 - Fy) * At(0, 0) + Fy * At(0, 1)) + Fx * ((1 - Fy) * At(1, 0) + Fy * At(1, 1));
		}
		double Exact(double X, double Y) const
		{
			const double Pi = 3.14159265358979323846;
			if (Kind == "slope") { return X > 10 ? (X - 10) * std::tan(A * Pi / 180) : 0; }
			if (Kind == "edge") { return Y > -A + std::tan(C * Pi / 180) * X ? B : 0; }
			if (Kind == "edgel") { return -Y > -A + std::tan(C * Pi / 180) * X ? B : 0; }
			if (Kind == "trap") { return bAway && Y < A ? 0 : B; }
			if (Kind == "trapl") { return bAway && -Y < A ? 0 : B; }
			if (Kind == "drop") { return bAway ? 0 : A; }
			if (Kind == "side") { return Y * std::tan(A * Pi / 180); }
			if (Kind == "step") { return X > A ? B : 0; }
			if (Kind == "waves") { return X > 10 ? B / 2 * (1 - std::cos(2 * Pi * (X - 10) / A)) : 0; }
			if (Kind == "one") { return Y > 0 && X > A && X < A + B ? C / 2 * (1 - std::cos(2 * Pi * (X - A) / B)) : 0; }
			return 0;
		}
		int Soil(double, double) override { return Type; }
		int Type = 0;
		bool bAway = false;
		bool bGrid = false;      // read as the game does, TigerMechanism.cpp: points every 0.1 m and straight between them
	};
}

int main(int Argc, char** Argv)
{
	if (Argc < 3) { std::fprintf(stderr, "usage: drive_check <drive.txt> <ground> [events]\n"); return 2; }
	FParams P;
	std::ifstream In(Argv[1]);
	for (std::string Line; std::getline(In, Line);)
	{
		std::istringstream S(Line);
		std::string Name;
		int N = 0;
		S >> Name >> N;
		std::vector<double> V(N);
		for (double& X : V) { S >> X; }
		if (!S || !P.Set(Name.c_str(), V.data(), N)) { std::fprintf(stderr, "bad value: %s\n", Line.c_str()); return 2; }
	}
	FGround Ground;
	{
		std::string Text = Argv[2];
		if (Text.rfind("soil:", 0) == 0) { Ground.Type = Text[5] - '0'; Text = Text.substr(7); }
		if (Text.rfind("grid:", 0) == 0) { Ground.bGrid = true; Text = Text.substr(5); }
		for (char& Ch : Text) { if (Ch == ':') { Ch = ' '; } }
		std::istringstream S(Text);
		S >> Ground.Kind >> Ground.A >> Ground.B >> Ground.C;
	}
	auto Drive = std::make_unique<FDrive>();
	if (const char* Error = Drive->Init(P)) { std::fprintf(stderr, "missing: %s\n", Error); return 2; }
	Drive->Place(0, 0, 0, Ground);
	Ground.bAway = true;
	auto Left = std::make_unique<FTrackShape>(), Right = std::make_unique<FTrackShape>();
	if (Ground.Kind == "belt")
	{
		for (int K = 3; K < Argc; ++K)
		{
			if (!Left->Update(P, Drive->Wheels[0], -std::atof(Argv[K]) * 2 * 3.14159265358979323846 / P.SprocketTeeth)) { return 1; }
			for (const auto& Pin : Left->Pins) { std::printf("%.9f %.9f ", Pin[0], Pin[1]); }
			std::printf("\n");
		}
		return 0;
	}

	if (Ground.Kind == "wall")
	{
		if (Argc < 7) { std::fprintf(stderr, "wall needs 4 numbers\n"); return 2; }
		const int Soil = std::atoi(Argv[3]), Steps = std::atoi(Argv[6]);
		const double Depth = std::atof(Argv[4]), Way = std::atof(Argv[5]), Half = P.TrackWidth / 2, Long = 0.515, Off = 0.033;
		auto Ruts = std::make_unique<FRuts>();
		auto Press = [&](double Y) { double Loose = 0; for (double X = -2; X <= 2; X += 0.05) { const double L = Ruts->Press(X, Y, 0, 1, Half, Depth, 0); Loose += std::fabs(X) <= Long / 2 ? L : 0; } return Loose; };
		Press(Off);
		for (int K = 1; K <= Steps; ++K)
		{
			const double Y = Off + Way * K / Steps, Loose = Press(Y);
			for (int I = -3; I <= 3; ++I) { Ruts->Shove(I * Long, Y, 1, 0, Half, Long, 1, Way / Steps * Depth * Long * TigerPrint::UpShare(Soil, Depth) + Loose, TigerPrint::HeapSlope); }
			const double Heap = Ruts->Bank(0, Y, 1, 0, Half, Long, 1);
			std::printf("%.4f %.4f %.1f %.1f %.1f\n", Way * K / Steps, Heap, P.WallForce(Soil, Depth, 0), P.WallForce(Soil, Depth, Heap), P.WallForce(Soil, Depth, Ruts->Bank(0, Y, 1, 0, Half, Long, -1)));
		}
		return 0;
	}

	if (Ground.Kind == "antenna")
	{
		if (Argc < 7) { std::fprintf(stderr, "antenna needs 4 numbers\n"); return 2; }
		const double Deg = 3.14159265358979323846 / 180, Up = std::atof(Argv[4]) * Deg, To = std::atof(Argv[6]) * Deg;
		double Az = std::atof(Argv[5]) * Deg, Rest = 0;
		const double Rate = std::fabs(std::atof(Argv[3])) * Deg * (To > Az ? 1 : -1), Dt = 1.0 / 60;
		FAntenna Antenna;
		Antenna.Place(P, Az, Up);
		double Busy = 0;
		int Frames = 0;
		for (double T = 0; Rest < 3; T += Dt, ++Frames)
		{
			std::printf("%.4f %.4f %.5f %.5f %.5f %.5f\n", T, Az / Deg, Antenna.Rod.X, Antenna.Rod.Y, Antenna.Rod.Z, Antenna.Depth(P, Az, Up));
			const bool bThere = (To - Az) * Rate <= 0;
			Az += bThere ? 0 : Rate * Dt;
			Rest += bThere ? Dt : 0;
			const auto A = std::chrono::steady_clock::now();
			Antenna.Step(P, Dt, Az, Up, {0, 0, -9.81});
			Busy += std::chrono::duration<double>(std::chrono::steady_clock::now() - A).count();
		}
		std::fprintf(stderr, "%d frames, %.3f ms each\n", Frames, 1000 * Busy / Frames);
		return 0;
	}

	FProfile Under[2];
	FInput Input;
	FAntenna Antenna;
	FEnergy Energy;
	Drive->Book = &Energy;
	double EnergyStart = 0;
	double Shift = 0, End = Argc > 3 ? 1e9 : 10, FireTime = -1, Next = 0, Busy = 0, BusyTrack = 0;
	int Event = 3, Frames = 0;
	bool bOpen = true, bAuto = false;
	std::ofstream Shape;
	double Since = 0;
	std::printf("t,x,y,z,roll,pitch,yaw,speed,yaw_rate,rpm,torque,clutch,side_l,side_r,traction_l,traction_r,track_ok,pitch_l,sag_l,low_l,gear,turret,turret_rate,oil,relief,turret_shaft,compaction,antenna_x,antenna_y");
	for (int Sd = 0; Sd < 2; ++Sd) { for (int I = 1; I <= Stations; ++I) { std::printf(",rise_%c%d,load_%c%d,sink_%c%d,slip_%c%d", "lr"[Sd], I, "lr"[Sd], I, "lr"[Sd], I, "lr"[Sd], I); } }
	std::printf(",up,body_depth,e_sum,e_engine,e_error,e_motion,e_height,lost_drive");
	for (int K = 0; K < FEnergy::Parts; ++K) { std::printf(",lost_%s", FEnergy::Name(K)); }
	std::printf(",across_l,across_r,bank_l,bank_r,heap\n");
	const double Dt = 1.0 / 60;
	for (double T = 0; T < End; T += Dt)
	{
		while (Event < Argc)
		{
			const char* E = Argv[Event];
			const char* V = std::strchr(E, '=');
			if (!V) { std::fprintf(stderr, "bad event %s\n", E); return 2; }
			const std::string Key(E, V - E);
			const double X = std::atof(V + 1);
			if (Key == "t")
			{
				if (X > T + 1e-9) { break; }
			}
			else if (Key == "throttle") { Input.Throttle = X; }
			else if (Key == "brake") { Input.Brake = X; }
			else if (Key == "hand") { Input.HandBrake = X; }
			else if (Key == "lever_l") { Input.SideBrake[0] = X; }
			else if (Key == "lever_r") { Input.SideBrake[1] = X; }
			else if (Key == "engine") { Input.bIgnition = X != 0; }
			else if (Key == "steer") { Input.Steer = static_cast<int>(X); }
			else if (Key == "cold") { Input.ColdDrag = X; }
			else if (Key == "fan") { Input.FanStage = static_cast<int>(X); }
			else if (Key == "gear") { Input.Gear = static_cast<int>(X); Shift = 0.8; }
			else if (Key == "hold") { Input.bHold = X != 0; }
			else if (Key == "auto") { bAuto = X != 0; }
			else if (Key == "traverse") { Input.Traverse = X; }
			else if (Key == "elevation") { Input.Elevation = X * 3.14159265358979323846 / 180; }
			else if (Key == "turret") { Input.bTurretDrive = X != 0; }
			else if (Key == "shape")
			{
				Shape.open(V + 1);
				if (!Shape) { std::fprintf(stderr, "cannot write %s\n", V + 1); return 2; }
			}
			else if (Key == "step") { Drive->LongestStep = X / 1000; }
			else if (Key == "fire") { FireTime = 0; }
			else if (Key == "end") { End = T; bOpen = false; }
			else { std::fprintf(stderr, "bad event %s\n", E); return 2; }
			++Event;
		}
		if (!bOpen) { break; }
		if (Event >= Argc && End > 1e8) { End = T + 5; }          // no end given
		Since = Shift > 0 ? 0 : Since + Dt;
		if (bAuto && Since > 0.4)
		{
			const int Wanted = Drive->ChooseGear(Input.Gear, Input);
			if (Wanted != Input.Gear) { Input.Gear = Wanted; Shift = 0.8; }
		}
		Input.bShifting = Shift > 0;
		Shift -= Dt;
		Input.GunForce = FVec();
		if (FireTime >= 0 && FireTime < 0.1)
		{
			Input.GunForce = FVec(-P.GunImpulse / 0.1, 0, 0);
			Input.GunPoint = FVec(-0.75, 0, 2.2);
			FireTime += Dt;
		}
		const auto A = std::chrono::steady_clock::now();
		Drive->Step(Dt, Input, Ground);
		Antenna.Step(P, Dt, Drive->Turret.Angle, Input.Elevation, Drive->PullAt({P.AntennaFoot[0], P.AntennaFoot[1], P.AntennaFoot[2]}));
		const auto B = std::chrono::steady_clock::now();
		Drive->GroundUnder(0, Ground, Under[0]);
		Drive->GroundUnder(1, Ground, Under[1]);
		const bool bOk = Left->Update(P, Drive->Wheels[0], Drive->SideAngle[0], &Under[0]) && Right->Update(P, Drive->Wheels[1], Drive->SideAngle[1], &Under[1]);
		const auto C = std::chrono::steady_clock::now();
		Busy += std::chrono::duration<double>(B - A).count();
		BusyTrack += std::chrono::duration<double>(C - B).count();
		++Frames;
		if (T >= Next - 1e-9)
		{
			Next += 0.02;
			const FVec O = Drive->Origin();
			const FQuatD Q = Drive->Rotation();
			const FVec X = Q.Rotate({1, 0, 0}), Y = Q.Rotate({0, 1, 0});
			double Low = 1e9;
			for (const auto& Pin : Left->Pins) { Low = Pin[1] < Low ? Pin[1] : Low; }
			std::printf("%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.2f,%.1f,%.3f,%.4f,%.4f,%.0f,%.0f,%d,%.6f,%.4f,%.4f,%d,%.6f,%.6f,%.0f,%.7f,%.3f,%.0f,%.5f,%.5f", T, O.X, O.Y, O.Z,
				std::asin(Y.Z), std::asin(-X.Z), std::atan2(X.Y, X.X), Drive->ForwardSpeed(), Drive->YawRate(), Drive->Crank * 30 / 3.14159265358979,
				Drive->EngineTorque, Drive->Clutch, Drive->Side[0], Drive->Side[1], Drive->Traction[0], Drive->Traction[1], bOk, Left->PitchUsed, Left->SagNow, Low, Input.Gear,
				Drive->Turret.Angle, Drive->Turret.Rate, Drive->Turret.Pressure, Drive->Turret.Relief, Drive->Turret.Shaft, Drive->Compaction, Antenna.Rod.X, Antenna.Rod.Y);
			for (int Sd = 0; Sd < 2; ++Sd) { for (const FWheel& W : Drive->Wheels[Sd]) { std::printf(",%.5f,%.0f,%.4f,%.4f", W.Rise, W.Load, W.Sink, W.Slip[0]); } }
			double Lost = Energy.Drive;
			for (double L : Energy.Lost) { Lost += L; }
			if (Frames == 1) { EnergyStart = Energy.Sum() + Lost - Energy.Engine; }
			std::printf(",%.5f,%.4f,%.2f,%.2f,%.3f,%.2f,%.2f,%.2f", Q.Rotate({0, 0, 1}).Z, Drive->BodyDepth(), (Energy.Sum() - EnergyStart) / 1000, Energy.Engine / 1000,
				(Energy.Sum() + Lost - Energy.Engine - EnergyStart) / 1000, Energy.Motion / 1000, -Energy.Fallen / 1000, Energy.Drive / 1000);
			for (double L : Energy.Lost) { std::printf(",%.2f", L / 1000); }
			double Across[2] = {}, Bank[2] = {}, Heap = 0;
			for (int Sd = 0; Sd < 2; ++Sd) { for (const FWheel& W : Drive->Wheels[Sd]) { Across[Sd] += W.Across; Bank[Sd] = std::fmax(Bank[Sd], std::fmax(W.Bank[0], W.Bank[1])); } }
			for (int K = 0; K < Drive->Ruts.Num(); ++K) { for (const auto& Row : Drive->Ruts.Tile(K).Heap) { for (float H : Row) { Heap = std::fmax(Heap, H); } } }
			std::printf(",%.0f,%.0f,%.4f,%.4f,%.4f", Across[0], Across[1], Bank[0], Bank[1], Heap);
			std::printf("\n");
			for (int Sd = 0; Shape.is_open() && Sd < 2; ++Sd)
			{
				Shape << T << ' ' << Sd;
				for (const FWheel& W : Drive->Wheels[Sd]) { Shape << ' ' << W.Arm; }
				for (const auto& Pin : (Sd ? Right : Left)->Pins) { Shape << ' ' << Pin[0] << ' ' << Pin[1]; }
				Shape << '\n';
			}
		}
	}
	std::fprintf(stderr, "%d frames, per frame: motion %.3f ms, both tracks %.3f ms\n", Frames, 1000 * Busy / Frames, 1000 * BusyTrack / Frames);
	return 0;
}
