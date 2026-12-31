// The heat of the engine without Unreal, fed by check.py through the standard input:
//
//   value <name> <n> <numbers>      as FEngineHeat::Set takes them
//   place <air> <0 cold | 1 warm>
//   load <n>, then n lines <rpm> <torque> <fuel> <speed>    50 per second, played round and round by "run"
//   idle <rpm> <power>              in place of a load: the engine turns itself, its fans (W at this speed) and the friction
//                                   of cold oil. rpm 0: it stands
//   run <seconds> <step> <fans> <air> <regulator> <every>   prints a line every so many seconds and at the end
//   speed <step>                    microseconds of one step
//
//   heat_check drive <drive.txt>    one line per case: the work on the pistons after FDrive's Fuel and after its EngineTorque
#include "EngineHeat.h"
#include "TigerDrive.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace TigerDrive;

namespace
{
	struct FFlat : IGround
	{
		double Height(double, double) override { return 0; }
	};

	double Read(const std::vector<double>& X, const std::vector<double>& Y, double At)
	{
		size_t K = 0;
		while (K + 2 < X.size() && At > X[K + 1]) { ++K; }
		const double Share = (At - X[K]) / (X[K + 1] - X[K]);
		return Y[K] + (Y[K + 1] - Y[K]) * (Share < 0 ? 0 : Share > 1 ? 1 : Share);
	}

	int Match(const char* Name)
	{
		FParams P;
		std::ifstream In(Name);
		for (std::string Line; std::getline(In, Line);)
		{
			std::istringstream S(Line);
			std::string Key;
			int N = 0;
			S >> Key >> N;
			std::vector<double> V(N);
			for (double& X : V) { S >> X; }
			if (!S || !P.Set(Key.c_str(), V.data(), N)) { std::fprintf(stderr, "bad value: %s\n", Line.c_str()); return 2; }
		}
		auto Drive = std::make_unique<FDrive>();
		if (const char* Error = Drive->Init(P)) { std::fprintf(stderr, "missing: %s\n", Error); return 2; }
		FFlat Ground;
		Drive->Place(0, 0, 0, Ground);
		const std::vector<double> X(P.CurveRpm, P.CurveRpm + static_cast<int>(P.CurveCount)), Y(P.CurveNm, P.CurveNm + static_cast<int>(P.CurveCount));
		FInput Input;
		for (int K = 0; K < 60 * 12; ++K)
		{
			Input.Gear = K < 60 ? 0 : 2;
			Input.Throttle = K < 60 ? 0 : K < 400 ? 1 : K < 560 ? 0.4 : 0;
			const double Before = Drive->Crank;
			Drive->Step(1.0 / 60, Input, Ground);
			if (K % 20 == 19 && std::fabs(Drive->Crank - Before) < 1)
			{
				const double Rpm = Drive->Crank * 30 / 3.14159265358979, Turns = Rpm / P.FanRefRpm;
				const double Loss = P.EngineFriction + P.EngineFrictionPerRpm * Rpm;
				std::printf("%.3f %.4f %.4f\n", Rpm, Drive->Fuel * (Read(X, Y, Rpm) + Loss),
					Drive->EngineTorque + Loss + P.FanPower[0] * Turns * Turns * Turns / Drive->Crank);
			}
		}
		return 0;
	}
}

int main(int Argc, char** Argv)
{
	if (Argc == 3 && std::string(Argv[1]) == "drive") { return Match(Argv[2]); }
	FEngineHeat Heat;
	std::vector<double> CurveRpm, CurveNm, Friction;
	std::vector<FHeatSeen> Load;
	double IdleRpm = 0, IdlePower = 0, Now = 0, Played = 0;
	for (std::string Word; std::cin >> Word;)
	{
		if (Word == "value")
		{
			std::string Name;
			int N = 0;
			std::cin >> Name >> N;
			std::vector<double> V(N);
			for (double& X : V) { std::cin >> X; }
			if (!Heat.Set(Name.c_str(), V.data(), N)) { std::fprintf(stderr, "unknown value %s\n", Name.c_str()); return 1; }
			if (Name == "curve_rpm") { CurveRpm = V; }
			if (Name == "curve_nm") { CurveNm = V; }
			if (Name == "friction") { Friction = V; }
			continue;
		}
		if (const char* Missing = Heat.Missing()) { std::fprintf(stderr, "missing %s\n", Missing); return 1; }
		if (Word == "place")
		{
			double Air = 0;
			bool bWarm = false;
			std::cin >> Air >> bWarm;
			Heat.Place(Air, bWarm);
			Now = 0;
		}
		else if (Word == "load")
		{
			int N = 0;
			std::cin >> N;
			Load.assign(N, FHeatSeen());
			for (FHeatSeen& S : Load) { std::cin >> S.Rpm >> S.Torque >> S.Fuel >> S.Speed; }
			Played = 0;
		}
		else if (Word == "idle")
		{
			std::cin >> IdleRpm >> IdlePower;
			Load.clear();
		}
		else if (Word == "run")
		{
			double Seconds = 0, Step = 0, Every = 0;
			FHeatSeen Seen;
			std::cin >> Seconds >> Step >> Seen.Fans >> Seen.Air >> Seen.Regulator >> Every;
			const long long Steps = std::llround(Seconds / Step), Lines = std::llround(Every / Step);
			for (long long K = 1; K <= Steps; ++K)
			{
				if (!Load.empty())
				{
					const FHeatSeen& L = Load[static_cast<size_t>(Played * 50) % Load.size()];
					Seen.Rpm = L.Rpm; Seen.Torque = L.Torque; Seen.Fuel = L.Fuel; Seen.Speed = L.Speed;
					Played += Step;
				}
				else
				{
					const double Loss = Friction[0] + Friction[1] * IdleRpm + Heat.ColdDrag;
					Seen.Rpm = IdleRpm;
					Seen.bIgnition = IdleRpm > 0;
					Seen.Fuel = IdleRpm > 0 ? (Loss + IdlePower / (IdleRpm * 3.14159265358979 / 30)) / (Read(CurveRpm, CurveNm, IdleRpm) + Loss - Heat.ColdDrag) : 0;
				}
				Heat.Step(Step, Seen);
				Now += Step;
				if (K == Steps || (Lines > 0 && K % Lines == 0))
				{
					const auto& B = Heat.Book;
					std::printf("%.3f %.4f %.4f %.4f %.3f %d %d %.4f %.4f %.4f %.4f %.4f %.3f %.4f %.4f %.4f %.10g %.10g %.10g %.10g %.10g %.10g %.10g\n", Now, Heat.Water, Heat.Oil,
						Heat.OilPressure, Heat.ColdDrag, Heat.Overheated, Heat.Boiling, Heat.Lost, Heat.Heat[Heat.Hot], Heat.Heat[Heat.Block], Heat.Heat[Heat.Right], Heat.Heat[Heat.Left], Heat.Lever,
						Heat.AirFlow, Heat.FanFlow, Heat.Litres, B.Fuel, B.Work, B.Exhaust, B.Air, B.Surface, B.Steam, Heat.Stored());
				}
			}
			std::printf("end\n");
		}
		else if (Word == "speed")
		{
			double Step = 0, Sum = 0;
			std::cin >> Step;
			FHeatSeen Seen;
			Seen.Rpm = 2500; Seen.Fuel = 0.7;
			const int N = 1000000;
			const auto A = std::chrono::steady_clock::now();
			for (int K = 0; K < N; ++K) { Heat.Step(Step, Seen); Sum += Heat.Water; }
			std::printf("%.4f %.1f\nend\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - A).count() / N * 1e6, Sum / N);
		}
		else { std::fprintf(stderr, "bad word %s\n", Word.c_str()); return 1; }
	}
}
