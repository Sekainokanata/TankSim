// Runs the shots of UE/TankSim/Source/TankSim/Shots without Unreal, by commands from the standard input; check.py asks the questions.
//   shot_check <shots.txt>
//   set <name> <values>                         another value
//   fly <shell> <elevation deg>                 -> range, drift to the right, time, top, angle of fall deg, speed; air without wind
//   ground <shell> <soil> <speed> <angle deg>   -> what the way through flat ground gives
//   burst <kg TNT> <depth m> <soil>
//   throw <shell> <soil> <speed> <angle deg> <count>   -> the pieces, how high and how far they fly

#include "Ballistics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

using namespace Shot;

static bool Read(FParams& P, std::istream& In)
{
	std::string Name;
	if (!(In >> Name)) { return true; }
	std::vector<double> V;
	for (double X; In >> X;) { V.push_back(X); }
	return P.Set(Name.c_str(), V.data(), static_cast<int>(V.size()));
}

static void Print(const FHit& H)
{
	std::printf("leaves %d speed %.2f angle %.2f deepest %.3f time %.4f spent %.4g bursts %d burst_in %.4f thrown %.4g joule %.4g drift %.2f length %.3f radius %.3f depth %.3f volume %.4g\n",
		H.bLeaves, H.Speed.Size(), std::atan2(H.Speed.Z, H.Speed.X) * 180 / Pi, H.Deepest, H.Time, H.Spent, H.bBursts, H.BurstIn, H.Thrown,
		H.ThrownJoule, H.Drift.Size(), H.Crater.Length, H.Crater.Radius, H.Crater.Depth, H.Crater.Volume);
}

int main(int Count, char** Words)
{
	FParams P;
	std::ifstream File(Count > 1 ? Words[1] : "");
	for (std::string Line; std::getline(File, Line);)
	{
		std::istringstream In(Line);
		if (!Read(P, In)) { std::fprintf(stderr, "not understood: %s\n", Line.c_str()); return 1; }
	}
	if (const char* Name = P.Missing()) { std::fprintf(stderr, "missing: %s\n", Name); return 1; }
	for (std::string Line; std::getline(std::cin, Line);)
	{
		std::istringstream In(Line);
		std::string Word;
		In >> Word;
		if (Word == "set")
		{
			if (!Read(P, In)) { std::printf("not understood\n"); }
		}
		else if (Word == "fly")
		{
			FFlight F;
			double Up = 0, Top = 0;
			In >> F.Kind >> Up;
			F.Muzzle = P.Shell[F.Kind].Speed;
			F.Speed = FVec(std::cos(Up * Pi / 180), 0, std::sin(Up * Pi / 180)) * F.Muzzle;
			FFlight Was = F;
			const double Dt = 1.0 / 60;                      // as the game does
			while (F.Time < 200 && (F.Place.Z > 0 || F.Speed.Z > 0 || F.Time == 0))
			{
				Was = F;
				F.Step(P, Dt, 0);
				Top = std::max(Top, F.Place.Z);
			}
			const double A = Was.Place.Z / (Was.Place.Z - F.Place.Z);
			const FVec X = Was.Place + (F.Place - Was.Place) * A, V = Was.Speed + (F.Speed - Was.Speed) * A;
			std::printf("%.2f %.3f %.4f %.2f %.4f %.2f\n", X.X, -X.Y, Was.Time + A * Dt, Top, std::atan2(-V.Z, V.X) * 180 / Pi, V.Size());
		}
		else if (Word == "ground" || Word == "throw")
		{
			FFlight F;
			int Soil = 0, Number = 0;
			double Speed = 0, Angle = 0;
			In >> F.Kind >> Soil >> Speed >> Angle >> Number;
			F.Speed = FVec(std::cos(Angle * Pi / 180), 0, -std::sin(Angle * Pi / 180)) * Speed;
			const FHit H = Enter(P, F, {0, 0, 1}, Soil);
			if (Word == "ground") { Print(H); continue; }
			FDice Dice(7);
			std::vector<FPiece> Q;
			Throw(P, H, {0, 0, 1}, Soil, Number, 0.001, 1, Dice, Q);
			double Joule = 0, Fastest = 0, High = 0, Far = 0;
			for (FPiece& A : Q)
			{
				Joule += 0.5 * A.Mass * A.Speed.Dot(A.Speed);
				Fastest = std::max(Fastest, A.Speed.Size());
				for (int K = 0; K < 2000 && A.Place.Z >= 0; ++K)
				{
					Fly(P, A, {}, 0.01);
					High = std::max(High, A.Place.Z);
				}
				Far = std::max(Far, std::hypot(A.Place.X, A.Place.Y));
			}
			std::printf("pieces %d joule %.4g fastest %.2f high %.2f far %.2f\n", static_cast<int>(Q.size()), Joule, Fastest, High, Far);
		}
		else if (Word == "burst")
		{
			double Charge = 0, Depth = 0;
			int Soil = 0;
			In >> Charge >> Depth >> Soil;
			Print(Burst(P, Charge, {0, 0, -Depth}, {0, 0, 1}, Depth, Soil));
		}
		std::fflush(stdout);
	}
	return 0;
}
