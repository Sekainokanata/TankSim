// Runs the gunner's sight and the sight of the machine gun in the hull of UE/TankSim/Source/TankSim/Crew without Unreal, by commands from the standard input; check.py asks the questions.
//   sight_check <shots.txt> <crew.txt>
//   turn <0 gun, 1 mg> <range>                  -> turn drop range scale       (the knob set to a range and read again)
//   drop <turn deg>                             -> drop range scale
//   shoot <0 gun, 1 mg> <shell> <range set> <target distance>
//                                               -> how far over the target the shell passes, m (the spike lies on the target)
//   other <shell> <range>                       -> the range to set on the scale of the gun for this shell
//   reach <shell> <mil>                         -> range
//   light <mil>                                 -> part of the light
//   ball <distance>                             -> how far above and to the right of the spike of the KZF 2 the bullet passes, m; half of the field, mil
//   drawball <size> <file>                      -> the lines of the KZF 2 on a grey field
//   wheels <deg left> <deg up> <seconds>        -> what the gun has turned after that time, the largest rates
//   draw <turn> <size> <target distance> <file> -> the picture; the target is a tank 3.0 m wide and 2.5 m high, on the spike

#include "SightPicture.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <sstream>

using namespace Sight;

static bool ReadLines(const char* Name, const std::function<void(const std::string&, const std::vector<double>&)>& Take)
{
	std::ifstream File(Name);
	bool bAny = false;
	for (std::string Line; std::getline(File, Line);)
	{
		std::istringstream In(Line.substr(0, Line.find('#')));
		std::string Word;
		if (!(In >> Word)) { continue; }
		std::vector<double> V;
		for (double X; In >> X;) { V.push_back(X); }
		Take(Word, V);
		bAny = true;
	}
	return bAny;
}

/** Height of the shell over the line of sight at this distance. The bore points up by Mil. */
static double Pass(const Shot::FParams& P, int Shell, double Mil, double Distance)
{
	Shot::FFlight F;
	F.Kind = Shell;
	F.Muzzle = P.Shell[Shell].Speed;
	const double Up = Mil / MilPerRad;
	F.Speed = Shot::FVec(std::cos(Up), 0, std::sin(Up)) * F.Muzzle;
	double Last = 0, LastX = 0;
	while (F.Place.X < Distance)
	{
		LastX = F.Place.X;
		Last = F.Place.Z;
		F.Step(P, 1.0 / 1000, 0);
	}
	return Last + (F.Place.Z - Last) * (Distance - LastX) / (F.Place.X - LastX);
}

static double ToLine(FPoint P, FPoint A, FPoint B)
{
	const double X = B.X - A.X, Y = B.Y - A.Y, L = X * X + Y * Y;
	const double T = L > 0 ? std::min(std::max(((P.X - A.X) * X + (P.Y - A.Y) * Y) / L, 0.0), 1.0) : 0;
	return std::hypot(P.X - A.X - T * X, P.Y - A.Y - T * Y);
}

static void Draw(const FSight& S, double Turn, int Size, double Distance, const std::string& Name)
{
	// everything in the place it has now
	std::vector<FStroke> All = S.Pointer;
	const double C = std::cos(Turn / 180 * Shot::Pi), N = std::sin(Turn / 180 * Shot::Pi), Down = S.Drop(Turn);
	for (FStroke P : S.Plate)
	{
		for (FPoint& Q : P.Points) { Q = {Q.X * C - Q.Y * N, Q.X * N + Q.Y * C}; }
		All.push_back(P);
	}
	for (FStroke P : S.Spikes)
	{
		for (FPoint& Q : P.Points) { Q.Y -= Down; }
		All.push_back(P);
	}
	const int Sub = 3, Wide = Size * Sub;
	const double Scale = 2.08 * S.Radius() / Wide;       // mil per point
	std::vector<float> Ink(static_cast<size_t>(Wide) * Wide, 0.0f);
	for (const FStroke& P : All)
	{
		for (size_t K = 0; K + 1 < P.Points.size(); ++K)
		{
			const FPoint A = P.Points[K], B = P.Points[K + 1];
			const double W = S.Stroke / 2;
			auto Px = [&](double V) { return std::min(std::max(static_cast<int>(V / Scale + Wide / 2.0), 0), Wide - 1); };
			for (int Y = Px(-std::max(A.Y, B.Y) - W); Y <= Px(-std::min(A.Y, B.Y) + W); ++Y)
			{
				for (int X = Px(std::min(A.X, B.X) - W); X <= Px(std::max(A.X, B.X) + W); ++X)
				{
					const FPoint At{(X + 0.5 - Wide / 2.0) * Scale, -(Y + 0.5 - Wide / 2.0) * Scale};
					if (ToLine(At, A, B) <= W) { Ink[static_cast<size_t>(Y) * Wide + X] = 1; }
				}
			}
		}
		if (P.bFilled)
		{
			for (int Y = 0; Y < Wide; ++Y)
			{
				for (int X = 0; X < Wide; ++X)
				{
					const double U = (X + 0.5 - Wide / 2.0) * Scale, V = -(Y + 0.5 - Wide / 2.0) * Scale;
					bool bIn = false;
					for (size_t K = 0, J = P.Points.size() - 1; K < P.Points.size(); J = K++)
					{
						const FPoint A = P.Points[K], B = P.Points[J];
						if ((A.Y > V) != (B.Y > V) && U < (B.X - A.X) * (V - A.Y) / (B.Y - A.Y) + A.X) { bIn = !bIn; }
					}
					if (bIn) { Ink[static_cast<size_t>(Y) * Wide + X] = 1; }
				}
			}
		}
	}
	std::vector<unsigned char> Image(static_cast<size_t>(Size) * Size * 3);
	const double HalfWide = 1.5 / Distance * MilPerRad, High = 2.5 / Distance * MilPerRad;
	for (int Y = 0; Y < Size; ++Y)
	{
		for (int X = 0; X < Size; ++X)
		{
			double Sum[3] = {};
			for (int K = 0; K < Sub * Sub; ++K)
			{
				const int I = X * Sub + K % Sub, J = Y * Sub + K / Sub;
				const double U = (I + 0.5 - Wide / 2.0) * Scale, V = -(J + 0.5 - Wide / 2.0) * Scale, R = std::hypot(U, V), Over = V + Down;
				double Colour[3] = {0.62, 0.70, 0.78};                                  // sky
				if (Over < High * 0.4) { const double Far = std::min(1.0, 14 / (14 + High * 0.4 - Over)); Colour[0] = 0.40 + 0.18 * Far; Colour[1] = 0.36 + 0.24 * Far; Colour[2] = 0.22 + 0.36 * Far; }
				if (std::abs(U) < HalfWide * (Over > 0.2 * High ? 0.6 : 1) && Over < High / 2 && Over > -High / 2) { Colour[0] = 0.23; Colour[1] = 0.24; Colour[2] = 0.17; }
				const double Lit = R < S.Radius() ? S.Light(R) * (1 - Ink[static_cast<size_t>(J) * Wide + I]) : 0;
				for (int Q = 0; Q < 3; ++Q) { Sum[Q] += R < S.Radius() ? Colour[Q] * Lit * 0.87 + 0.026 : 0; }
			}
			for (int Q = 0; Q < 3; ++Q)
			{
				Image[(static_cast<size_t>(Y) * Size + X) * 3 + Q] = static_cast<unsigned char>(255 * std::pow(std::min(Sum[Q] / (Sub * Sub), 1.0), 1 / 1.6));
			}
		}
	}
	std::ofstream File(Name, std::ios::binary);
	File << "P6\n" << Size << " " << Size << "\n255\n";
	File.write(reinterpret_cast<const char*>(Image.data()), static_cast<std::streamsize>(Image.size()));
}

static void DrawBall(const FBallSight& S, int Size, const std::string& Name)
{
	std::ofstream File(Name, std::ios::binary);
	File << "P5\n" << Size << " " << Size << "\n255\n";
	const double Scale = 2.08 * S.Radius() / Size;
	for (int Y = 0; Y < Size; ++Y)
	{
		for (int X = 0; X < Size; ++X)
		{
			const FPoint At{(X + 0.5 - Size / 2.0) * Scale, -(Y + 0.5 - Size / 2.0) * Scale};
			bool bInk = std::hypot(At.X, At.Y) > S.Radius();
			for (const FStroke& L : S.Spikes)
			{
				for (size_t K = 0; K + 1 < L.Points.size(); ++K) { bInk = bInk || ToLine({At.X - S.Right, At.Y + S.Down}, L.Points[K], L.Points[K + 1]) <= S.Stroke / 2; }
			}
			File.put(static_cast<char>(bInk ? 0 : 180));
		}
	}
}

int main(int Count, char** Words)
{
	Shot::FParams P;
	FValues V;
	if (Count < 3
		|| !ReadLines(Words[1], [&](const std::string& Name, const std::vector<double>& X) { P.Set(Name.c_str(), X.data(), static_cast<int>(X.size())); })
		|| !ReadLines(Words[2], [&](const std::string& Name, const std::vector<double>& X) { V.Set(Name, X); }))
	{
		std::fprintf(stderr, "sight_check <shots.txt> <crew.txt>\n");
		return 1;
	}
	FSight S;
	FBallSight Ball;
	FWheels Hands;
	if (P.Missing() || !S.Init(V, P) || !Ball.Init(V, S) || !Hands.Init(V))
	{
		std::fprintf(stderr, "missing: %s\n", P.Missing() ? P.Missing() : V.Missing.c_str());
		return 1;
	}
	P.Wind[0] = P.Wind[1] = 0;                       // shots in the air the marks are for
	P.AirDensity = V.One("sight.air_density");
	P.AirTemperature = V.One("sight.air_temperature");
	for (std::string Line; std::getline(std::cin, Line);)
	{
		std::istringstream In(Line);
		std::string Word;
		In >> Word;
		if (Word == "turn")
		{
			int Scale = 0;
			double Range = 0;
			In >> Scale >> Range;
			const double Turn = S.TurnFor(static_cast<EScale>(Scale), Range);
			std::printf("%.3f %.4f %.3f %d\n", Turn, S.Drop(Turn), S.RangeAt(Turn), S.ScaleAt(Turn));
		}
		else if (Word == "drop")
		{
			double Turn = 0;
			In >> Turn;
			std::printf("%.4f %.3f %d\n", S.Drop(Turn), S.RangeAt(Turn), S.ScaleAt(Turn));
		}
		else if (Word == "shoot")
		{
			int Scale = 0, Shell = 0;
			double Range = 0, Distance = 0;
			In >> Scale >> Shell >> Range >> Distance;
			std::printf("%.4f\n", Pass(P, Shell, S.Drop(S.TurnFor(static_cast<EScale>(Scale), Range)), Distance));
		}
		else if (Word == "other" || Word == "reach")
		{
			int Shell = 0;
			double X = 0;
			In >> Shell >> X;
			std::printf("%.2f\n", Word == "reach" ? S.Reach(Shell, X) : S.Reach(Shot::ArmourPiercing, S.Raise(Shell, X)));
		}
		else if (Word == "light")
		{
			double Mil = 0;
			In >> Mil;
			std::printf("%.4f\n", S.Light(Mil));
		}
		else if (Word == "ball")
		{
			double Distance = 0;
			In >> Distance;
			// the gun level; the line over the spike starts at the front lens, beside the bore
			const std::vector<double>& Lens = V.List("ball.objective");
			std::printf("%.4f %.4f %.3f\n", Pass(P, Shot::Machine, 0, Distance) - (Lens[2] - Distance * std::tan(Ball.Down / MilPerRad)),
				Lens[1] - Distance * std::tan(Ball.Right / MilPerRad), Ball.Radius());
		}
		else if (Word == "drawball")
		{
			int Size = 0;
			std::string Name;
			In >> Size >> Name;
			DrawBall(Ball, Size, Name);
			std::printf("%s\n", Name.c_str());
		}
		else if (Word == "wheels")
		{
			double Left = 0, Up = 0, Seconds = 0, Gone[2] = {}, Top[2] = {};
			In >> Left >> Up >> Seconds;
			const int Steps = static_cast<int>(std::lround(Seconds * 60));
			for (int K = 0; K < Steps; ++K)
			{
				Hands.Want(Left / Steps, Up / Steps);
				Hands.Step(1.0 / 60);
				for (int Q = 0; Q < 2; ++Q) { Gone[Q] += Hands.Rate[Q] / 60; Top[Q] = std::max(Top[Q], std::abs(Hands.Rate[Q])); }
			}
			for (int K = 0; K < 60; ++K)
			{
				Hands.Step(1.0 / 60);
				for (int Q = 0; Q < 2; ++Q) { Gone[Q] += Hands.Rate[Q] / 60; }
			}
			std::printf("%.4f %.4f %.4f %.4f\n", Gone[0], Gone[1], Top[0], Top[1]);
		}
		else if (Word == "draw")
		{
			double Turn = 0, Distance = 0;
			int Size = 0;
			std::string Name;
			In >> Turn >> Size >> Distance >> Name;
			Draw(S, Turn, Size, Distance, Name);
			std::printf("%s\n", Name.c_str());
		}
	}
	return 0;
}
