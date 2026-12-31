#include "SightPicture.h"

#include <algorithm>
#include <cmath>

namespace Sight
{
	namespace
	{
		constexpr double RangeStep = 50.0;       // m
		constexpr double Longest = 6000.0;       // m
		const char* const ScaleValues[2] = {"sight.gun_marks", "sight.mg_marks"};

		double Read(const std::vector<double>& Table, double X)
		{
			const double U = std::min(std::max(X, 0.0), static_cast<double>(Table.size() - 1));
			const size_t I = std::min(static_cast<size_t>(U), Table.size() - 2);
			return Table[I] + (Table[I + 1] - Table[I]) * (U - static_cast<double>(I));
		}

		/** Where a rising table reaches this value. */
		double Find(const std::vector<double>& Table, double Y)
		{
			const size_t I = static_cast<size_t>(std::upper_bound(Table.begin(), Table.end(), Y) - Table.begin());
			if (I == 0) { return 0; }
			if (I >= Table.size()) { return static_cast<double>(Table.size() - 1); }
			return static_cast<double>(I - 1) + (Y - Table[I - 1]) / (Table[I] - Table[I - 1]);
		}

		/** Height of the path over the line of the muzzle, at each step of the range. */
		void Fly(const Shot::FParams& P, int Shell, double Up, std::vector<double>& Out)
		{
			Shot::FFlight F;
			F.Kind = Shell;
			F.Muzzle = P.Shell[Shell].Speed;
			F.Speed = Shot::FVec(std::cos(Up), 0, std::sin(Up)) * F.Muzzle;
			Out.assign(1, 0.0);
			while (static_cast<double>(Out.size()) * RangeStep <= Longest && F.Time < 60)
			{
				const Shot::FFlight Was = F;
				F.Step(P, 1.0 / 60, 0);
				while (F.Place.X >= static_cast<double>(Out.size()) * RangeStep && static_cast<double>(Out.size()) * RangeStep <= Longest)
				{
					// between two steps the path is a piece of a parabola
					const double A = (static_cast<double>(Out.size()) * RangeStep - Was.Place.X) / (F.Place.X - Was.Place.X), T = F.Time - Was.Time;
					Out.push_back(Was.Place.Z + (F.Place.Z - Was.Place.Z) * A + 0.5 * Shot::Gravity * T * T * A * (1 - A));
				}
			}
		}

		FPoint At(double Radius, double Deg) { return {Radius * std::sin(Deg * Shot::Pi / 180), Radius * std::cos(Deg * Shot::Pi / 180)}; }

		FStroke Circle(FPoint Middle, double Radius, int Sides)
		{
			FStroke S;
			for (int K = 0; K <= Sides; ++K)
			{
				const FPoint P = At(Radius, 360.0 * K / Sides);
				S.Points.push_back({Middle.X + P.X, Middle.Y + P.Y});
			}
			return S;
		}

		/** Lines of a character in a box 4 wide and 6 high, as an engraver draws them. Every stroke ends with -1. */
		const std::vector<double>& Glyph(char C)
		{
			static const std::map<char, std::vector<double>> All = {
				{'0', {1,0, 0,1, 0,5, 1,6, 3,6, 4,5, 4,1, 3,0, 1,0, -1}},
				{'1', {0.8,4.6, 2.4,6, 2.4,0, -1}},
				{'2', {0,4.8, 0.4,5.6, 1.2,6, 2.8,6, 3.6,5.6, 4,4.8, 4,4, 3.6,3.2, 0,0, 4,0, -1}},
				{'3', {0,6, 4,6, 2,3.6, 3.2,3.4, 4,2.6, 4,1, 3,0, 1,0, 0,0.8, -1}},
				{'4', {2.6,6, 0,1.6, 4,1.6, -1, 3,3.4, 3,0, -1}},
				{'5', {3.8,6, 0.4,6, 0.2,3.4, 1,3.8, 2.8,3.8, 4,2.8, 4,1.2, 2.8,0, 1,0, 0,0.8, -1}},
				{'6', {3.2,6, 0.6,3, 0,1.6, 0.4,0.6, 1.4,0, 2.6,0, 3.6,0.6, 4,1.8, 3.6,3, 2.6,3.6, 1.4,3.6, 0.6,3, -1}},
				{'7', {0,6, 4,6, 1.4,0, -1}},
				{'8', {1.2,3.3, 0.3,4, 0.3,5.2, 1.2,6, 2.8,6, 3.7,5.2, 3.7,4, 2.8,3.3, 1.2,3.3, 0,2.4, 0,1, 1.2,0, 2.8,0, 4,1, 4,2.4, 2.8,3.3, -1}},
				{',', {1.2,0.4, 0.8,-0.8, -1}},
				{'.', {1,0, 1.3,0, -1}},
				{'c', {3.4,3.4, 2.6,4, 1,4, 0,3, 0,1, 1,0, 2.6,0, 3.4,0.6, -1}},
				{'m', {0,0, 0,4, -1, 0,3, 0.8,4, 1.6,4, 2.2,3.2, 2.2,0, -1, 2.2,3.2, 3,4, 3.8,4, 4.4,3.2, 4.4,0, -1}},
				{'M', {0,0, 0,6, 2.2,2, 4.4,6, 4.4,0, -1}},
				{'G', {4,5, 3,6, 1,6, 0,5, 0,1, 1,0, 3,0, 4,1, 4,2.8, 2.2,2.8, -1}},
				{' ', {}}};
			return All.at(C);
		}

		double Wide(char C) { return C == ',' || C == '.' ? 2.4 : C == ' ' ? 2.5 : C == 'm' || C == 'M' ? 6.0 : 5.4; }

		/** Text whose middle stands at an angle of the plate, its top outwards. */
		void Write(std::vector<FStroke>& Out, const std::string& Text, double Radius, double Deg, double High)
		{
			double Length = -1.4;
			for (const char C : Text) { Length += Wide(C); }
			const FPoint Middle = At(Radius, Deg), Up = At(1, Deg), Right = {Up.Y, -Up.X};
			double X = -Length / 2;
			for (const char C : Text)
			{
				const std::vector<double>& G = Glyph(C);
				FStroke S;
				for (size_t K = 0; K < G.size();)
				{
					if (G[K] == -1)
					{
						Out.push_back(S);
						S.Points.clear();
						++K;
						continue;
					}
					const double U = (X + G[K]) * High / 6, W = (G[K + 1] - 3) * High / 6;
					S.Points.push_back({Middle.X + Right.X * U + Up.X * W, Middle.Y + Right.Y * U + Up.Y * W});
					K += 2;
				}
				X += Wide(C);
			}
		}
	}

	bool FValues::Has(const std::string& Name, size_t Count)
	{
		const auto Found = All.find(Name);
		const bool bGood = Found != All.end() && Found->second.size() == Count;
		if (!bGood && Missing.empty())
		{
			Missing = Name;
		}
		return bGood;
	}

	bool FSight::Init(FValues& V, const Shot::FParams& Given)
	{
		bool bGood = V.Has("sight.gun_marks", 41) && V.Has("sight.mg_marks", 13) && V.Has("sight.hole_radius", 4) && V.Has("sight.hole_front", 4)
			&& V.Has("sight.name_angles", 2) && V.Has("sight.pointer", 2);
		for (const char* Name : {"power", "field", "ring", "dot", "digits", "digit_high", "names", "spacing", "main_spike", "side_spike", "line_top", "stroke", "pupil", "air_density", "air_temperature"})
		{
			bGood = bGood && V.Has(std::string("sight.") + Name, 1);
		}
		if (!bGood)
		{
			return false;
		}
		Enlarge = V.One("sight.power");
		Field = std::atan(V.One("sight.field") / 2000.0) * MilPerRad;
		Stroke = V.One("sight.stroke");
		for (int K = 0; K < 2; ++K) { Marks[K] = V.List(ScaleValues[K]); }

		Shot::FParams P = Given;                 // the marks are for still air as in a firing table, not for the weather of the day
		P.Wind[0] = P.Wind[1] = 0;
		P.AirDensity = V.One("sight.air_density");
		P.AirTemperature = V.One("sight.air_temperature");
		for (int Shell = 0; Shell < Shot::ShellKinds; ++Shell)
		{
			// The path fired level tells how far it falls; raised by that angle it is a little longer, so once more from there.
			std::vector<double> Path;
			std::vector<double>& Out = Raised[Shell];
			Fly(P, Shell, 0, Path);
			Out.assign(1, 0.0);
			for (size_t K = 1; K < Path.size(); ++K)
			{
				Out.push_back(std::atan(-Path[K] / (static_cast<double>(K) * RangeStep)));
			}
			std::vector<double> Off;             // what is still missing at the ranges of some angles
			std::vector<size_t> Knots;
			for (size_t K = 0; K < Out.size(); K += 10)
			{
				double Up = Out[K];
				for (int Round = 0; Round < 4 && K > 0; ++Round)
				{
					Fly(P, Shell, Up, Path);
					if (Path.size() <= K) { break; }
					Up -= std::atan(Path[K] / (static_cast<double>(K) * RangeStep));
				}
				Knots.push_back(K);
				Off.push_back(Up - Out[K]);
			}
			for (size_t K = 1; K < Out.size(); ++K)
			{
				Out[K] = (Out[K] + Read(Off, static_cast<double>(K) / 10.0)) * MilPerRad;
			}
		}

		// light: points of the pupil from which the way through all four steps is free
		const std::vector<double>&Radii = V.List("sight.hole_radius"), &Fronts = V.List("sight.hole_front");
		const double Pupil = V.One("sight.pupil");
		Lit.clear();
		for (int Mil = 0; Mil <= static_cast<int>(Field) + 2; ++Mil)
		{
			const double Slope = std::tan(Mil / MilPerRad);
			int Free = 0;
			for (int I = -40; I <= 40; ++I)
			{
				for (int J = -40; J <= 40; ++J)
				{
					const double X = Pupil * I / 40, Y = Pupil * J / 40;
					bool bThrough = X * X + Y * Y <= Pupil * Pupil && X * X + Y * Y <= Radii[0] * Radii[0];
					for (size_t K = 0; K < Radii.size() && bThrough; ++K)
					{
						const double Gone = X + Slope * Fronts[K];
						bThrough = Gone * Gone + Y * Y <= Radii[K] * Radii[K];
					}
					Free += bThrough;
				}
			}
			Lit.push_back(Free);
		}
		for (size_t K = Lit.size(); K-- > 0;) { Lit[K] /= Lit[0]; }
		Draw(V);
		return true;
	}

	double FSight::Raise(int Shell, double Range) const { return Read(Raised[Shell], Range / RangeStep); }

	double FSight::Reach(int Shell, double Mil) const { return Find(Raised[Shell], Mil) * RangeStep; }

	double FSight::TurnFor(EScale Scale, double Range) const { return Read(Marks[Scale], Range / 100.0); }

	EScale FSight::ScaleAt(double Turn) const { return Turn < (Marks[Gun].back() + Marks[MachineGun].front()) / 2 ? Gun : MachineGun; }

	double FSight::RangeAt(double Turn) const { return 100.0 * Find(Marks[ScaleAt(Turn)], Turn); }

	double FSight::Drop(double Turn) const
	{
		const double A = Marks[Gun].back(), B = Marks[MachineGun].front();
		if (Turn > A && Turn < B)                // the cam goes back
		{
			return Raise(Shot::ArmourPiercing, LastRange(Gun)) * (B - Turn) / (B - A);
		}
		return Raise(ScaleAt(Turn) == Gun ? Shot::ArmourPiercing : Shot::Machine, RangeAt(Turn));
	}

	double FPicture::Light(double Mil) const { return Read(Lit, Mil); }

	void FSight::Draw(const FValues& V)
	{
		Plate.clear();
		Spikes.clear();
		Pointer.clear();
		const double Ring = V.One("sight.ring"), High = V.One("sight.digit_high");
		for (int Scale = 0; Scale < 2; ++Scale)
		{
			for (size_t K = 0; K < Marks[Scale].size(); ++K)
			{
				Plate.push_back(Circle(At(Ring, Marks[Scale][K]), V.One("sight.dot"), 10));
				if (K % 2 == 0)
				{
					Write(Plate, std::to_string(K), V.One("sight.digits"), Marks[Scale][K], High);
				}
			}
			Write(Plate, Scale == Gun ? "8,8 cm" : "M.G.", V.One("sight.names"), V.List("sight.name_angles")[static_cast<size_t>(Scale)], High);
		}
		const double Tip = V.List("sight.pointer")[0], Half = V.List("sight.pointer")[1];
		Pointer.push_back({{{0, Tip}, {-Half, Field + 3}, {Half, Field + 3}}, true});

		const double Main = V.One("sight.main_spike"), Side = V.One("sight.side_spike");
		Spikes.push_back({{{0, 0}, {Main / 2, -Main}, {-Main / 2, -Main}, {0, 0}}, false});
		for (const int K : {-3, -2, -1, 1, 2, 3})
		{
			const double X = K * V.One("sight.spacing");
			Spikes.push_back({{{X - Side / 2, -Side}, {X, 0}, {X + Side / 2, -Side}}, false});
		}
		Spikes.push_back({{{0, -V.One("sight.line_top")}, {0, -2 * Field}}, false});      // to the edge of the field
	}

	bool FBallSight::Init(FValues& V, const FSight& Tables)
	{
		if (!V.Has("ball.power", 1) || !V.Has("ball.field", 1) || !V.Has("ball.zero", 1) || !V.Has("ball.objective", 3) || !V.Has("ball.spike", 2)
			|| !V.Has("ball.gap", 1) || !V.Has("ball.stroke", 1))
		{
			return false;
		}
		Enlarge = V.One("ball.power");
		Field = 0.5 * V.One("ball.field") * MilPerDeg;
		Stroke = V.One("ball.stroke");
		Zero = V.One("ball.zero");
		Lit.assign(2, 1.0);
		// the lens is beside the bore: this much to the left and up
		const std::vector<double>& Lens = V.List("ball.objective");
		Right = Lens[1] / Zero * MilPerRad;
		Down = Tables.Raise(Shot::Machine, Zero) + Lens[2] / Zero * MilPerRad;

		const double Half = V.List("ball.spike")[0] / 2, High = V.List("ball.spike")[1], Gap = V.One("ball.gap") / 2;
		Spikes = {{{{0, 0}, {Half, -High}, {-Half, -High}, {0, 0}}, false},
			{{{0, -High}, {0, -3 * Field}}, false},
			{{{-3 * Field, 0}, {-Gap, 0}}, false},
			{{{Gap, 0}, {3 * Field, 0}}, false}};
		return true;
	}

	bool FWheels::Init(FValues& V)
	{
		if (!V.Has("sight.traverse_turn", 1) || !V.Has("sight.elevation_turn", 1) || !V.Has("sight.turns", 1))
		{
			return false;
		}
		Limit(V.One("sight.traverse_turn") * V.One("sight.turns"), V.One("sight.elevation_turn") * V.One("sight.turns"));
		return true;
	}

	void FWheels::Limit(double Traverse, double Elevation)
	{
		Fastest[0] = Traverse;
		Fastest[1] = Elevation;
	}

	void FWheels::Want(double ToLeft, double Up)
	{
		// no more than half a second of cranking ahead, so that the gun stops soon after the hand does
		Left[0] = std::min(std::max(Left[0] + ToLeft, -0.5 * Fastest[0]), 0.5 * Fastest[0]);
		Left[1] = std::min(std::max(Left[1] + Up, -0.5 * Fastest[1]), 0.5 * Fastest[1]);
	}

	void FWheels::Step(double Dt)
	{
		for (int K = 0; K < 2; ++K)
		{
			const double Go = Dt > 0 ? Left[K] * (1 - std::exp(-Dt / 0.08)) / Dt : 0;
			Rate[K] = std::min(std::max(Go, -Fastest[K]), Fastest[K]);
			Left[K] -= Rate[K] * Dt;
		}
	}
}
