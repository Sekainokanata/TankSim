#include "Antenna.h"

#include <cmath>

namespace TigerDrive
{
	namespace
	{
		double Dot(const FVec& A, const FVec& B) { return A.X * B.X + A.Y * B.Y + A.Z * B.Z; }
		double Size(const FVec& A) { return std::sqrt(Dot(A, A)); }
		constexpr double Lowest = 0.02;      // Rod.Z: the foot bends to the horizontal, not into the roof
		constexpr double Fastest = 40;       // 1/s
	}

	FAntenna::FTouch FAntenna::Deepest(const FParams& P, const FVec& Rod, double Traverse, double Elevation)
	{
		FTouch Best;
		const double C = std::cos(Traverse), S = std::sin(Traverse), Ce = std::cos(Elevation), Se = std::sin(Elevation);
		// frame of the turret: from its axis, as at 0 deg
		auto In = [&](const FVec& V) { return FVec(C * V.X + S * V.Y, C * V.Y - S * V.X, V.Z); };
		auto Out = [&](const FVec& V) { return FVec(C * V.X - S * V.Y, C * V.Y + S * V.X, V.Z); };
		// frame of the gun: from the trunnions
		auto Down = [&](const FVec& V) { return FVec(Ce * V.X + Se * V.Z, V.Y, Ce * V.Z - Se * V.X); };
		auto Up = [&](const FVec& V) { return FVec(Ce * V.X - Se * V.Z, V.Y, Ce * V.Z + Se * V.X); };
		const FVec Foot = In(FVec(P.AntennaFoot[0] - P.TurretAxisX, P.AntennaFoot[1], P.AntennaFoot[2])), Way = In(Rod);
		const FVec Trunnion(P.GunTrunnion[0], 0, P.GunTrunnion[1]);
		constexpr int Points = 48;
		for (int K = 1; K <= Points; ++K)
		{
			// closer together near the foot, where the shapes pass over it
			const double T = static_cast<double>(K) / Points, Along = P.AntennaLength * T * (0.4 + 0.6 * T);
			const double Radius = P.AntennaRadius * (1 - 0.75 * T);
			const FVec At = Foot + Way * Along, Gun = Down(At - Trunnion);
			// the barrel: radius over the length, as a chain of cones
			const double Place = (Gun.X - P.BarrelFrom) / P.BarrelStep;
			if (Place >= 0 && Place < BarrelPoints - 1)
			{
				const int I = static_cast<int>(Place);
				const double R = P.Barrel[I] + (P.Barrel[I + 1] - P.Barrel[I]) * (Place - I), From = std::hypot(Gun.Y, Gun.Z);
				const double Deep = R + Radius - From;
				if (Deep > Best.Depth)
				{
					Best.Depth = Deep;
					Best.Along = Along;
					Best.Out = Out(Up(From > 1e-6 ? FVec(0, Gun.Y / From, Gun.Z / From) : FVec(0, 1, 0)));
				}
			}
			// mantlet, turret and what it carries: bodies between planes, all with the same normals
			for (int B = 0; B < Bodies; ++B)
			{
				const FVec V = B == 0 ? Gun : At;
				double Most = -1e9;
				int Side = 0;
				for (int N = 0; N < BodyPlanes; ++N)
				{
					const double* Q = P.BodyNormals + 3 * N;
					const double Off = Q[0] * V.X + Q[1] * V.Y + Q[2] * V.Z - P.BodyReach[B * BodyPlanes + N];
					if (Off > Most)
					{
						Most = Off;
						Side = N;
						if (Radius - Most <= Best.Depth) { break; }
					}
				}
				if (Radius - Most > Best.Depth)
				{
					const double* Q = P.BodyNormals + 3 * Side;
					const FVec Normal(Q[0], Q[1], Q[2]);
					Best.Depth = Radius - Most;
					Best.Along = Along;
					Best.Out = Out(B == 0 ? Up(Normal) : Normal);
				}
			}
		}
		return Best;
	}

	double FAntenna::Depth(const FParams& P, double Traverse, double Elevation) const
	{
		return Deepest(P, Rod, Traverse, Elevation).Depth;
	}

	/** Turn the rod about its foot until nothing is inside it any more. */
	void FAntenna::Clear(const FParams& P, double Traverse, double Elevation)
	{
		for (int K = 0; K < 12; ++K)
		{
			const FTouch T = Deepest(P, Rod, Traverse, Elevation);
			if (T.Depth <= 1e-4) { return; }
			// the part of the normal that turns the rod
			FVec Side = T.Out - Rod * Dot(T.Out, Rod);
			const double Share = Size(Side);
			if (Share < 0.05) { Side = Rod * -Rod.Z + FVec(0, 0, 1); }
			const double Angle = T.Depth / (T.Along * (Share < 0.2 ? 0.2 : Share));
			Rod = Rod + Side * ((Angle < 0.2 ? Angle : 0.2) / Size(Side));
			Rod.Z = Rod.Z < Lowest ? Lowest : Rod.Z;
			Rod = Rod * (1 / Size(Rod));
		}
	}

	void FAntenna::Place(const FParams& P, double Traverse, double Elevation)
	{
		Rod = FVec(0, 0, 1);
		Rate = FVec();
		LastTraverse = Traverse;
		LastElevation = Elevation;
		Clear(P, Traverse, Elevation);
	}

	void FAntenna::Step(const FParams& P, double Seconds, double Traverse, double Elevation, const FVec& Pull)
	{
		if (!(Seconds > 0) || P.AntennaLength <= 0) { return; }
		if (std::fabs(Traverse - LastTraverse) > 0.2 || std::fabs(Elevation - LastElevation) > 0.2 || Seconds > 0.5)
		{
			Place(P, Traverse, Elevation);       // a jump, not a motion
			return;
		}
		const int N = static_cast<int>(std::ceil(Seconds / 0.002 - 1e-9));
		const double Dt = Seconds / N;
		// stiff enough for its frequency when gravity pulls it over
		const double Spring = P.AntennaRate * P.AntennaRate + 9.81 * P.AntennaArm;
		for (int K = 1; K <= N; ++K)
		{
			const double Part = static_cast<double>(K) / N;
			const FVec Was = Rod;
			// back to upright in proportion to the angle, and what pulls at its centre of gravity
			FVec Turn = FVec(0, 0, 1) - Rod * Rod.Z;
			const double Sine = Size(Turn), Angle = std::atan2(Sine, Rod.Z);
			Turn = Sine > 1e-9 ? Turn * (Spring * Angle / Sine) : FVec();
			Turn = Turn + (Pull - Rod * Dot(Pull, Rod)) * P.AntennaArm;
			Rate = (Rate + Turn * Dt) * (1 / (1 + 2 * P.AntennaDamping * P.AntennaRate * Dt));
			Rod = Rod + Rate * Dt;
			Rod.Z = Rod.Z < Lowest ? Lowest : Rod.Z;
			Rod = Rod * (1 / Size(Rod));
			Clear(P, LastTraverse + (Traverse - LastTraverse) * Part, LastElevation + (Elevation - LastElevation) * Part);
			Rate = (Rod - Was) * (1 / Dt);
			Rate = Rate - Rod * Dot(Rate, Rod);
			const double Speed = Size(Rate);
			Rate = Speed > Fastest ? Rate * (Fastest / Speed) : Rate;
		}
		LastTraverse = Traverse;
		LastElevation = Elevation;
	}

	double FAntenna::Tilt() const { return std::asin(Rod.X < -1 ? -1 : Rod.X > 1 ? 1 : Rod.X); }
	double FAntenna::Roll() const { return std::atan2(-Rod.Y, Rod.Z); }
}
