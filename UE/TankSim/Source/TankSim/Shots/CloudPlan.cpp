#include "CloudPlan.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace Shot
{
	namespace
	{
		constexpr int PlanNx = FCloud::Nx, PlanNy = FCloud::Ny, PlanNz = FCloud::Nz;
		constexpr double PlanKeepsTurn = 0.25;       // as in Cloud.cpp
		constexpr double PlanAirHeat = 1005;     // J/(kg K), as in Cloud.cpp
		constexpr int WaveCount = 10;            // as in ShotCloud.ush
		constexpr int Coarsest = 14;             // rounds on the smallest level

		/** By its bits: compilers may take every number for a finite one. */
		bool IsNumber(float X)
		{
			std::uint32_t Bits = 0;
			std::memcpy(&Bits, &X, sizeof(Bits));
			return (Bits & 0x7f800000u) != 0x7f800000u;
		}

		void Four(FCloudPass& Q, int Slot, double A, double B, double C, double D)
		{
			Q.C[4 * Slot] = static_cast<float>(A);
			Q.C[4 * Slot + 1] = static_cast<float>(B);
			Q.C[4 * Slot + 2] = static_cast<float>(C);
			Q.C[4 * Slot + 3] = static_cast<float>(D);
		}
	}

	void FCloudPlan::Begin(const FCloud& From, FCloudStart& Out)
	{
		P = From.P;
		Land = From.Land;
		Tank = From.Tank;
		Origin = From.Origin;
		Frame = From.Frame;
		H = From.H;
		Clock = From.Clock;
		Number = Grown = Stepped = 0;
		bOver = From.bOver;
		bFirst = true;
		Half = 0;
		LastVolumes = 0;
		// from five cubes, which the flow of the cubes shows badly, to one and a quarter; the smaller the slower (Kolmogorov)
		Waves.clear();
		FDice Dice = From.Dice;
		double Power = 0;
		for (int K = 0; K < WaveCount; ++K)
		{
			const double Length = 5.0 * std::pow(0.25, (K + 0.5) / WaveCount), Share = std::cbrt(Length);
			const FVec D = FVec(Dice.Normal(), Dice.Normal(), Dice.Normal()).Unit();
			const FVec Way = D.Cross(FVec(Dice.Normal(), Dice.Normal(), Dice.Normal())).Unit() * Share;
			Waves.push_back({D * (2 * Pi / Length), Way, 2 * Pi * Dice.Flat(), 2 * Pi / Length});
			Power += Share * Share / 2 / 3;
		}
		for (FWave& W : Waves) { W.Way = W.Way * (1 / std::sqrt(Power)); }
		bNear = false;
		Marks.clear();
		Given.clear();
		News.clear();
		if (Land.Height.empty())
		{
			Land.Nx = Land.Ny = 2;
			Land.Grid = 1000;
			Land.X0 = Land.Y0 = -500;
			Land.Height.assign(4, 0.f);
			Land.Kind.assign(4, static_cast<unsigned char>(Field));
		}
		SmokeMass = From.SmokeMass();
		DustMass = From.DustMass();
		Fastest = From.Fastest();
		Thick = 1;
		Heard = {0, Clock, H, Origin};
		MiddleX = PlanNx / 2;
		MiddleY = PlanNy / 2;
		const int Count[3] = {PlanNx, PlanNy, PlanNz};
		for (int A = 0; A < 3; ++A)
		{
			Low[A] = Count[A];
			High[A] = 0;
		}
		Out.Air.resize(static_cast<size_t>(4 * FCloud::Size));
		Out.Matter.resize(static_cast<size_t>(2 * FCloud::Size));
		for (int N = 0; N < FCloud::Size; ++N)
		{
			float* Air = &Out.Air[static_cast<size_t>(4 * N)];
			float* Matter = &Out.Matter[static_cast<size_t>(2 * N)];
			for (int A = 0; A < 4; ++A) { Air[A] = From.F[A][static_cast<size_t>(N)]; }
			Matter[0] = From.F[FCloud::Smoke][static_cast<size_t>(N)];
			Matter[1] = From.F[FCloud::Dust][static_cast<size_t>(N)];
			if (P.SmokeOptics * Matter[0] + P.DustOptics * Matter[1] > 1e-3)
			{
				const int Place[3] = {N % PlanNx, N / PlanNx % PlanNy, N / (PlanNx * PlanNy)};
				for (int A = 0; A < 3; ++A)
				{
					Low[A] = std::min(Low[A], static_cast<double>(Place[A]));
					High[A] = std::max(High[A], Place[A] + 1.0);
				}
			}
		}
		Out.Heights = Land.Height;
		Out.Kinds.assign(Land.Kind.begin(), Land.Kind.end());
		Out.Loose.assign(Land.Height.size(), 0);
		for (size_t K = 0; K < Out.Loose.size() && From.Loose.size() == Out.Loose.size(); ++K) { Out.Loose[K] = static_cast<int>(From.Loose[K] * 1e5f); }
	}

	void FCloudPlan::Level(FCloudPass& Q, int Slot, int AtLevel) const
	{
		int X = PlanNx, Y = PlanNy, Z = PlanNz, First = 0;
		for (int K = 0; K < AtLevel; ++K)
		{
			First += (X + 2) * (Y + 2) * (Z + 2);
			X /= 2;
			Y /= 2;
			Z /= 2;
		}
		Four(Q, Slot, X + 2, Y + 2, Z + 2, First);
	}

	FCloudPass FCloudPlan::Make(int Kernel, int X, int Y, int Z) const
	{
		FCloudPass Q;
		Q.Kernel = Kernel;
		Q.Count[0] = X;
		Q.Count[1] = Y;
		Q.Count[2] = Z;
		Four(Q, 0, H, Dt, PlanKeepsTurn * H * Dt, Gravity);
		Four(Q, 1, Frame.X, Frame.Y, Frame.Z, P.AirDensity);
		Four(Q, 2, Origin.X, Origin.Y, Origin.Z, 1);
		Four(Q, 3, Origin.X, Origin.Y, Origin.Z, H);
		Four(Q, 4, Land.X0, Land.Y0, Land.Grid, P.Rough);
		Four(Q, 5, Land.Nx, Land.Ny, P.DustSink, P.DustThreshold);
		Four(Q, 6, P.Wind[0], P.Wind[1], P.SmokeOptics, P.DustOptics);
		Four(Q, 7, P.Soil[0].Rise, P.Soil[1].Rise, P.Soil[2].Rise, P.AirTemperature);
		Level(Q, 8, 0);
		Level(Q, 9, 1);
		Four(Q, 11, SunWay.X, SunWay.Y, SunWay.Z, Margin);
		return Q;
	}

	void FCloudPlan::Add(std::vector<FCloudPass>& Out, int Kernel) const { Out.push_back(Make(Kernel, PlanNx, PlanNy, PlanNz)); }

	/** A pass over the small cubes, from one half of them to the other. */
	void FCloudPlan::AddFine(std::vector<FCloudPass>& Out, int Kernel, int From, int To, double Last) const
	{
		Out.push_back(Make(Kernel, PlanNx * Finer, PlanNy * Finer, PlanNz * Finer));
		FCloudPass& Q = Out.back();
		Four(Q, 10, From, To, LastVolumes > 0 ? 1 : 0, Last);
		// where the cloud can be by the end of this step, dust that has just been torn off included
		FVec Lowest, Highest;
		Reach(Lowest, Highest);
		const double More = 3 + Fastest * Dt / H;
		Four(Q, 8, Lowest.X - More, Lowest.Y - More, Lowest.Z - More, 0);
		Four(Q, 9, Highest.X + More, Highest.Y + More, Highest.Z + More, 0);
		if (LastVolumes > 0) { Q.C[4 * 2 + 3] = static_cast<float>(LastVolumes); }
		for (int K = 0; K < WaveCount && Kernel != CloudFineGive; ++K)
		{
			const FWave& W = Waves[static_cast<size_t>(K)];
			Four(Q, 12 + 2 * K, W.Along.X, W.Along.Y, W.Along.Z, std::fmod(W.Phase, 2 * Pi));
			Four(Q, 13 + 2 * K, W.Way.X, W.Way.Y, W.Way.Z, 0);
		}
	}

	/** Where ground and tank are, on all levels. */
	void FCloudPlan::Solids(std::vector<FCloudPass>& Out) const
	{
		Out.push_back(Make(CloudFloor, PlanNx, PlanNy, 1));
		FCloudPass Q = Make(CloudSolid, PlanNx + 2, PlanNy + 2, PlanNz + 2);
		const int Most = (FCloudPass::Slots - 12) / 4, Count = std::min(static_cast<int>(Tank.size()), Most);
		Q.C[4 * 10 + 3] = static_cast<float>(Count);
		for (int K = 0; K < Count; ++K)
		{
			const FBox& B = Tank[static_cast<size_t>(K)];
			Four(Q, 12 + 4 * K, B.Middle.X, B.Middle.Y, B.Middle.Z, 0);
			Four(Q, 13 + 4 * K, B.X.X, B.X.Y, B.X.Z, B.Half.X);
			Four(Q, 14 + 4 * K, B.Y.X, B.Y.Y, B.Y.Z, B.Half.Y);
			Four(Q, 15 + 4 * K, B.Z.X, B.Z.Y, B.Z.Z, B.Half.Z);
		}
		Out.push_back(Q);
		for (int K = 0; K < Levels; ++K)
		{
			FCloudPass O = Make(CloudOpen, (PlanNx >> K) + 2, (PlanNy >> K) + 2, (PlanNz >> K) + 2);
			Level(O, 8, K);
			if (K > 0)
			{
				Level(O, 9, K - 1);
				Out.push_back(O);
			}
			O.Kernel = CloudShare;
			Out.push_back(O);
		}
	}

	void FCloudPlan::Pressure(std::vector<FCloudPass>& Out, int AtLevel) const
	{
		FCloudPass Q = Make(CloudSmooth, (PlanNx >> AtLevel) + 2, (PlanNy >> AtLevel) + 2, (PlanNz >> AtLevel) + 2);
		Level(Q, 8, AtLevel);
		// from one half of the buffer to the other and back
		auto Smooth = [&](int Times)
		{
			Q.Kernel = CloudSmooth;
			for (int K = 0; K < Times; ++K)
			{
				Q.C[4 * 10] = static_cast<float>(K % 2);
				Q.C[4 * 10 + 1] = static_cast<float>(1 - K % 2);
				Out.push_back(Q);
			}
			Q.C[4 * 10] = Q.C[4 * 10 + 1] = 0.f;
		};
		if (AtLevel == Levels - 1)
		{
			Smooth(Coarsest);
			return;
		}
		Smooth(2);
		FCloudPass Down = Q;
		Down.Kernel = CloudRestrict;
		Level(Down, 9, AtLevel + 1);
		for (int A = 0; A < 3; ++A) { Down.Count[A] = ((A == 0 ? PlanNx : A == 1 ? PlanNy : PlanNz) >> (AtLevel + 1)) + 2; }
		Out.push_back(Down);
		FCloudPass Nothing = Down;
		Nothing.Kernel = CloudZero;
		Level(Nothing, 8, AtLevel + 1);
		Out.push_back(Nothing);
		Pressure(Out, AtLevel + 1);
		FCloudPass Up = Q;
		Up.Kernel = CloudProlong;
		Level(Up, 9, AtLevel + 1);
		Out.push_back(Up);
		Smooth(2);
	}

	/** Sums over CloudMatter (before; its cubes were so many times larger) and CloudMatterNew, and the correction of the mass. */
	void FCloudPlan::AddSums(std::vector<FCloudPass>& Out, double Volumes)
	{
		Out.push_back(Make(CloudColumns, PlanNx, PlanNy, 1));
		Out.push_back(Make(CloudRows, PlanNy, 1, 1));
		Out.push_back(Make(CloudTotal, 1, 1, 1));
		Out.back().C[4 * 2 + 3] = static_cast<float>(Volumes);
		Add(Out, CloudScale);
		Out.back().C[4 * 2 + 3] = static_cast<float>(Volumes);
		LastVolumes = Volumes;
	}

	void FCloudPlan::Give(const FPuff* Parts, int Count)
	{
		// as wide as all of them need to be, so that in their middle there is once their air and not several times: the speed stays theirs
		double Air = 0, Room = 0, Spread = 0;
		FVec Middle;
		for (int K = 0; K < Count; ++K)
		{
			Air += Parts[K].Air;
			Room += Parts[K].Radius * Parts[K].Radius * Parts[K].Radius;
			Middle = Middle + Parts[K].Place * Parts[K].Air;
		}
		if (Air <= 0) { return; }
		Middle = Middle * (1 / Air);
		for (int K = 0; K < Count; ++K)
		{
			const FVec D = Parts[K].Place - Middle;
			Spread += D.Dot(D) * Parts[K].Air / Air / 3;
		}
		const double Whole = std::cbrt(4 * Pi / 3 * Room / std::pow(2 * Pi, 1.5));
		for (int K = 0; K < Count; ++K)
		{
			Given.push_back({Parts[K], std::max(std::sqrt(std::max(Whole * Whole - Spread, 0.0)), 0.5 * Parts[K].Radius)});
		}
	}

	bool FCloudPlan::Holds(const FVec& Place, double Cubes) const
	{
		const FVec D = (Place - Origin) * (1 / H);
		return D.X > Cubes && D.Y > Cubes && D.Z > 0 && D.X < PlanNx - Cubes && D.Y < PlanNy - Cubes && D.Z < PlanNz - Cubes;
	}

	double FCloudPlan::Run(double Seconds, int Most, const FVec& Sun, std::vector<FCloudPass>& Out)
	{
		SunWay = Sun;
		bSummed = false;
		auto Empty = [&](int AtLevel)
		{
			FCloudPass Q = Make(CloudZero, (PlanNx >> AtLevel) + 2, (PlanNy >> AtLevel) + 2, (PlanNz >> AtLevel) + 2);
			Level(Q, 8, AtLevel);
			Out.push_back(Q);
		};
		if (bFirst)
		{
			bFirst = false;
			for (int K = 0; K < Levels; ++K) { Empty(K); }
			Solids(Out);
			if (bFine) { AddFine(Out, CloudFineBegin, 0, Half, 0.8); }
		}
		double Done = 0;
		if (bNear && !bOver)
		{
			// a wider grid around the middle of the cloud, where the wind has taken it by now
			bNear = false;
			const double Old = H, Wider = 1.25 * H;
			const FVec Was = Origin;
			FVec Start(Heard.Origin.X + MiddleX * Heard.H + Frame.X * (Clock - Heard.Clock) - PlanNx * Wider / 2,
				Heard.Origin.Y + MiddleY * Heard.H + Frame.Y * (Clock - Heard.Clock) - PlanNy * Wider / 2, 0);
			double Lowest = 1e9;
			for (int J = PlanNy / 5; J <= PlanNy * 4 / 5; J += 4)
			{
				for (int I = PlanNx / 5; I <= PlanNx * 4 / 5; I += 4) { Lowest = std::min(Lowest, Land.At(Start.X + I * Wider, Start.Y + J * Wider)); }
			}
			Start.Z = std::min(Lowest - Wider, Origin.Z);
			H = Wider;
			Origin = Start;
			Solids(Out);
			Empty(0);
			Add(Out, CloudRegrid);
			Four(Out.back(), 3, Was.X, Was.Y, Was.Z, Old);
			if (bFine)
			{
				AddFine(Out, CloudFineRegrid, Half, 1 - Half);
				Four(Out.back(), 3, Was.X, Was.Y, Was.Z, Old);
				Half = 1 - Half;
				Add(Out, CloudFineDown);
				Four(Out.back(), 10, Half, 0, 0, 0);
			}
			AddSums(Out, (Old * Old * Old) / (Wider * Wider * Wider));
			bSummed = true;
			Grown = Number + 1;
		}
		constexpr size_t Together = (FCloudPass::Slots - 12) / 3;
		for (size_t K = 0; K < Given.size() && Most > 0 && !bOver; K += Together)
		{
			Add(Out, CloudGive);
			const size_t Count = std::min(Given.size() - K, Together);
			Out.back().C[4 * 10 + 3] = static_cast<float>(Count);
			for (size_t N = 0; N < Count; ++N)
			{
				const FPuff& Q = Given[K + N].Puff;
				const double Wide = std::max(Given[K + N].Sigma, 0.7 * H), Per = 1 / (std::pow(2 * Pi, 1.5) * Wide * Wide * Wide), Rho = P.Density(Q.Place.Z);
				const FVec Moves = Q.Speed * (Q.Air / Rho * Per);
				const int Slot = 12 + 3 * static_cast<int>(N);
				Four(Out.back(), Slot, Q.Place.X, Q.Place.Y, Q.Place.Z, 0.5 / (Wide * Wide));
				Four(Out.back(), Slot + 1, Moves.X, Moves.Y, Moves.Z, Q.Heat * Per / (Rho * PlanAirHeat * P.AirTemperature));
				Four(Out.back(), Slot + 2, Q.Smoke * Per, Q.Dust * Per, 0, 0);
				News.push_back({Number + 1, Clock, Q.Place, 3 * Wide});
				Fastest = std::max(Fastest, Q.Speed.Size());
			}
			if (bFine)
			{
				const FCloudPass Same = Out.back();
				AddFine(Out, CloudFineGive, Half, 0, static_cast<double>(Count));
				std::copy(Same.C + 4 * 12, Same.C + 4 * FCloudPass::Slots, Out.back().C + 4 * 12);
			}
		}
		if (Most > 0) { Given.clear(); }
		for (int K = 0; K < Most && Done < Seconds - 1e-6 && !bOver; ++K)
		{
			Dt = std::min(std::min(std::max(4.0 * H / std::max(Fastest, 0.1), 0.004), Clock < 5 ? 0.05 : 0.1), Seconds - Done);
			Add(Out, CloudCurl);
			Add(Out, CloudTurn);
			Add(Out, CloudPush);
			if (bFine) { AddFine(Out, CloudFinePush, Half, 1 - Half); }
			Add(Out, CloudDiverge);
			Pressure(Out, 0);
			Pressure(Out, 0);
			Add(Out, CloudProject);
			Add(Out, CloudForth);
			Add(Out, CloudCarry);
			if (bFine)
			{
				Add(Out, CloudStir);
				AddFine(Out, CloudFineForth, 1 - Half, 0);
				AddFine(Out, CloudFineCarry, 1 - Half, Half);
				Add(Out, CloudFineDown);
				Four(Out.back(), 10, Half, 0, 0, 0);
				// eddies pass by about as fast as they turn
				for (FWave& W : Waves) { W.Phase += W.Rate * 0.1 * Fastest * Dt / H; }
			}
			AddSums(Out, 1);
			bSummed = true;
			Origin = Origin + Frame * Dt;
			Solids(Out);
			Clock += Dt;
			Done += Dt;
			++Stepped;
		}
		bOver = bOver || Clock > 60;
		if (bSummed) { Marks.push_back({++Number, Clock, H, Origin}); }
		if (Marks.size() > 16) { Marks.erase(Marks.begin()); }
		// the picture
		Add(Out, CloudLook);
		int Side = 0;
		auto Turn = [&](int Kernel, int Axis)
		{
			Add(Out, Kernel);
			Four(Out.back(), 10, Side, 1 - Side, Axis, 0);
			Side = 1 - Side;
		};
		for (int A = 0; A < 3; ++A) { Turn(CloudSoft, A); }
		Turn(CloudSun, 0);
		for (int A = 3; A < 6; ++A) { Turn(CloudSoft, A); }
		if (bFine) { AddFine(Out, CloudFineSun, Side, Half, 1); }
		AddFine(Out, CloudPicture, Side, Half, bFine ? 1 : 0);
		return Done;
	}

	bool FCloudPlan::Hear(const float* Numbers, int Of)
	{
		bool bGood = true;
		for (int N = 0; N < 16; ++N) { bGood = bGood && IsNumber(Numbers[N]); }
		// from and to along x, y, z; 1000 and -1 when there is nothing
		const float Ends[3][2] = {{Numbers[8], Numbers[9]}, {Numbers[13], Numbers[14]}, {Numbers[10], Numbers[11]}};
		const int Count[3] = {PlanNx, PlanNy, PlanNz};
		for (int A = 0; A < 3 && bGood; ++A)
		{
			bGood = (Ends[A][0] == 1000.f && Ends[A][1] == -1.f) || (Ends[A][0] >= 0 && Ends[A][0] <= Ends[A][1] && Ends[A][1] < static_cast<float>(Count[A]));
		}
		// masses, light taken in all and at the thickest place, speed; the middle; near the border or not
		for (const int N : {0, 1, 4, 6}) { bGood = bGood && Numbers[N] >= 0 && Numbers[N] < 1e9f; }
		bGood = bGood && Numbers[7] >= 0 && Numbers[7] < 1e4f && (Numbers[15] == 0.f || Numbers[15] == 1.f);
		bGood = bGood && Numbers[5] >= 0 && Numbers[5] <= Numbers[4] * PlanNx && Numbers[12] >= 0 && Numbers[12] <= Numbers[4] * PlanNy;
		if (!bGood) { return false; }
		size_t K = 0;
		while (K < Marks.size() && Marks[K].Number != Of) { ++K; }
		if (K == Marks.size()) { return false; }
		Heard = Marks[K];
		News.erase(std::remove_if(News.begin(), News.end(), [Of](const FNews& Q) { return Q.Number <= Of; }), News.end());
		Marks.erase(Marks.begin(), Marks.begin() + static_cast<std::ptrdiff_t>(K) + 1);
		const float *Mass = Numbers, *B = Numbers + 4, *C = Numbers + 8, *D = Numbers + 12;
		const double Room = Heard.H * Heard.H * Heard.H;
		SmokeMass = Mass[0] * Room;
		DustMass = Mass[1] * Room;
		Thick = B[2];
		// what has been given since then blows as well
		Fastest = std::max(static_cast<double>(B[3]), News.empty() ? 0.0 : Fastest);
		if (B[0] > 0)
		{
			MiddleX = B[1] / B[0];
			MiddleY = D[0] / B[0];
		}
		Low[0] = C[0];
		High[0] = C[1] + 1.0;
		Low[1] = D[1];
		High[1] = D[2] + 1.0;
		Low[2] = C[2];
		High[2] = C[3] + 1.0;
		bNear = Of >= Grown && D[3] > 0;
		bOver = Clock > 1.0 && (Thick < 0.03 || Clock > 60);
		return true;
	}

	void FCloudPlan::Reach(FVec& From, FVec& To) const
	{
		// the picture is smoothed over one cube more; the air moves in the frame of the grid
		const double Late = std::max(Clock - Heard.Clock, 0.0), More = 2 + Fastest * Late / H, Turn = Heard.H / H;
		const FVec Shift = (Heard.Origin + Frame * Late - Origin) * (1 / H);
		const double Off[3] = {Shift.X, Shift.Y, Shift.Z}, Count[3] = {static_cast<double>(PlanNx), static_cast<double>(PlanNy), static_cast<double>(PlanNz)};
		double A[3], B[3];
		for (int K = 0; K < 3; ++K)
		{
			const bool bNone = High[K] <= Low[K];
			A[K] = bNone ? 0 : std::min(std::max(std::floor(Low[K] * Turn + Off[K] - More), 0.0), Count[K]);
			B[K] = bNone ? 0 : std::min(std::max(std::ceil(High[K] * Turn + Off[K] + More), 0.0), Count[K]);
		}
		for (const FNews& Q : News)
		{
			const double Room = Q.Half / H + 2 + Fastest * (Clock - Q.Clock) / H;
			const FVec X = (Q.Place + Frame * (Clock - Q.Clock) - Origin) * (1 / H);
			const double At[3] = {X.X, X.Y, X.Z};
			for (int K = 0; K < 3; ++K)
			{
				A[K] = std::max(std::min(A[K], std::floor(At[K] - Room)), 0.0);
				B[K] = std::min(std::max(B[K], std::ceil(At[K] + Room)), Count[K]);
			}
		}
		From = {A[0], A[1], A[2]};
		To = {B[0], B[1], B[2]};
	}
}
