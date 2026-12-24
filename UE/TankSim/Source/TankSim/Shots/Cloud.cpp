#include "Cloud.h"

#include <algorithm>
#include <cmath>

namespace Shot
{
	namespace
	{
		constexpr double AirHeat = 1005;         // J/(kg K)
		constexpr double Pressure = 101325;      // Pa
		constexpr double Mixing = 0.25;          // a puff gets this much wider for each metre it goes; measured on puffs and thermals 0.2 .. 0.3
		constexpr double Stirred = 0.06;         // the same for the eddies of the wind: sigma grows by about 0.1 m for each metre of wind close to the ground
		constexpr double KeepsTurn = 0.25;       // of the forces that hold small eddies together
		constexpr double AboveFoot = 0.35;       // part of a new grid below its middle
		constexpr double GasFuel = 4.5e6;        // J/kg that the gas of the powder still has when it meets air

		double Within(double X, double A, double B) { return std::min(std::max(X, A), B); }

		double AirThere(const FParams& P, double Height) { return P.Density(Height); }
	}

	// -------------------------------------------------------------- puffs ----

	void FPuff::Step(const FParams& P, double Dt, double Ground, double Free, const FVec& Around)
	{
		const bool bWind = Ground > -1e8;
		const double Rho = AirThere(P, Place.Z), V = (Speed - Around).Size();
		const FVec Wind = bWind ? P.WindAt(std::max(Place.Z - Ground, 0.1)) : FVec();
		// size: the air in it and what the heat has widened
		const double Volume = Air / Rho + Heat / (Rho * AirHeat * P.AirTemperature);
		Radius = std::cbrt(Volume * 3 / (4 * Pi));
		const double More = 4 * Pi * Radius * Radius * (Mixing * V + Stirred * Wind.Size()) * Free * Dt * Rho;
		const double Lift = Gravity * (Heat / (AirHeat * P.AirTemperature) - Dust) * Dt;             // N s: weight of the air it takes the place of
		Speed = (Speed * Air + FVec(0, 0, Lift)) * (1 / (Air + More));
		Air += More;
		Place = Place + (Speed + Wind) * Dt;
		if (bWind)
		{
			Dust *= std::exp(-P.DustSink * Dt / std::max(Radius, 0.05));
			if (Place.Z < Ground + 0.4 * Radius)
			{
				Place.Z = Ground + 0.4 * Radius;
				Speed.Z = std::max(Speed.Z, 0.0);
			}
		}
	}

	void Together(const FParams& P, FPuff* Puffs, const double* Grounds, int Count, double Dt, FDice& Dice)
	{
		struct FPair { int A, B; double Of, Into; };        // part of the surface of A that lies in B, and of B in A
		std::vector<FPair> Pairs;
		std::vector<double> Free(static_cast<size_t>(Count), 1.0), Sum(static_cast<size_t>(Count), 0.0);
		std::vector<FVec> Around(static_cast<size_t>(Count));
		auto Inside = [](double Ra, double Rb, double Way) { return Within((Rb * Rb - (Way - Ra) * (Way - Ra)) / (4 * Way * Ra), 0, 1); };
		// in the order of their western borders each one only has to look at those that begin before it ends
		std::vector<int> Order(static_cast<size_t>(Count));
		for (int K = 0; K < Count; ++K) { Order[static_cast<size_t>(K)] = K; }
		auto West = [Puffs](int K) { return Puffs[K].Place.X - Puffs[K].Radius; };
		std::sort(Order.begin(), Order.end(), [&West](int A, int B) { return West(A) < West(B); });
		for (size_t First = 0; First < Order.size(); ++First)
		{
			const int A = Order[First];
			const FPuff& Q = Puffs[A];
			for (size_t Second = First + 1; Second < Order.size() && West(Order[Second]) < Q.Place.X + Q.Radius; ++Second)
			{
				const int B = Order[Second];
				const FPuff& O = Puffs[B];
				const double Reach = Q.Radius + O.Radius, Dx = Q.Place.X - O.Place.X, Dy = Q.Place.Y - O.Place.Y, Dz = Q.Place.Z - O.Place.Z;
				if (Dx * Dx + Dy * Dy + Dz * Dz >= Reach * Reach) { continue; }
				const double Way = std::max(std::sqrt(Dx * Dx + Dy * Dy + Dz * Dz), 1e-3);
				Pairs.push_back({A, B, Inside(Q.Radius, O.Radius, Way), Inside(O.Radius, Q.Radius, Way)});
			}
		}
		for (const FPair& Q : Pairs)
		{
			const size_t A = static_cast<size_t>(Q.A), B = static_cast<size_t>(Q.B);
			Free[A] *= 1 - Q.Of;
			Free[B] *= 1 - Q.Into;
			Sum[A] += Q.Of;
			Sum[B] += Q.Into;
			Around[A] = Around[A] + Puffs[Q.B].Speed * Q.Of;
			Around[B] = Around[B] + Puffs[Q.A].Speed * Q.Into;
		}
		for (size_t K = 0; K < Around.size(); ++K) { Around[K] = Around[K] * (Sum[K] > 0 ? (1 - Free[K]) / Sum[K] : 0.0); }
		// as much air goes one way as the other: nothing is lost
		for (const FPair& Q : Pairs)
		{
			FPuff& A = Puffs[Q.A];
			FPuff& B = Puffs[Q.B];
			const double Rho = AirThere(P, A.Place.Z);
			auto Takes = [&](const FPuff& O, size_t K, double Part)
			{
				return Sum[K] > 0 ? 4 * Pi * O.Radius * O.Radius * Mixing * (O.Speed - Around[K]).Size() * (1 - Free[K]) * Part / Sum[K] * Dt * Rho : 0.0;
			};
			const double Mass = std::min(Takes(A, static_cast<size_t>(Q.A), Q.Of) + Takes(B, static_cast<size_t>(Q.B), Q.Into), 0.2 * std::min(A.Air, B.Air));
			if (Mass <= 0) { continue; }
			const double Fa = Mass / A.Air, Fb = Mass / B.Air;
			auto Swap = [Fa, Fb](double& X, double& Y)
			{
				const double Over = Fa * X - Fb * Y;
				X -= Over;
				Y += Over;
			};
			Swap(A.Smoke, B.Smoke);
			Swap(A.Dust, B.Dust);
			Swap(A.Heat, B.Heat);
			const FVec Push = (A.Speed - B.Speed) * Mass;
			A.Speed = A.Speed - Push * (1 / A.Air);
			B.Speed = B.Speed + Push * (1 / B.Air);
		}
		// eddies as large as the puff push it about, a quarter as fast as it goes; what one gets the others of its jet lose
		std::vector<FVec> Kick(static_cast<size_t>(Count));
		for (int K = 0; K < Count; ++K)
		{
			const FPuff& Q = Puffs[K];
			const double V = P.MgUnsteady * Q.Speed.Size();
			if (V > 0.02) { Kick[static_cast<size_t>(K)] = FVec(Dice.Normal(), Dice.Normal(), Dice.Normal()) * (V * std::sqrt(std::min(2 * Dt * V / std::max(Q.Radius, 0.05), 1.0))); }
		}
		for (const FPair& Q : Pairs)
		{
			const size_t A = static_cast<size_t>(Q.A), B = static_cast<size_t>(Q.B);
			const double Ma = Puffs[Q.A].Air, Mb = Puffs[Q.B].Air;
			const FVec Push = (Kick[A] * (Q.Of / Sum[A]) - Kick[B] * (Q.Into / Sum[B])) * (Ma * Mb / (Ma + Mb));
			Puffs[Q.A].Speed = Puffs[Q.A].Speed + Push * (1 / Ma);
			Puffs[Q.B].Speed = Puffs[Q.B].Speed - Push * (1 / Mb);
		}
		for (int K = 0; K < Count; ++K) { Puffs[K].Step(P, Dt, Grounds[K], Free[static_cast<size_t>(K)], Around[static_cast<size_t>(K)]); }
	}

	void MachinePuffs(const FParams& P, const FVec& Tip, const FVec& Bore, FDice& Dice, FPuff (&Out)[MachineParts])
	{
		const FShell& S = P.Shell[Machine];
		FPuff Q;
		const double Energy = std::max(P.MgCharge * P.MgHeat * (1 - P.GunLoss) - 0.5 * S.Mass * S.Speed * S.Speed, 0.0);
		Q.Place = Tip;
		Q.Smoke = P.MgCharge * P.MgSmoke;
		Q.Heat = P.GunHot * Energy;
		Q.Air = P.MgCharge;
		Q.Speed = Bore * std::sqrt(2 * Energy / P.MgCharge);
		// the first metre at once
		for (int K = 0; K < 400 && Q.Speed.Size() > 15; ++K) { Q.Step(P, 0.02 / Q.Speed.Size()); }
		// by then its eddies have torn it apart: unlike parts, each with a way of its own; together they have the mass and the momentum of the whole
		const double Off = P.MgUnsteady * Q.Speed.Size();
		double Shares[MachineParts], All = 0;
		for (double& Share : Shares) { All += Share = std::exp(0.6 * Dice.Normal()); }
		FVec Drift, Aside;
		for (int K = 0; K < MachineParts; ++K)
		{
			const double Share = Shares[K] / All;
			FPuff& Part = Out[K];
			Part = Q;
			Part.Air *= Share;
			Part.Heat *= Share;
			Part.Smoke *= Share;
			Part.Radius *= std::cbrt(Share);
			Part.Speed = FVec(Dice.Normal(), Dice.Normal(), Dice.Normal()) * Off;
			Part.Place = FVec(Dice.Normal(), Dice.Normal(), Dice.Normal()) * (0.45 * Q.Radius);
			Drift = Drift + Part.Speed * Share;
			Aside = Aside + Part.Place * Share;
		}
		for (FPuff& Part : Out)
		{
			Part.Speed = Part.Speed - Drift + Q.Speed;
			Part.Place = Part.Place - Aside + Q.Place;
		}
	}

	void Splash(const FParams& P, const FHit& Hit, double Charge, const FVec& Normal, int Soil, int Count, FDice& Dice, std::vector<FPuff>& Out)
	{
		std::vector<FPiece> Pieces;
		Throw(P, Hit, Normal, Soil, Count, 0.001, 1.0, Dice, Pieces);
		const double Dust = Hit.Thrown * P.Soil[Soil].Dust, Gas = Hit.bBursts ? Charge : 0.0;
		// grains below 5 mm stop within the cloud and give it their momentum; the mass below a size grows with its root
		const double Fine = Hit.Thrown * std::sqrt(std::min(0.005 / P.Soil[Soil].Clod, 1.0));
		// the air inside the throng of the pieces when it is as wide as the crater is long, and the gas of the charge with the first air
		const double Wide = Hit.Crater.Radius + Hit.Crater.Length / 2, First = P.AirDensity * 4 * Pi / 3 * (Wide * Wide * Wide) + 8 * Gas;
		// soil and gas leave in rays, not evenly all round
		std::vector<double> Shares;
		double All = 0;
		for (size_t K = 0; K < Pieces.size(); ++K)
		{
			Shares.push_back(std::exp(Dice.Normal()));
			All += Shares.back();
		}
		for (size_t K = 0; K < Pieces.size(); ++K)
		{
			const FPiece& Piece = Pieces[K];
			FPuff Q;
			const double Share = Shares[K] / All, Own = Share * (Dust + Gas);
			Q.Place = Piece.Place;
			Q.Air = Own + Share * First;
			Q.Speed = Piece.Speed * std::min((Share * Fine + Own) / Q.Air, 1.0);
			if (Gas > 0)
			{
				// away from the ground, as wide as a half ball: the gas keeps a twentieth of the energy as motion
				const FVec Way = (Piece.Speed.Unit() + Normal * 0.6).Unit();
				Q.Speed = Q.Speed + Way * (std::sqrt(2 * 0.05 * Gas * 4.184e6 / (First + Dust + Gas)) * std::exp(0.8 * Dice.Normal()));
			}
			Q.Dust = Share * Dust;
			Q.Smoke = Share * Gas * P.BurstSmoke;
			Q.Heat = Share * Gas * 4.184e6 * P.BurstHeat;
			Out.push_back(Q);
		}
	}

	FMuzzleGas Discharge(const FParams& P, const FVec& Tip, const FVec& Bore, const FVec& Left, double Slowest)
	{
		FMuzzleGas M;
		const FShell& S = P.Shell[ArmourPiercing];
		const double G1 = P.GasGamma - 1, Cv = P.GasR / G1, Cp = Cv + P.GasR, Area = Pi * P.GunBore * P.GunBore / 4;
		const double Energy = P.GunCharge * P.GunHeat * (1 - P.GunLoss) - 0.5 * S.Mass * S.Speed * S.Speed;
		const double T0 = Energy / (P.GunCharge * Cv), P0 = P.GunCharge * P.GasR * T0 / P.GunVolume;
		M.Blast = P.GunBlast * Energy;
		const double C = std::cos(P.SideAngle), Sn = std::sin(P.SideAngle);
		const FVec Ways[3] = {Bore, Left * C - Bore * Sn, Left * -C - Bore * Sn};
		const double Shares[3] = {1 - P.SideShare, P.SideShare / 2, P.SideShare / 2};
		for (int K = 0; K < 3; ++K)
		{
			M.Puff[K].Place = K == 0 ? Tip : Tip - Bore * P.WindowBack + Ways[K] * P.GunBore;
			M.Puff[K].Speed = {};
		}
		double Gas = P.GunCharge;
		const double Dt = 1e-4;
		for (; M.Time < 0.2; M.Time += Dt)
		{
			const double Rest = Gas / P.GunCharge, Now = P0 * std::pow(Rest, P.GasGamma), T = T0 * std::pow(Rest, G1);
			if (Now > 1.05 * Pressure)
			{
				// the narrowest place is the bore: speed of sound there, or less at the end
				const double Ratio = std::max(Pressure / Now, std::pow(2 / (P.GasGamma + 1), P.GasGamma / G1));
				const double Flow = Area * Now * std::sqrt(2 * P.GasGamma / (G1 * P.GasR * T) * (std::pow(Ratio, 2 / P.GasGamma) - std::pow(Ratio, (P.GasGamma + 1) / P.GasGamma)));
				const double Speed = std::sqrt(2 * Cp * T * (1 - std::pow(Pressure / Now, G1 / P.GasGamma)));     // expanded to the pressure of the air
				const double Dm = std::min(Flow * Dt, Gas);
				Gas -= Dm;
				M.Empty = Gas > 0.1 * P.GunCharge ? M.Time : M.Empty;
				M.Momentum += Dm * Speed;
				const double Hot = Dm * std::max(P.GunHot * Cp * T - AirHeat * P.AirTemperature, 0.0) + Dm * P.GunBurn * GasFuel;
				M.Heat += Hot;
				for (int K = 0; K < 3; ++K)
				{
					FPuff& Q = M.Puff[K];
					const double Part = Shares[K] * Dm;
					Q.Speed = (Q.Speed * Q.Air + Ways[K] * (Part * Speed)) * (1 / (Q.Air + Part));
					Q.Air += Part;
					Q.Heat += Shares[K] * Hot;
					Q.Smoke += Part * P.GunSmoke;
				}
			}
			double Fastest = 0;
			for (FPuff& Q : M.Puff)
			{
				Q.Step(P, Dt);
				Fastest = std::max(Fastest, Q.Speed.Size());
			}
			if (M.Time > M.Empty + 0.002 && Fastest < Slowest) { break; }
		}
		return M;
	}

	double Settle(const FParams& P, std::vector<FPuff>& Puffs, double Slowest, double Ground)
	{
		constexpr double Dt = 5e-4;
		double Time = 0;
		for (double Fastest = Slowest; Fastest >= Slowest && Time < 0.5; Time += Dt)
		{
			Fastest = 0;
			for (FPuff& Q : Puffs)
			{
				Q.Step(P, Dt, Ground);
				Fastest = std::max(Fastest, Q.Speed.Size());
			}
		}
		return Time;
	}

	double BlastDust(const FParams& P, double Joule, double Distance, int Soil)
	{
		const double W = Joule / 4.184e6, R = std::max(Distance, 0.3);
		// peak of the wave after Sadovsky (Pa), the wind behind it, its length
		const double A = std::cbrt(W) / R, Over = 1e6 * (0.085 * A + 0.3 * A * A + 0.8 * A * A * A) / Pressure;
		const double Wind = 5.0 / 7 * std::min(Over, 30.0) / std::sqrt(1 + 6.0 / 7 * std::min(Over, 30.0)) * P.SoundSpeed(0);
		const double Lasts = 1.5e-3 * std::pow(W, 1.0 / 6) * std::sqrt(R);
		const FSoil& G = P.Soil[Soil];
		return std::min(G.Rise * P.AirDensity * std::max(Wind - P.DustThreshold, 0.0) * Lasts, G.Loose);
	}

	double FGroundPatch::At(double X, double Y) const
	{
		if (Height.empty()) { return 0; }
		const double U = Within((X - X0) / Grid, 0, Nx - 1.001), V = Within((Y - Y0) / Grid, 0, Ny - 1.001);
		const int I = static_cast<int>(U), J = static_cast<int>(V);
		const double A = U - I, B = V - J;
		const float* H = &Height[static_cast<size_t>(I + Nx * J)];
		return (1 - A) * ((1 - B) * H[0] + B * H[Nx]) + A * ((1 - B) * H[1] + B * H[Nx + 1]);
	}

	int FGroundPatch::KindAt(double X, double Y) const
	{
		if (Kind.empty()) { return Field; }
		const int I = static_cast<int>(Within((X - X0) / Grid + 0.5, 0, Nx - 1)), J = static_cast<int>(Within((Y - Y0) / Grid + 0.5, 0, Ny - 1));
		return Kind[static_cast<size_t>(I + Nx * J)];
	}

	// --------------------------------------------------------------- grid ----

	void FCloud::Room(const FParams& P, const FGroundPatch& Ground, const std::vector<FPuff>& Puffs, FVec& Middle, double& Side)
	{
		constexpr double Moment = 0.1;           // s; the grid can grow later, but not as fast as a cloud begins
		constexpr int Free = 7, Under = 2;       // cubes at the sides and above; below
		if (Puffs.empty()) { return; }
		FVec Low(1e9, 1e9, 1e9), High(-1e9, -1e9, -1e9);
		for (const FPuff& A : Puffs)
		{
			FPuff Q = A;
			const double Floor = Ground.At(Q.Place.X, Q.Place.Y);
			for (int K = 0; K <= 10; ++K)
			{
				// three sigma of the round cloud that Add makes of it
				const double R = 1.5 * Q.Radius;
				Low = {std::min(Low.X, Q.Place.X - R), std::min(Low.Y, Q.Place.Y - R), std::min(Low.Z, std::max(Q.Place.Z - R, Floor))};
				High = {std::max(High.X, Q.Place.X + R), std::max(High.Y, Q.Place.Y + R), std::max(High.Z, Q.Place.Z + R)};
				Q.Step(P, Moment / 10, Floor);
			}
		}
		Side = std::max(Side, std::max((High.X - Low.X) / (Nx - 2 * Free), std::max((High.Y - Low.Y) / (Ny - 2 * Free), (High.Z - Low.Z) / (Nz - Free - Under))));
		Middle = {(Low.X + High.X) / 2, (Low.Y + High.Y) / 2, Low.Z + (AboveFoot * Nz - Under) * Side};
	}

	void FCloud::Begin(const FParams& InP, const FGroundPatch& Ground, const FVec& Middle, double Side, unsigned Seed)
	{
		P = InP;
		Land = Ground;
		Dice = FDice(Seed);
		H = Side;
		Clock = 0;
		Stepped = 0;
		bOver = false;
		Frame = P.WindAt(4.0);
		Origin = {Middle.X - Nx * H / 2, Middle.Y - Ny * H / 2, 0};
		Origin.Z = Middle.Z - AboveFoot * Nz * H;
		for (int K = 0; K < Fields; ++K)
		{
			F[K].assign(Size, 0.f);
			G[K].assign(Size, 0.f);
		}
		Whole.assign(static_cast<size_t>(Size) * 8, 0.f);
		Forth.assign(static_cast<size_t>(Size) * 8, 0.f);
		Solid.assign(Size, 0);
		Origins.assign(Size, FSpot());
		Floor.assign(Nx * Ny, 0);
		Picture.assign(Size, FLook());
		Loose.assign(Land.Height.empty() ? 1 : Land.Height.size(), 0.f);
		for (size_t K = 0; K < Loose.size(); ++K)
		{
			Loose[K] = static_cast<float>(P.Soil[Land.Kind.empty() ? static_cast<int>(Field) : static_cast<int>(Land.Kind[K])].Loose);
		}
		if (Levels.empty())
		{
			for (int X = Nx, Y = Ny, Z = Nz;; X /= 2, Y /= 2, Z /= 2)
			{
				FLevel L;
				L.Nx = X + 2;
				L.Ny = Y + 2;
				L.Nz = Z + 2;
				Levels.push_back(L);
				if (X % 2 || Y % 2 || Z % 2) { break; }
			}
		}
		for (FLevel& L : Levels)
		{
			const size_t N = static_cast<size_t>(L.Nx * L.Ny * L.Nz);
			L.P.assign(N, 0.f);
			L.Next.assign(N, 0.f);
			L.B.assign(N, 0.f);
			L.Open.assign(N, 1.f);
			L.Share.assign(N, 0.f);
		}
		MarkSolid();
		for (int K = 0; K < Nz; ++K)
		{
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const FVec W = Around(I, J, K);
					F[VelX][At(I, J, K)] = static_cast<float>(W.X);
					F[VelY][At(I, J, K)] = static_cast<float>(W.Y);
				}
			}
		}
	}

	FVec FCloud::Around(int I, int J, int K) const
	{
		if (Solid[At(I, J, K)]) { return Frame * -1.0; }
		return P.WindAt((K - Floor[I + Nx * J] + 0.5) * H) - Frame;
	}

	/** Which cubes are ground or tank. */
	void FCloud::MarkSolid()
	{
		for (int J = 0; J < Ny; ++J)
		{
			for (int I = 0; I < Nx; ++I)
			{
				const double High = Land.At(Origin.X + (I + 0.5) * H, Origin.Y + (J + 0.5) * H);
				const int Below = static_cast<int>(Within(std::floor((High - Origin.Z) / H + 0.5), 0, Nz - 1));
				Floor[I + Nx * J] = Below;
				for (int K = 0; K < Nz; ++K) { Solid[At(I, J, K)] = K < Below; }
			}
		}
		for (const FBox& B : Tank)
		{
			const double Reach = B.Half.Size();
			const int I0 = std::max(static_cast<int>((B.Middle.X - Reach - Origin.X) / H), 0), I1 = std::min(static_cast<int>((B.Middle.X + Reach - Origin.X) / H) + 1, Nx);
			const int J0 = std::max(static_cast<int>((B.Middle.Y - Reach - Origin.Y) / H), 0), J1 = std::min(static_cast<int>((B.Middle.Y + Reach - Origin.Y) / H) + 1, Ny);
			const int K0 = std::max(static_cast<int>((B.Middle.Z - Reach - Origin.Z) / H), 0), K1 = std::min(static_cast<int>((B.Middle.Z + Reach - Origin.Z) / H) + 1, Nz);
			for (int K = K0; K < K1; ++K)
			{
				for (int J = J0; J < J1; ++J)
				{
					for (int I = I0; I < I1; ++I)
					{
						const FVec D = Centre(I, J, K) - B.Middle;
						if (std::fabs(D.Dot(B.X)) < B.Half.X && std::fabs(D.Dot(B.Y)) < B.Half.Y && std::fabs(D.Dot(B.Z)) < B.Half.Z)
						{
							Solid[At(I, J, K)] = 1;
						}
					}
				}
			}
		}
		FLevel& L = Levels[0];
		for (int K = 0; K < Nz; ++K)
		{
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					L.Open[static_cast<size_t>(L.At(I + 1, J + 1, K + 1))] = Solid[At(I, J, K)] ? 0.f : 1.f;
				}
			}
		}
		// below the grid is ground
		for (int J = 0; J < L.Ny; ++J) { std::fill_n(&L.Open[static_cast<size_t>(L.At(0, J, 0))], L.Nx, 0.f); }
		Neighbours(L);
		for (size_t N = 1; N < Levels.size(); ++N)
		{
			const FLevel& Fine = Levels[N - 1];
			FLevel& C = Levels[N];
			for (int K = 1; K < C.Nz - 1; ++K)
			{
				for (int J = 1; J < C.Ny - 1; ++J)
				{
					for (int I = 1; I < C.Nx - 1; ++I)
					{
						float Sum = 0;
						for (int A = 0; A < 8; ++A)
						{
							Sum += Fine.Open[static_cast<size_t>(Fine.At(2 * I - 1 + (A & 1), 2 * J - 1 + (A >> 1 & 1), 2 * K - 1 + (A >> 2)))];
						}
						C.Open[static_cast<size_t>(C.At(I, J, K))] = Sum >= 4.f ? 1.f : 0.f;
					}
				}
			}
			for (int J = 0; J < C.Ny; ++J) { std::fill_n(&C.Open[static_cast<size_t>(C.At(0, J, 0))], C.Nx, 0.f); }
			Neighbours(C);
		}
	}

	void FCloud::Neighbours(FLevel& L)
	{
		const int Y = L.Nx, Z = L.Nx * L.Ny;
		for (int K = 1; K < L.Nz - 1; ++K)
		{
			for (int J = 1; J < L.Ny - 1; ++J)
			{
				for (int I = 1; I < L.Nx - 1; ++I)
				{
					const float* O = &L.Open[static_cast<size_t>(L.At(I, J, K))];
					const float N = O[-1] + O[1] + O[-Y] + O[Y] + O[-Z] + O[Z];
					L.Share[static_cast<size_t>(L.At(I, J, K))] = O[0] > 0 && N > 0 ? 1 / N : 0.f;
				}
			}
		}
	}

	void FCloud::Add(const FPuff& Q)
	{
		const double Rho = AirThere(P, Q.Place.Z), Wide = std::max(0.5 * Q.Radius, 0.7 * H);
		const int Reach = static_cast<int>(3 * Wide / H) + 1;
		const int Ci = static_cast<int>((Q.Place.X - Origin.X) / H), Cj = static_cast<int>((Q.Place.Y - Origin.Y) / H), Ck = static_cast<int>((Q.Place.Z - Origin.Z) / H);
		// the eddies it brings along, a quarter of its speed as in every jet: waves across random directions from two cubes to
		// its own size, slower the smaller they are (Kolmogorov). They have also folded its border.
		constexpr int Waves = 40;
		FVec Along[Waves], Shake[Waves];
		double Phase[Waves], Power = 0;
		const double Small = std::min(2.5 * H, Q.Radius), Large = 1.6 * Q.Radius;
		for (int N = 0; N < Waves; ++N)
		{
			const FVec D = FVec(Dice.Normal(), Dice.Normal(), Dice.Normal()).Unit();
			const double Length = Large * std::pow(Small / Large, (N + 0.5) / Waves), Share = std::cbrt(Length / Large);
			Along[N] = D * (2 * Pi / Length);
			Shake[N] = D.Cross(FVec(Dice.Normal(), Dice.Normal(), Dice.Normal()).Unit()) * Share;
			Phase[N] = 2 * Pi * Dice.Flat();
			Power += 0.5 * Shake[N].Dot(Shake[N]);
		}
		const double Eddy = Q.Speed.Size() * 0.25 * std::sqrt(3.0) / std::sqrt(Power), Fold = 0.45 * Q.Radius / std::sqrt(Power);
		struct FPart { int N; double W; FVec Stir; };
		std::vector<FPart> Parts;
		double Sum = 0;
		const int I0 = std::max(Ci - Reach, 0), I1 = std::min(Ci + Reach, Nx - 1);
		for (int K = std::max(Ck - Reach, 0); K <= std::min(Ck + Reach, Nz - 1); ++K)
		{
			for (int J = std::max(Cj - Reach, 0); J <= std::min(Cj + Reach, Ny - 1); ++J)
			{
				// sine and cosine of every wave, turned on from cube to cube along the row
				double Sn[Waves], Cs[Waves], StepS[Waves], StepC[Waves];
				for (int A = 0; A < Waves; ++A)
				{
					const double Start = Along[A].Dot(Centre(I0, J, K) - Q.Place) + Phase[A];
					Sn[A] = std::sin(Start);
					Cs[A] = std::cos(Start);
					StepS[A] = std::sin(Along[A].X * H);
					StepC[A] = std::cos(Along[A].X * H);
				}
				for (int I = I0; I <= I1; ++I)
				{
					FVec Stir;
					for (int A = 0; A < Waves; ++A)
					{
						Stir.X += Shake[A].X * Sn[A];
						Stir.Y += Shake[A].Y * Sn[A];
						Stir.Z += Shake[A].Z * Sn[A];
						const double Turned = Sn[A] * StepC[A] + Cs[A] * StepS[A];
						Cs[A] = Cs[A] * StepC[A] - Sn[A] * StepS[A];
						Sn[A] = Turned;
					}
					const int N = At(I, J, K);
					const double R = (Centre(I, J, K) - Q.Place - Stir * Fold).Size() / Wide;
					if (Solid[N] || R > 3) { continue; }
					Parts.push_back({N, std::exp(-0.5 * R * R), Stir});
					Sum += Parts.back().W;
				}
			}
		}
		for (const FPart& Part : Parts)
		{
			const double Per = Part.W / (Sum * H * H * H), Moves = Q.Air / Rho * Per;
			const FVec V = Q.Speed + Part.Stir * Eddy;
			const int N = Part.N;
			F[VelX][N] += static_cast<float>(V.X * Moves);
			F[VelY][N] += static_cast<float>(V.Y * Moves);
			F[VelZ][N] += static_cast<float>(V.Z * Moves);
			F[Light][N] = std::min(F[Light][N] + static_cast<float>(Q.Heat * Per / (Rho * AirHeat * P.AirTemperature)), 0.85f);
			F[Smoke][N] += static_cast<float>(Q.Smoke * Per);
			F[Dust][N] += static_cast<float>(Q.Dust * Per);
		}
	}

	void FCloud::AddBlast(const FVec& Place, double Joule)
	{
		for (int J = 0; J < Ny; ++J)
		{
			for (int I = 0; I < Nx; ++I)
			{
				const int K = Floor[I + Nx * J];
				const FVec C = Centre(I, J, K), D = C - FVec(0, 0, H / 2) - Place;
				// what lies farther out than the grid is left out, without an edge
				const double Out = std::hypot((I + 0.5) / Nx - 0.5, (J + 0.5) / Ny - 0.5) * 2, Kept = Within((0.92 - Out) / 0.4, 0, 1);
				const double Mass = Kept * Kept * (3 - 2 * Kept) * BlastDust(P, Joule, D.Size(), Land.KindAt(C.X, C.Y));
				// it leaves the ground with a hundredth of the wind that tore it loose and is spread over the lowest half metre
				const int Rows = std::max(1, static_cast<int>(0.5 / H + 0.5));
				for (int A = 0; A < Rows && K + A < Nz; ++A)
				{
					if (!Solid[At(I, J, K + A)]) { F[Dust][At(I, J, K + A)] += static_cast<float>(Mass / (Rows * H)); }
				}
				if (Loose.size() > 1)
				{
					const int A = static_cast<int>(Within((C.X - Land.X0) / Land.Grid + 0.5, 0, Land.Nx - 1)), B = static_cast<int>(Within((C.Y - Land.Y0) / Land.Grid + 0.5, 0, Land.Ny - 1));
					float& Left = Loose[static_cast<size_t>(A + Land.Nx * B)];
					Left = std::max(Left - static_cast<float>(Mass * H * H / (Land.Grid * Land.Grid)), 0.f);
				}
			}
		}
	}

	// --------------------------------------------------------------- flow ----

	/** Air takes everything along: forth, back again, and half of what that has lost is put right (MacCormack). */
	void FCloud::Carry(double Dt, const FParallel& Parallel)
	{
		const float Step = static_cast<float>(Dt / H);
		// all numbers of a cube side by side: they are read together, and the processor can work on four or eight at once
		constexpr int Lanes = 8;
		static_assert(Fields <= Lanes);
		using FLanes = float[Lanes];
		auto Spot = [](float X, float Y, float Z)
		{
			X = std::min(std::max(X, 0.f), Nx - 1.001f);
			Y = std::min(std::max(Y, 0.f), Ny - 1.001f);
			Z = std::min(std::max(Z, 0.f), Nz - 1.001f);
			const int I = static_cast<int>(X), J = static_cast<int>(Y), K = static_cast<int>(Z);
			return FSpot{At(I, J, K), X - static_cast<float>(I), Y - static_cast<float>(J), Z - static_cast<float>(K)};
		};
		constexpr int Y = Nx * Lanes, Z = Nx * Ny * Lanes;
		auto Read = [](const std::vector<float>& From, const FSpot& S, FLanes& Out)
		{
			const float* Q = From.data() + static_cast<size_t>(S.N) * Lanes;
			const float A1 = S.A, A0 = 1 - A1, B1 = S.B, B0 = 1 - B1, C1 = S.C, C0 = 1 - C1;
			const float W0 = A0 * B0 * C0, W1 = A1 * B0 * C0, W2 = A0 * B1 * C0, W3 = A1 * B1 * C0;
			const float W4 = A0 * B0 * C1, W5 = A1 * B0 * C1, W6 = A0 * B1 * C1, W7 = A1 * B1 * C1;
			for (int L = 0; L < Lanes; ++L)
			{
				Out[L] = W0 * Q[L] + W1 * Q[Lanes + L] + W2 * Q[Y + L] + W3 * Q[Y + Lanes + L]
					+ W4 * Q[Z + L] + W5 * Q[Z + Lanes + L] + W6 * Q[Z + Y + L] + W7 * Q[Z + Y + Lanes + L];
			}
		};
		Parallel(Nz, [&](int K)
		{
			for (int N = At(0, 0, K); N < At(0, 0, K + 1); ++N)
			{
				float* To = Whole.data() + static_cast<size_t>(N) * Lanes;
				for (int A = 0; A < Fields; ++A) { To[A] = F[A][N]; }
			}
		});
		// half a step back first, for paths that bend
		auto From = [&](int I, int J, int K, float Way)
		{
			const float* V = Whole.data() + static_cast<size_t>(At(I, J, K)) * Lanes;
			const float X = static_cast<float>(I), Yf = static_cast<float>(J), Zf = static_cast<float>(K);
			FLanes M;
			Read(Whole, Spot(X - 0.5f * Way * V[VelX], Yf - 0.5f * Way * V[VelY], Zf - 0.5f * Way * V[VelZ]), M);
			return Spot(X - Way * M[VelX], Yf - Way * M[VelY], Zf - Way * M[VelZ]);
		};
		Parallel(Nz, [&](int K)
		{
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int N = At(I, J, K);
					float* To = Forth.data() + static_cast<size_t>(N) * Lanes;
					FLanes Out;
					if (Solid[N]) { std::copy_n(Whole.data() + static_cast<size_t>(N) * Lanes, Lanes, Out); }
					else
					{
						const FSpot S = From(I, J, K, Step);
						Origins[static_cast<size_t>(N)] = S;
						Read(Whole, S, Out);
					}
					std::copy_n(Out, Lanes, To);
				}
			}
		});
		Parallel(Nz, [&](int K)
		{
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int N = At(I, J, K);
					const float* Was = Whole.data() + static_cast<size_t>(N) * Lanes;
					const float* Went = Forth.data() + static_cast<size_t>(N) * Lanes;
					// clean air far from the cloud needs no more than the first way
					if (Solid[N] || (Went[Smoke] + Went[Dust] + Was[Smoke] + Was[Dust] < 1e-9f && std::fabs(Went[Light]) < 1e-5f))
					{
						for (int A = 0; A < Fields; ++A) { G[A][N] = Went[A]; }
						continue;
					}
					FLanes Back, Out;
					Read(Forth, From(I, J, K, -Step), Back);
					const float* Q = Whole.data() + static_cast<size_t>(Origins[static_cast<size_t>(N)].N) * Lanes;
					for (int L = 0; L < Lanes; ++L)
					{
						const float L0 = std::min(Q[L], Q[Lanes + L]), L1 = std::min(Q[Y + L], Q[Y + Lanes + L]);
						const float L2 = std::min(Q[Z + L], Q[Z + Lanes + L]), L3 = std::min(Q[Z + Y + L], Q[Z + Y + Lanes + L]);
						const float H0 = std::max(Q[L], Q[Lanes + L]), H1 = std::max(Q[Y + L], Q[Y + Lanes + L]);
						const float H2 = std::max(Q[Z + L], Q[Z + Lanes + L]), H3 = std::max(Q[Z + Y + L], Q[Z + Y + Lanes + L]);
						const float Low = std::min(std::min(L0, L1), std::min(L2, L3)), High = std::max(std::max(H0, H1), std::max(H2, H3));
						Out[L] = std::min(std::max(Went[L] + 0.5f * (Was[L] - Back[L]), Low), High);
					}
					for (int A = 0; A < Fields; ++A) { G[A][N] = Out[A]; }
				}
			}
		});
		const double Before[2] = {SmokeMass(), DustMass()};
		for (int A = 0; A < Fields; ++A) { F[A].swap(G[A]); }
		// interpolation does not keep the mass by itself
		const double After[2] = {SmokeMass(), DustMass()};
		for (int A = 0; A < 2; ++A)
		{
			const float Right = After[A] > 0 ? static_cast<float>(Before[A] / After[A]) : 1.f;
			for (float& V : F[A == 0 ? Smoke : Dust]) { V *= Right; }
		}
	}

	/** Heat lifts, dust weighs and sinks; at the border the air is as it is far away. */
	void FCloud::Push(double Dt, const FParallel& Parallel)
	{
		const float Up = static_cast<float>(Gravity * Dt), Weight = static_cast<float>(Gravity * Dt / P.AirDensity);
		const float Sinks = static_cast<float>(std::min(P.DustSink * Dt / H, 0.5));
		Parallel(Ny, [&](int J)
		{
			for (int K = 0; K < Nz; ++K)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int N = At(I, J, K);
					const bool bBorder = I == 0 || J == 0 || I == Nx - 1 || J == Ny - 1 || K == Nz - 1;
					if (Solid[N] || bBorder)
					{
						const FVec W = Around(I, J, K);
						F[VelX][N] = static_cast<float>(W.X);
						F[VelY][N] = static_cast<float>(W.Y);
						F[VelZ][N] = bBorder && !Solid[N] ? F[VelZ][N] : 0.f;
						F[Light][N] = F[Smoke][N] = F[Dust][N] = 0.f;
						continue;
					}
					F[VelZ][N] += Up * F[Light][N] - Weight * F[Dust][N];
					F[Dust][N] += Sinks * (F[Dust][N + Nx * Ny] - F[Dust][N]);       // from the cube above, which is not changed yet
				}
			}
		});
	}

	/** Eddies of the size of a cube or two lose their turn to the grid much faster than to the air: gives it back (vorticity confinement, Steinhoff). */
	void FCloud::Curl(double Dt, const FParallel& Parallel)
	{
		constexpr int Y = Nx, Z = Nx * Ny;
		const float Half = static_cast<float>(0.5 / H), Force = static_cast<float>(KeepsTurn * H * Dt);
		Parallel(Nz, [&](int K)
		{
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int N = At(I, J, K);
					float W[3] = {0.f, 0.f, 0.f};
					if (I > 0 && J > 0 && K > 0 && I < Nx - 1 && J < Ny - 1 && K < Nz - 1 && !Solid[N])
					{
						const float *U = &F[VelX][N], *V = &F[VelY][N], *Q = &F[VelZ][N];
						W[0] = Half * (Q[Y] - Q[-Y] - V[Z] + V[-Z]);
						W[1] = Half * (U[Z] - U[-Z] - Q[1] + Q[-1]);
						W[2] = Half * (V[1] - V[-1] - U[Y] + U[-Y]);
					}
					for (int A = 0; A < 3; ++A) { G[A][N] = W[A]; }
					G[3][N] = std::sqrt(W[0] * W[0] + W[1] * W[1] + W[2] * W[2]);
				}
			}
		});
		Parallel(Nz - 4, [&](int Slab)
		{
			for (int J = 2; J < Ny - 2; ++J)
			{
				for (int I = 2; I < Nx - 2; ++I)
				{
					const int N = At(I, J, Slab + 2);
					// next to a wall the shear is the wall's
					if (Solid[N] || Solid[N - Z] || Solid[N + Z] || Solid[N - Y] || Solid[N + Y] || Solid[N - 1] || Solid[N + 1]) { continue; }
					const float* M = &G[3][N];
					const float X = M[1] - M[-1], S = M[Y] - M[-Y], T = M[Z] - M[-Z], Size1 = std::sqrt(X * X + S * S + T * T);
					if (Size1 < 1e-3f) { continue; }
					const float By = Force / Size1;
					F[VelX][N] += By * (S * G[2][N] - T * G[1][N]);
					F[VelY][N] += By * (T * G[0][N] - X * G[2][N]);
					F[VelZ][N] += By * (X * G[1][N] - S * G[0][N]);
				}
			}
		});
	}

	namespace
	{
		/** A small job is done sooner than others can be called to help. */
		void Alone(int Count, const std::function<void(int)>& Body)
		{
			for (int K = 0; K < Count; ++K) { Body(K); }
		}

		/** One row of Smooth: the pressures around with a share for each, six rows of P and of Open. No row lies over another, so eight cubes go at once. */
		void SmoothRow(int Count, int Y, int Z, const float* __restrict Q, const float* __restrict O, const float* __restrict S, const float* __restrict B, float* __restrict To)
		{
			for (int I = 0; I < Count; ++I)
			{
				const float Sum = O[I - 1] * Q[I - 1] + O[I + 1] * Q[I + 1] + O[I - Y] * Q[I - Y] + O[I + Y] * Q[I + Y] + O[I - Z] * Q[I - Z] + O[I + Z] * Q[I + Z];
				To[I] = Q[I] + 0.857f * ((Sum - B[I]) * S[I] - Q[I] * (S[I] > 0.f ? 1.f : 0.f));
			}
		}
	}

	void FCloud::Smooth(FLevel& L, int Times, const FParallel& Parallel)
	{
		const int Y = L.Nx, Z = L.Nx * L.Ny;
		for (int T = 0; T < Times; ++T)
		{
			Parallel(L.Nz - 2, [&](int Slab)
			{
				for (int J = 1; J < L.Ny - 1; ++J)
				{
					const size_t N = static_cast<size_t>(L.At(1, J, Slab + 1));
					SmoothRow(L.Nx - 2, Y, Z, &L.P[N], &L.Open[N], &L.Share[N], &L.B[N], &L.Next[N]);
				}
			});
			L.P.swap(L.Next);
		}
	}

	void FCloud::Cycle(size_t Level, const FParallel& Parallel)
	{
		FLevel& L = Levels[Level];
		if (Level + 1 == Levels.size())
		{
			Smooth(L, 30, Parallel);
			return;
		}
		Smooth(L, 2, Parallel);
		FLevel& C = Levels[Level + 1];
		const int Y = L.Nx, Z = L.Nx * L.Ny;
		Parallel(C.Nz - 2, [&](int Slab)
		{
			const int K = Slab + 1;
			for (int J = 1; J < C.Ny - 1; ++J)
			{
				for (int I = 1; I < C.Nx - 1; ++I)
				{
					float Sum = 0;
					for (int A = 0; A < 8; ++A)
					{
						const size_t N = static_cast<size_t>(L.At(2 * I - 1 + (A & 1), 2 * J - 1 + (A >> 1 & 1), 2 * K - 1 + (A >> 2)));
						if (L.Share[N] <= 0) { continue; }
						const float* Q = &L.P[N];
						const float* O = &L.Open[N];
						Sum += L.B[N] - (O[-1] * Q[-1] + O[1] * Q[1] + O[-Y] * Q[-Y] + O[Y] * Q[Y] + O[-Z] * Q[-Z] + O[Z] * Q[Z] - Q[0] / L.Share[N]);
					}
					// mean of eight, and the square of a cube twice as wide
					C.B[static_cast<size_t>(C.At(I, J, K))] = 0.5f * Sum;
				}
			}
		});
		std::fill(C.P.begin(), C.P.end(), 0.f);
		std::fill(C.Next.begin(), C.Next.end(), 0.f);
		Cycle(Level + 1, Alone);
		Parallel(L.Nz - 2, [&](int Slab)
		{
			for (int J = 1; J < L.Ny - 1; ++J)
			{
				for (int I = 1; I < L.Nx - 1; ++I)
				{
					const size_t N = static_cast<size_t>(L.At(I, J, Slab + 1));
					if (L.Share[N] <= 0) { continue; }
					// between the cubes of the coarse level, those in solid left out
					const int Ci = (I + 1) / 2, Cj = (J + 1) / 2, Ck = (Slab + 2) / 2, Di = I % 2 ? -1 : 1, Dj = J % 2 ? -1 : 1, Dk = Slab % 2 ? 1 : -1;
					float Sum = 0, All = 0;
					const int M0 = C.At(Ci, Cj, Ck), Yc = Dj * C.Nx, Zc = Dk * C.Nx * C.Ny;
					auto Take = [&](int M, float Part)
					{
						const float W = Part * C.Open[static_cast<size_t>(M)];
						Sum += W * C.P[static_cast<size_t>(M)];
						All += W;
					};
					Take(M0, 27.f / 64);
					Take(M0 + Di, 9.f / 64);
					Take(M0 + Yc, 9.f / 64);
					Take(M0 + Di + Yc, 3.f / 64);
					Take(M0 + Zc, 9.f / 64);
					Take(M0 + Di + Zc, 3.f / 64);
					Take(M0 + Yc + Zc, 3.f / 64);
					Take(M0 + Di + Yc + Zc, 1.f / 64);
					L.P[N] += All > 0 ? Sum / All : 0.f;
				}
			}
		});
		Smooth(L, 2, Parallel);
	}

	/** Takes out what would press the air together: as much flows into every cube as out of it. */
	void FCloud::Solve(const FParallel& Parallel)
	{
		FLevel& L = Levels[0];
		const float Wall[3] = {static_cast<float>(-Frame.X), static_cast<float>(-Frame.Y), 0.f};
		const int Next[3] = {1, Nx, Nx * Ny}, Wide[3] = {1, L.Nx, L.Nx * L.Ny}, Count[3] = {Nx, Ny, Nz};
		auto Flow = [&](int N, size_t M, int Axis, int Sign, int Index)
		{
			// through the face to the neighbour, in m/s along the axis
			const float* V = F[Axis].data();
			const int Other = Index + Sign;
			if (L.Open[M + static_cast<size_t>(Sign * Wide[Axis])] <= 0) { return Wall[Axis]; }
			return Other < 0 || Other >= Count[Axis] ? V[N] : 0.5f * (V[N] + V[N + Sign * Next[Axis]]);
		};
		const float Hf = static_cast<float>(H);
		Parallel(Nz, [&](int K)
		{
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int N = At(I, J, K);
					const size_t M = static_cast<size_t>(L.At(I + 1, J + 1, K + 1));
					float Sum = 0;
					if (!Solid[N])
					{
						Sum = Flow(N, M, 0, 1, I) - Flow(N, M, 0, -1, I) + Flow(N, M, 1, 1, J) - Flow(N, M, 1, -1, J) + Flow(N, M, 2, 1, K) - Flow(N, M, 2, -1, K);
					}
					L.B[M] = Sum * Hf;
				}
			}
		});
		Cycle(0, Parallel);
		Cycle(0, Parallel);
		// how well the equation itself is solved
		std::vector<float> Rest(Nz, 0.f);
		Parallel(Nz, [&](int K)
		{
			const int Y = Wide[1], Z = Wide[2];
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int N = At(I, J, K);
					if (Solid[N]) { continue; }
					const size_t M = static_cast<size_t>(L.At(I + 1, J + 1, K + 1));
					const float* Q = &L.P[M];
					const float* O = &L.Open[M];
					if (L.Share[M] > 0)
					{
						const float R = O[-1] * Q[-1] + O[1] * Q[1] + O[-Y] * Q[-Y] + O[Y] * Q[Y] + O[-Z] * Q[-Z] + O[Z] * Q[Z] - Q[0] / L.Share[M] - L.B[M];
						Rest[static_cast<size_t>(K)] = std::max(Rest[static_cast<size_t>(K)], std::fabs(R) / (Hf * Hf));
					}
					for (int A = 0; A < 3; ++A)
					{
						const int W = Wide[A];
						const float Before = O[-W] > 0 ? (Q[0] - Q[-W]) / Hf : F[A][N] - Wall[A];
						const float Behind = O[W] > 0 ? (Q[W] - Q[0]) / Hf : F[A][N] - Wall[A];
						G[A][N] = F[A][N] - 0.5f * (Before + Behind);
					}
				}
			}
		});
		for (int A = 0; A < 3; ++A)
		{
			for (int N = 0; N < Size; ++N) { F[A][N] = Solid[N] ? Wall[A] : G[A][N]; }
		}
		Leak = *std::max_element(Rest.begin(), Rest.end());
	}

	/** Air that sweeps over the ground takes dust along. */
	void FCloud::Raise(double Dt)
	{
		for (int J = 1; J < Ny - 1; ++J)
		{
			for (int I = 1; I < Nx - 1; ++I)
			{
				const int K = Floor[I + Nx * J], N = At(I, J, K);
				if (Solid[N]) { continue; }
				const double U = std::hypot(F[VelX][N] + Frame.X, F[VelY][N] + Frame.Y);
				if (U <= P.DustThreshold) { continue; }
				const FVec C = Centre(I, J, K);
				const FSoil& S = P.Soil[Land.KindAt(C.X, C.Y)];
				double Mass = S.Rise * P.AirDensity * (U - P.DustThreshold) * Dt;
				if (Loose.size() > 1)
				{
					const int A = static_cast<int>(Within((C.X - Land.X0) / Land.Grid + 0.5, 0, Land.Nx - 1)), B = static_cast<int>(Within((C.Y - Land.Y0) / Land.Grid + 0.5, 0, Land.Ny - 1));
					float& Left = Loose[static_cast<size_t>(A + Land.Nx * B)];
					const double Share = H * H / (Land.Grid * Land.Grid);
					Mass = std::min(Mass, Left / std::max(Share, 1.0));
					Left = std::max(Left - static_cast<float>(Mass * Share), 0.f);
				}
				F[Dust][N] += static_cast<float>(Mass / H);
			}
		}
	}

	// ---------------------------------------------------------- the grid's place ----

	void FCloud::Regrid(double Side, const FVec& From)
	{
		const double Before[2] = {SmokeMass(), DustMass()};
		const FVec Was = Origin;
		const double Old = H;
		for (int A = 0; A < Fields; ++A) { G[A] = F[A]; }
		H = Side;
		Origin = From;
		MarkSolid();
		for (FLevel& L : Levels) { std::fill(L.P.begin(), L.P.end(), 0.f); }
		for (int K = 0; K < Nz; ++K)
		{
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int N = At(I, J, K);
					const FVec X = (Centre(I, J, K) - Was) * (1 / Old) - FVec(0.5, 0.5, 0.5);
					const bool bIn = X.X >= 0 && X.Y >= 0 && X.Z >= 0 && X.X < Nx - 1 && X.Y < Ny - 1 && X.Z < Nz - 1;
					if (!bIn || Solid[N])
					{
						const FVec W = Around(I, J, K);
						F[VelX][N] = static_cast<float>(W.X);
						F[VelY][N] = static_cast<float>(W.Y);
						F[VelZ][N] = 0.f;
						F[Light][N] = F[Smoke][N] = F[Dust][N] = 0.f;
						continue;
					}
					const int A = static_cast<int>(X.X), B = static_cast<int>(X.Y), C = static_cast<int>(X.Z);
					const float U = static_cast<float>(X.X - A), V = static_cast<float>(X.Y - B), W = static_cast<float>(X.Z - C);
					for (int Q = 0; Q < Fields; ++Q)
					{
						const float* S = &G[Q][static_cast<size_t>(At(A, B, C))];
						constexpr int Y = Nx, Z = Nx * Ny;
						const float P0 = (1 - V) * ((1 - U) * S[0] + U * S[1]) + V * ((1 - U) * S[Y] + U * S[Y + 1]);
						const float P1 = (1 - V) * ((1 - U) * S[Z] + U * S[Z + 1]) + V * ((1 - U) * S[Z + Y] + U * S[Z + Y + 1]);
						F[Q][N] = (1 - W) * P0 + W * P1;
					}
				}
			}
		}
		const double After[2] = {SmokeMass(), DustMass()};
		for (int Q = 0; Q < 2; ++Q)
		{
			const float More = After[Q] > 0 ? static_cast<float>(Within(Before[Q] / After[Q], 0.7, 1.4)) : 1.f;
			for (float& V : F[Q == 0 ? Smoke : Dust]) { V *= More; }
		}
	}

	/** Larger cubes when the cloud comes near the border; the end when nothing is left to see. */
	void FCloud::Fit()
	{
		const float So = static_cast<float>(P.SmokeOptics), Do = static_cast<float>(P.DustOptics);
		double Sum = 0, X = 0, Y = 0, Thick = 0;
		bool bNear = false;
		constexpr int Margin = 4;
		std::vector<float> Column(Nx * Ny, 0.f);
		for (int K = 0; K < Nz; ++K)
		{
			for (int J = 0; J < Ny; ++J)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int N = At(I, J, K);
					const float Tau = (So * F[Smoke][N] + Do * F[Dust][N]) * static_cast<float>(H);
					if (Tau < 1e-5f) { continue; }
					Column[static_cast<size_t>(I + Nx * J)] += Tau;
					Sum += Tau;
					X += Tau * (I + 0.5);
					Y += Tau * (J + 0.5);
					bNear = bNear || (Tau > 0.004f && (I < Margin || J < Margin || I >= Nx - Margin || J >= Ny - Margin || K >= Nz - Margin));
				}
			}
		}
		Thick = *std::max_element(Column.begin(), Column.end());
		bOver = Clock > 1.0 && (Thick < 0.03 || Clock > 60);
		if (bNear && !bOver)
		{
			const double Wider = 1.25 * H;
			FVec Start(Origin.X + X / Sum * H - Nx * Wider / 2, Origin.Y + Y / Sum * H - Ny * Wider / 2, 0);
			// the lowest ground under the middle of the grid; a valley beside it may stay below
			double Low = 1e9;
			for (int J = Ny / 5; J <= Ny * 4 / 5; J += 4)
			{
				for (int I = Nx / 5; I <= Nx * 4 / 5; I += 4) { Low = std::min(Low, Land.At(Start.X + I * Wider, Start.Y + J * Wider)); }
			}
			Start.Z = std::min(Low - Wider, Origin.Z);
			Regrid(Wider, Start);
		}
	}

	double FCloud::Run(double Seconds, int Most, const FParallel& Parallel)
	{
		double Done = 0;
		for (int Steps = 0; Steps < Most && Done < Seconds - 1e-6 && !bOver; ++Steps)
		{
			const double Dt = std::min(Within(4.0 * H / std::max(Fastest(), 0.1), 0.004, Clock < 5 ? 0.05 : 0.1), Seconds - Done);
			Curl(Dt, Parallel);
			Push(Dt, Parallel);
			Raise(Dt);
			Solve(Parallel);
			Carry(Dt, Parallel);
			Origin = Origin + Frame * Dt;
			MarkSolid();
			Clock += Dt;
			++Stepped;
			Done += Dt;
			Fit();
		}
		return Done;
	}

	double FCloud::Fastest() const
	{
		float Most = 0;
		for (int N = 0; N < Size; ++N)
		{
			Most = std::max({Most, std::fabs(F[VelX][N]), std::fabs(F[VelY][N]), std::fabs(F[VelZ][N])});
		}
		return Most;
	}

	double FCloud::SmokeMass() const
	{
		double Sum = 0;
		for (const float V : F[Smoke]) { Sum += V; }
		return Sum * H * H * H;
	}

	double FCloud::DustMass() const
	{
		double Sum = 0;
		for (const float V : F[Dust]) { Sum += V; }
		return Sum * H * H * H;
	}

	FVec FCloud::SpeedAt(const FVec& X) const
	{
		const FVec Q = (X - Origin) * (1 / H);
		if (Q.X < 0 || Q.Y < 0 || Q.Z < 0 || Q.X >= Nx || Q.Y >= Ny || Q.Z >= Nz) { return P.WindAt(X.Z - Land.At(X.X, X.Y)); }
		const int N = At(static_cast<int>(Q.X), static_cast<int>(Q.Y), static_cast<int>(Q.Z));
		return FVec(F[VelX][N], F[VelY][N], F[VelZ][N]) + Frame;
	}

	// -------------------------------------------------------------- light ----

	/** Finds the cubes that hold anything to see, with one more around. */
	void FCloud::Search()
	{
		const int Count[3] = {Nx, Ny, Nz};
		int Low[3] = {Nx, Ny, Nz}, High[3] = {-1, -1, -1};
		for (int N = 0; N < Size; ++N)
		{
			const FLook& L = Picture[static_cast<size_t>(N)];
			if (L.Smoke + L.Dust < 1e-4f) { continue; }
			const int Place[3] = {N % Nx, N / Nx % Ny, N / (Nx * Ny)};
			for (int A = 0; A < 3; ++A)
			{
				Low[A] = std::min(Low[A], Place[A]);
				High[A] = std::max(High[A], Place[A]);
			}
		}
		const bool bNone = High[0] < 0;
		for (int A = 0; A < 3; ++A)
		{
			Filled[0][A] = bNone ? 0 : std::max(Low[A] - 1, 0);
			Filled[1][A] = bNone ? 0 : std::min(High[A] + 2, Count[A]);
		}
	}

	/** Spreads one number of the picture over the next cubes (1 2 1 along each axis): thick smoke would show the edges of the cubes. */
	void FCloud::Soften(float FLook::* Of)
	{
		const int Next[3] = {1, Nx, Nx * Ny};
		std::vector<float> Line(static_cast<size_t>(std::max({Nx, Ny, Nz})));
		for (int A = 0; A < 3; ++A)
		{
			const int B = (A + 1) % 3, C = (A + 2) % 3, From = Filled[0][A], To = Filled[1][A];
			for (int K = Filled[0][C]; K < Filled[1][C]; ++K)
			{
				for (int J = Filled[0][B]; J < Filled[1][B]; ++J)
				{
					const int Start = J * Next[B] + K * Next[C];
					for (int I = From; I < To; ++I) { Line[static_cast<size_t>(I)] = Picture[static_cast<size_t>(Start + I * Next[A])].*Of; }
					for (int I = From; I < To; ++I)
					{
						const int N = Start + I * Next[A];
						if (Solid[N]) { continue; }
						// nothing goes into the ground
						const float Own = Line[static_cast<size_t>(I)];
						const float Left = I > From && !Solid[N - Next[A]] ? Line[static_cast<size_t>(I - 1)] : Own;
						const float Right = I < To - 1 && !Solid[N + Next[A]] ? Line[static_cast<size_t>(I + 1)] : Own;
						Picture[static_cast<size_t>(N)].*Of = 0.25f * (Left + Right) + 0.5f * Own;
					}
				}
			}
		}
	}

	void FCloud::Shine(const FVec& Sun)
	{
		const float So = static_cast<float>(P.SmokeOptics), Do = static_cast<float>(P.DustOptics), T0 = static_cast<float>(P.AirTemperature);
		for (int N = 0; N < Size; ++N)
		{
			FLook& L = Picture[static_cast<size_t>(N)];
			L.Smoke = So * F[Smoke][N];
			L.Dust = Do * F[Dust][N];
			L.Sun = 1.f;
			L.Hot = T0 * F[Light][N] / (1.f - std::min(F[Light][N], 0.85f));
		}
		Search();
		for (float FLook::* Of : {&FLook::Smoke, &FLook::Dust, &FLook::Hot}) { Soften(Of); }
		// from layer to layer, beginning on the side of the sun; around what is there the sun is free
		const double S[3] = {Sun.X, Sun.Y, Sun.Z};
		int A = 2;
		for (int K = 0; K < 3; ++K) { A = std::fabs(S[K]) > std::fabs(S[A]) ? K : A; }
		const int B = (A + 1) % 3, C = (A + 2) % 3;
		const int Count[3] = {Nx, Ny, Nz}, Next[3] = {1, Nx, Nx * Ny};
		const int Way = S[A] > 0 ? 1 : -1;
		const double Db = S[B] / std::fabs(S[A]), Dc = S[C] / std::fabs(S[A]);
		const float Path = static_cast<float>(H / std::fabs(S[A]));
		for (int Row = 0; Row < Filled[1][A] - Filled[0][A]; ++Row)
		{
			const int I = Way > 0 ? Filled[1][A] - 1 - Row : Filled[0][A] + Row;
			for (int K = Filled[0][C]; K < Filled[1][C]; ++K)
			{
				for (int J = Filled[0][B]; J < Filled[1][B]; ++J)
				{
					FLook& L = Picture[static_cast<size_t>(I * Next[A] + J * Next[B] + K * Next[C])];
					float In = 1.f;
					const double U = J + Db, V = K + Dc;
					if (I + Way >= 0 && I + Way < Count[A] && U >= 0 && V >= 0 && U <= Count[B] - 1.001 && V <= Count[C] - 1.001)
					{
						const int Ju = static_cast<int>(U), Kv = static_cast<int>(V);
						const float Fu = static_cast<float>(U - Ju), Fv = static_cast<float>(V - Kv);
						auto Of = [&](int Q, int R)
						{
							const FLook& O = Picture[static_cast<size_t>((I + Way) * Next[A] + Q * Next[B] + R * Next[C])];
							return O.Sun * std::exp(-0.5f * Path * (O.Smoke + O.Dust));
						};
						In = (1 - Fv) * ((1 - Fu) * Of(Ju, Kv) + Fu * Of(Ju + 1, Kv)) + Fv * ((1 - Fu) * Of(Ju, Kv + 1) + Fu * Of(Ju + 1, Kv + 1));
					}
					L.Sun = In * std::exp(-0.5f * Path * (L.Smoke + L.Dust));
				}
			}
		}
		Soften(&FLook::Sun);
	}
}
