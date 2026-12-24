#include "Ballistics.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace Shot
{
	double FVec::Size() const { return std::sqrt(Dot(*this)); }

	FVec FVec::Unit() const
	{
		const double L = Size();
		return L > 1e-12 ? *this * (1.0 / L) : FVec(1, 0, 0);
	}

	double FDice::Flat()
	{
		State ^= State << 13;
		State ^= State >> 17;
		State ^= State << 5;
		return (State & 0xFFFFFFu) / 16777216.0;
	}

	double FDice::Normal()
	{
		return std::sqrt(-2.0 * std::log(1.0 - Flat())) * std::cos(2 * Pi * Flat());
	}

	namespace
	{
		double Clamp(double X, double A, double B) { return std::min(std::max(X, A), B); }

		struct FEntry { std::string Name; double* Value; int Count; };

		/** Every value by its name in the file. */
		std::vector<FEntry> Entries(FParams& P)
		{
			std::vector<FEntry> E;
			auto One = [&E](const std::string& Name, double& V) { E.push_back({Name, &V, 1}); };
			const char* const Shells[ShellKinds] = {"ap", "he", "mg", "mg_tracer"};
			for (int K = 0; K < ShellKinds; ++K)
			{
				FShell& S = P.Shell[K];
				const std::string N = std::string(Shells[K]) + ".";
				One(N + "mass", S.Mass);
				One(N + "calibre", S.Calibre);
				One(N + "length", S.Length);
				One(N + "nose", S.Nose);
				One(N + "speed", S.Speed);
				E.push_back({N + "mach", S.Mach, -DragPoints});
				E.push_back({N + "drag", S.Drag, -DragPoints});
				One(N + "drift", S.DriftFactor);
				One(N + "spread_wide", S.SpreadWide);
				One(N + "spread_high", S.SpreadHigh);
				One(N + "tracer", S.Tracer);
				One(N + "tracer_power", S.TracerPower);
				One(N + "filling", S.Charge);
				One(N + "fuze_delay", S.FuzeDelay);
				One(N + "fuze_force", S.FuzeForce);
			}
			const char* const Soils[SoilKinds] = {"hard", "field", "soft"};
			for (int K = 0; K < SoilKinds; ++K)
			{
				FSoil& S = P.Soil[K];
				const std::string N = std::string(Soils[K]) + ".";
				One(N + "density", S.Density);
				One(N + "strength", S.Strength);
				One(N + "inertia", S.Inertia);
				One(N + "friction", S.Friction);
				One(N + "open", S.Open);
				One(N + "per_volume", S.PerVolume);
				One(N + "per_charge", S.PerCharge);
				One(N + "dust", S.Dust);
				One(N + "clod", S.Clod);
				One(N + "rise", S.Rise);
				One(N + "loose", S.Loose);
			}
			One("air.density", P.AirDensity);
			One("air.temperature", P.AirTemperature);
			E.push_back({"air.wind", P.Wind, 2});
			One("air.rough", P.Rough);
			One("thrown.energy", P.ThrownEnergy);
			One("thrown.slope", P.ThrownSlope);
			One("thrown.carried", P.Carried);
			One("gun.charge", P.GunCharge);
			One("gun.heat", P.GunHeat);
			One("gun.loss", P.GunLoss);
			One("gun.volume", P.GunVolume);
			One("gun.bore", P.GunBore);
			One("gun.gamma", P.GasGamma);
			One("gun.gas_constant", P.GasR);
			One("gun.smoke", P.GunSmoke);
			One("gun.burn", P.GunBurn);
			One("gun.blast", P.GunBlast);
			One("gun.hot", P.GunHot);
			One("gun.side_share", P.SideShare);
			One("gun.side_angle", P.SideAngle);
			One("gun.window_back", P.WindowBack);
			One("mg.charge", P.MgCharge);
			One("mg.smoke", P.MgSmoke);
			One("mg.heat", P.MgHeat);
			One("mg.rate", P.MgRate);
			One("mg.belt", P.MgBelt);
			One("mg.change", P.MgChange);
			One("mg.tracer_each", P.MgTracerEach);
			One("mg.unsteady", P.MgUnsteady);
			One("gun.white", P.GunWhite);
			One("burst.white", P.BurstWhite);
			One("optics.smoke", P.SmokeOptics);
			One("optics.dust", P.DustOptics);
			One("dust.sink", P.DustSink);
			One("dust.threshold", P.DustThreshold);
			One("burst.smoke", P.BurstSmoke);
			One("burst.heat", P.BurstHeat);
			return E;
		}
	}

	bool FParams::Set(const char* Name, const double* Values, int Count)
	{
		std::vector<FEntry> E = Entries(*this);
		Have.resize(E.size(), false);
		for (size_t K = 0; K < E.size(); ++K)
		{
			if (E[K].Name != Name)
			{
				continue;
			}
			if (E[K].Count > 0 ? Count != E[K].Count : (Count < 2 || Count > -E[K].Count))
			{
				return false;
			}
			std::copy(Values, Values + Count, E[K].Value);
			Have[K] = true;
			for (FShell& S : Shell)
			{
				S.Points = E[K].Value == S.Drag ? Count : S.Points;
			}
			return true;
		}
		return false;
	}

	const char* FParams::Missing() const
	{
		static std::string Name;
		const std::vector<FEntry> E = Entries(const_cast<FParams&>(*this));
		for (size_t K = 0; K < E.size(); ++K)
		{
			if (K >= Have.size() || !Have[K])
			{
				Name = E[K].Name;
				return Name.c_str();
			}
		}
		return nullptr;
	}

	FVec FParams::WindAt(double Above) const
	{
		const double S = Above > Rough ? std::log(Above / Rough) / std::log(10.0 / Rough) : 0.0;
		return {Wind[0] * S, Wind[1] * S, 0};
	}

	double FParams::Density(double Height) const
	{
		return AirDensity * std::pow(std::max(1.0 - 0.0065 * Height / AirTemperature, 0.1), 4.256);
	}

	double FParams::SoundSpeed(double Height) const
	{
		return std::sqrt(1.4 * 287.05 * std::max(AirTemperature - 0.0065 * Height, 200.0));
	}

	// ------------------------------------------------------------- flight ----

	double FFlight::MachNumber(const FParams& P) const
	{
		return Speed.Size() / P.SoundSpeed(Place.Z);
	}

	void FFlight::Step(const FParams& P, double Dt, double Ground)
	{
		const FShell& S = P.Shell[Kind];
		const double Area = Pi * S.Calibre * S.Calibre / 4;
		auto Pull = [&](const FVec& X, const FVec& V)
		{
			const FVec Rel = V - P.WindAt(X.Z - Ground);
			const double U = Rel.Size(), M = U / P.SoundSpeed(X.Z);
			int K = 0;
			while (K < S.Points - 2 && M > S.Mach[K + 1]) { ++K; }
			const double At = Clamp((M - S.Mach[K]) / (S.Mach[K + 1] - S.Mach[K]), 0.0, 1.0);
			// on its side it shows calibre x length, with the drag of a cylinder, about 1; tumbling: the mean over all directions
			const double Cd = bTumbles ? 0.8 * S.Length / S.Calibre : S.Drag[K] + At * (S.Drag[K + 1] - S.Drag[K]);
			FVec A = Rel * (-0.5 * P.Density(X.Z) * Area * Cd * U / S.Mass);
			A.Z -= Gravity;
			if (!bTumbles && U > 1.0)
			{
				// the axis of a shell that spins to the right points a little to the right of its path
				const double Level = std::sqrt(V.X * V.X + V.Y * V.Y);
				if (Level > 1.0)
				{
					A = A + FVec(V.Y / Level, -V.X / Level, 0) * (S.DriftFactor * Gravity * (Level / U) * Muzzle / U);
				}
			}
			return A;
		};
		const FVec A1 = Pull(Place, Speed);
		const FVec V2 = Speed + A1 * (Dt / 2), A2 = Pull(Place + Speed * (Dt / 2), V2);
		const FVec V3 = Speed + A2 * (Dt / 2), A3 = Pull(Place + V2 * (Dt / 2), V3);
		const FVec V4 = Speed + A3 * Dt, A4 = Pull(Place + V3 * Dt, V4);
		Place = Place + (Speed + (V2 + V3) * 2.0 + V4) * (Dt / 6);
		Speed = Speed + (A1 + (A2 + A3) * 2.0 + A4) * (Dt / 6);
		Time += Dt;
	}

	FVec Aim(const FShell& S, const FVec& Bore, FDice& Dice)
	{
		const FVec X = Bore.Unit(), Y = FVec(0, 0, 1).Cross(X).Unit(), Z = X.Cross(Y);
		return (X + Y * (S.SpreadWide * Dice.Normal()) + Z * (S.SpreadHigh * Dice.Normal())).Unit();
	}

	// ------------------------------------------------------------- ground ----

	double FCrater::At(double X, double Y) const
	{
		const double Dx = X - Place.X, Dy = Y - Place.Y;
		const double L = Dx * Along.X + Dy * Along.Y, Side = Dy * Along.X - Dx * Along.Y;
		const double Past = std::max(std::fabs(L) - Length / 2, 0.0);
		// the border has slumped: it runs out flat, and the hole holds as much (a long one 2 % less) as the bowl of this radius and depth
		const double Wide = Edge(), Inside = std::max(0.0, 1.0 - (Past * Past + Side * Side) / std::max(Wide * Wide, 1e-12));
		return Depth * Inside * Inside;
	}

	namespace
	{
		constexpr double Flat = 0.4;             // depth over radius of a crater

		/** Radius of a trough with round ends that holds this volume. */
		void Shape(FCrater& C)
		{
			double R = std::cbrt(C.Volume / (Flat * Pi / 2));
			for (int K = 0; K < 20; ++K)
			{
				const double V = Flat * (Pi / 2 * R * R * R + 4.0 / 3 * C.Length * R * R) - C.Volume;
				R = std::max(R - V / (Flat * (1.5 * Pi * R * R + 8.0 / 3 * C.Length * R)), 1e-6);
			}
			C.Radius = R;
			C.Depth = Flat * R;
		}

		/** Depth (m) from which this energy no longer breaks through to the surface: for charges 1.3 m for 1 kg TNT. */
		double Hides(double Joule) { return 1.3 * std::cbrt(Joule / 4.184e6); }

		struct FPatch { double X, Z, Nx, Nz, Area; };          // in the frame of the shell, from its centre of gravity

		std::vector<FPatch> Skin(const FShell& S)
		{
			std::vector<FPatch> Out;
			const double R = S.Calibre / 2, Front = 0.6 * S.Length, L = S.Nose;
			// ogive that runs into the cylinder without an edge
			const double Arc = (R * R + L * L) / (2 * R);
			auto Radius = [&](double Back) { return Back >= L ? R : std::sqrt(std::max(Arc * Arc - (L - Back) * (L - Back), 0.0)) - (Arc - R); };
			constexpr int Round = 8, NoseRings = 8, BodyRings = 8;
			for (int K = 0; K < NoseRings + BodyRings; ++K)
			{
				const bool bNose = K < NoseRings;
				const double From = bNose ? L * K / NoseRings : L + (S.Length - L) * (K - NoseRings) / BodyRings;
				const double To = bNose ? L * (K + 1) / NoseRings : L + (S.Length - L) * (K - NoseRings + 1) / BodyRings;
				const double Ra = Radius(From), Rb = Radius(To), Mid = (Ra + Rb) / 2, Slant = std::hypot(To - From, Rb - Ra);
				for (int A = 0; A < Round; ++A)
				{
					const double Up = std::cos(Pi * (A + 0.5) / Round);                // one half, the other is its mirror image
					Out.push_back({Front - (From + To) / 2, Mid * Up, (Rb - Ra) / Slant, Up * (To - From) / Slant, 2 * Pi * Mid * Slant / Round});
				}
			}
			for (const double Z : {-0.5 * R, 0.5 * R}) { Out.push_back({Front - S.Length, Z, -1, 0, Pi * R * R / 2}); }
			return Out;
		}
	}

	FHit Enter(const FParams& P, const FFlight& F, const FVec& Normal, int Kind)
	{
		const FShell& S = P.Shell[F.Kind];
		const FSoil& G = P.Soil[Kind];
		const FVec N = Normal.Unit();
		const FVec Level = F.Speed - N * F.Speed.Dot(N);
		const FVec Along = Level.Size() > 1e-6 * F.Speed.Size() ? Level.Unit() : N.Cross(FVec(0, 1, 0)).Unit();
		const std::vector<FPatch> Patches = Skin(S);
		const double R = S.Calibre / 2;
		const double Turning = S.Mass * (0.25 * R * R + S.Length * S.Length / 12) * 0.8;       // less than a cylinder: the ends are light

		// x along the surface, z out of the ground, angle of the nose upward
		double U = F.Speed.Dot(Along), W = F.Speed.Dot(N), Angle = std::atan2(W, U) + 0.02, Spin = 0;       // no shell flies quite straight
		double X = -0.6 * S.Length * std::cos(Angle), Z = -0.6 * S.Length * std::sin(Angle), T = 0;
		const double Before = 0.5 * S.Mass * (U * U + W * W), U0 = U;
		FHit Hit;
		double Fuze = -1, Volume = 0, First = 1e9, Last = -1e9;
		double Deep = 0;                                        // of the middle of the part that works
		for (int Steps = 0; Steps < 20000; ++Steps)
		{
			const double V = std::hypot(U, W);
			const double Dt = std::min(0.05 * S.Calibre / std::max(V, 1.0), 1e-3);
			const double C = std::cos(Angle), Sn = std::sin(Angle);
			double Fx = 0, Fz = 0, M = 0, Weight = 0, At = 0, AtX = 0;
			for (const FPatch& Q : Patches)
			{
				const double Rx = C * Q.X - Sn * Q.Z, Rz = Sn * Q.X + C * Q.Z;
				const double Depth = -(Z + Rz);
				if (Depth <= 0) { continue; }
				const double Nx = C * Q.Nx - Sn * Q.Nz, Nz = Sn * Q.Nx + C * Q.Nz;
				const double Vx = U - Spin * Rz, Vz = W + Spin * Rx, Into = Vx * Nx + Vz * Nz, Slip = std::hypot(Vx, Vz);
				// the hole is wider than the shell: its sides touch only when it lies askew
				if (Into <= (Q.Nx > 0.01 ? 0.0 : 0.1 * Slip)) { continue; }
				const double Hold = std::min(Depth / (G.Open * S.Calibre), 1.0);
				const double Push = Hold * (G.Strength + G.Inertia * G.Density * Into * Into) * Q.Area;
				const double Tx = Vx - Into * Nx, Tz = Vz - Into * Nz, Ts = std::hypot(Tx, Tz) + 1e-6;
				const double Px = -Push * (Nx + G.Friction * Tx / Ts), Pz = -Push * (Nz + G.Friction * Tz / Ts);
				Fx += Px;
				Fz += Pz;
				M += Rx * Pz - Rz * Px;
				Weight += Push;
				At += Push * Depth;
				AtX += Push * (X + Rx);
			}
			if (Weight > 0)
			{
				const double Force = std::hypot(Fx, Fz), Spent = std::max(-(Fx * U + Fz * W + M * Spin) * Dt, 0.0);
				Deep = At / Weight;
				const double Part = Clamp(1.5 * (1.0 - Deep / Hides(Before)), 0.0, 1.0);
				Volume += Spent / G.PerVolume;
				Hit.ThrownPart += Part * Spent / G.PerVolume;
				if (Part > 0.3)
				{
					First = std::min(First, AtX / Weight);
					Last = std::max(Last, AtX / Weight);
				}
				if (Fuze < 0 && S.Charge > 0 && Force / S.Mass > S.FuzeForce * Gravity) { Fuze = S.FuzeDelay; }
			}
			U += Fx / S.Mass * Dt;
			W += (Fz / S.Mass - Gravity) * Dt;
			Spin += M / Turning * Dt;
			// as blunt as it lies in the soil it can not turn faster than its ends move
			Spin = Clamp(Spin, -2 * V / S.Length, 2 * V / S.Length);
			X += U * Dt;
			Z += W * Dt;
			Angle += Spin * Dt;
			T += Dt;
			Hit.Deepest = std::max(Hit.Deepest, -Z);
			if (Fuze >= 0 && (Fuze -= Dt) < 0)
			{
				Hit.bBursts = true;
				break;
			}
			const double Lowest = std::fabs(std::sin(Angle)) * 0.6 * S.Length + R;
			if (Z > Lowest && W > 0)
			{
				Hit.bLeaves = true;
				Hit.BurstIn = Fuze;
				break;
			}
			if (std::hypot(U, W) < 3.0) { break; }
		}
		// what a shell still has when it bursts goes with its fragments
		const double Left = Hit.bLeaves || Hit.bBursts ? 0.5 * S.Mass * (U * U + W * W) : 0.0;
		Hit.Time = T;
		Hit.Spent = std::max(Before - Left, 0.0);
		Hit.Place = F.Place + Along * X + N * Z;
		Hit.Speed = Along * U + N * W;

		double ThrownJoule = P.ThrownEnergy * Hit.Spent * (Volume > 0 ? Hit.ThrownPart / Volume : 0.0);
		if (Hit.bBursts)
		{
			const FHit B = Burst(P, S.Charge, Hit.Place, N, std::max(-Z, 0.0), Kind);
			Hit.ThrownPart += B.ThrownPart;
			Volume += B.Crater.Volume;
			ThrownJoule += B.ThrownJoule;
			if (B.ThrownPart > 0)
			{
				First = std::min(First, X);
				Last = std::max(Last, X);
			}
		}
		FCrater& Cr = Hit.Crater;
		Cr.Along = Along;
		Cr.Volume = Hit.ThrownPart;
		if (Last >= First && Cr.Volume > 0)
		{
			Cr.Length = Last - First;
			Shape(Cr);
			Cr.Length = std::max(Cr.Length - Cr.Radius, 0.0);
			Shape(Cr);
			Cr.Place = F.Place + Along * ((First + Last) / 2);
		}
		Hit.Thrown = Hit.ThrownPart * G.Density;
		Hit.ThrownJoule = ThrownJoule;
		if (Hit.Thrown > 0)
		{
			const double Lost = U0 - U + (Hit.bBursts ? 0.3 * U : 0.0);         // and what the gas of a burst takes along
			const double Share = Volume > 0 ? Hit.ThrownPart / Volume : 0.0;
			Hit.Drift = Along * std::min(P.Carried * Share * S.Mass * std::max(Lost, 0.0) / Hit.Thrown, 0.1 * U0);
		}
		return Hit;
	}

	FHit Burst(const FParams& P, double Charge, const FVec& Place, const FVec& Normal, double Depth, int Kind)
	{
		const FSoil& G = P.Soil[Kind];
		FHit Hit;
		Hit.bBursts = true;
		Hit.Place = Place;
		// deeper than on the surface it breaks out more, at the best depth about four times, and then less until nothing comes out
		const double Scaled = Depth / std::cbrt(std::max(Charge, 1e-6));       // m/kg^(1/3)
		const double More = Scaled < 0 ? std::max(1.0 + Scaled / 0.25, 0.0)
			: Scaled < 0.6 ? 1.0 + 3.0 * Scaled / 0.6 : std::max(4.0 * (1.0 - (Scaled - 0.6) / 0.7), 0.0);
		Hit.ThrownPart = G.PerCharge * Charge * More;
		Hit.Thrown = Hit.ThrownPart * G.Density;
		Hit.Spent = Charge * 4.184e6;
		// in the open most of the energy goes into the air
		Hit.ThrownJoule = P.ThrownEnergy * Hit.Spent * std::min(0.2 * More, 0.6);
		Hit.Crater.Place = Place + Normal * Depth;
		Hit.Crater.Along = {1, 0, 0};
		Hit.Crater.Volume = Hit.ThrownPart;
		if (Hit.ThrownPart > 0) { Shape(Hit.Crater); }
		return Hit;
	}

	// ------------------------------------------------------------- thrown ----

	void Throw(const FParams& P, const FHit& Hit, const FVec& Normal, int Kind, int Count, double Smallest, double Largest,
		FDice& Dice, std::vector<FPiece>& Pieces)
	{
		const FSoil& G = P.Soil[Kind];
		const FCrater& C = Hit.Crater;
		Largest = std::min(Largest, std::min(G.Clod, std::max(C.Depth, 0.002)));
		if (Hit.Thrown <= 0 || Count <= 0 || Smallest >= Largest) { return; }
		const FVec N = Normal.Unit(), X = (C.Along - N * C.Along.Dot(N)).Unit(), Y = N.Cross(X);
		// speed over the place r in the crater: K r^-slope (1 - r)^0.3, the mass inside r grows with r^3; K from the energy
		auto Pace = [&](double A) { return std::pow(A, -P.ThrownSlope) * std::pow(1.0 - A, 0.3); };
		constexpr double Inner = 0.3;                   // nothing faster than there: that part is dust and gas
		double Sum = 0;
		for (int I = 0; I < 200; ++I)
		{
			const double A = Inner + (1 - Inner) * (I + 0.5) / 200;
			Sum += 0.5 * Pace(A) * Pace(A) * 3 * A * A * (1 - Inner) / 200;
		}
		const double K = std::sqrt(Hit.ThrownJoule / (Hit.Thrown * Sum));
		// the mass in pieces smaller than d grows with the root of d
		const double Root0 = std::sqrt(Smallest / G.Clod), Root1 = std::sqrt(Largest / G.Clod);
		for (int I = 0; I < Count; ++I)
		{
			const double A = std::cbrt(Inner * Inner * Inner + (1 - Inner * Inner * Inner) * Dice.Flat() * 0.999);
			const double Round = 2 * Pi * Dice.Flat(), Steep = Pi / 4 + 0.17 * Dice.Normal();
			const FVec Side = X * std::cos(Round) + Y * std::sin(Round);
			const double Root = Root0 + (Root1 - Root0) * (I + Dice.Flat()) / Count;
			FPiece Q;
			Q.Size = Root * Root * G.Clod;
			Q.Mass = Hit.Thrown * (Root1 - Root0) / Count;
			Q.Place = C.Place + X * (C.Length * (Dice.Flat() - 0.5)) + Side * (A * C.Radius) + N * 0.02;
			Q.Speed = (Side * std::cos(Steep) + N * std::sin(Steep)) * (K * Pace(A)) + Hit.Drift * (0.5 + Dice.Flat());
			Q.Spin = Q.Speed.Size() / std::max(Q.Size, 0.01) * 0.1 * Dice.Normal();
			Pieces.push_back(Q);
		}
	}

	void Fly(const FParams& P, FPiece& Q, const FVec& Air, double Dt)
	{
		const FVec Rel = Q.Speed - Air;
		const double V = Rel.Size(), Density = P.AirDensity;
		const double Reynolds = std::max(Density * V * Q.Size / 1.8e-5, 1e-3);
		const double Cd = 24 / Reynolds + 4 / std::sqrt(Reynolds) + 0.8;                       // rough grains and clods
		const double Rate = 0.75 * Density * Cd * V / (P.Soil[Field].Density * Q.Size);
		// towards the speed at which drag and weight balance, exact for a constant rate
		const FVec To = Air + FVec(0, 0, -Gravity / Rate);
		const double Keep = std::exp(-Rate * Dt);
		const FVec Next = To + (Q.Speed - To) * Keep;
		Q.Place = Q.Place + (Rate * Dt < 1e-3 ? (Q.Speed + Next) * (Dt / 2) : To * Dt + (Q.Speed - To) * ((1 - Keep) / Rate));
		Q.Speed = Next;
	}
}
